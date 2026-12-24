#!/usr/bin/env python3
"""
Script phân tích dữ liệu thực nghiệm ACC (acc_log.csv) và vẽ biểu đồ gộp 4 tầng (300 DPI) cho Slide:
  1. Khoảng cách d_meas vs d_set (cm)
  2. Vận tốc v_meas vs v_set (m/s)
  3. Độ giật Jerk J(t) = da/dt (m/s^3) kèm ngưỡng êm dịu ±2.0 m/s^3
  4. Xung điều khiển PWM (%) & Phanh động Short-Brake

Cách chạy:
    python tools/plot_acc_results.py <file.csv> [Tieu de tuy chon]
"""

import csv
import math
import os
import sys
import matplotlib.pyplot as plt


def find_csv_file():
    if len(sys.argv) >= 2 and os.path.isfile(sys.argv[1]):
        return sys.argv[1]

    candidates = [
        "acc_log.csv",
        os.path.join(os.path.expanduser("~"), "Downloads", "acc_log.csv"),
    ]
    for path in candidates:
        if os.path.isfile(path):
            return path
    return None


def infer_title(csv_path):
    if len(sys.argv) >= 3:
        return sys.argv[2]
    name = os.path.basename(csv_path).lower()
    if "tc1" in name or "tinh" in name:
        return "TEST CASE 1: TIẾP CẬN & DỪNG TRƯỚC VẬT CẢN TĨNH (CASCADED PID)"
    if "tc2" in name or "bam" in name:
        return "TEST CASE 2: BÁM THEO MỤC TIÊU DI CHUYỂN (CAR FOLLOWING)"
    if "tc3" in name or "aeb" in name or "phanh" in name:
        return "TEST CASE 3: VẬT CẢN CẮT NGANG & PHANH KHẨN CẤP (AEB SHORT-BRAKE)"
    return "KẾT QUẢ THỰC NGHIỆM HỆ THỐNG SMART CAR ACC (CASCADED PID)"


def load_csv(path):
    t_s, d_set_cm, d_meas_cm, v_set, v_meas, pwm, brake = [], [], [], [], [], [], []
    with open(path, "r", encoding="utf-8-sig") as f:
        reader = csv.DictReader(f)
        for row in reader:
            try:
                t_ms = float(row["Time_ms"])
                # Bỏ qua dòng đầu tiên nếu bị tràn uint32 (tránh tạo bước dt giả ~4ms gây gai đạo hàm tại t=0)
                if t_ms > 1_000_000_000:
                    continue
                t_s.append(t_ms / 1000.0)
                d_set_cm.append(float(row["D_set_m"]) * 100.0)
                d_meas_cm.append(float(row["D_meas_m"]) * 100.0)
                v_set.append(float(row["V_set_ms"]))
                v_meas.append(float(row["V_meas_ms"]))
                pwm.append(float(row["PWM_pct"]))
                brake.append(int(float(row["Brake"])))
            except (KeyError, ValueError):
                continue
    return t_s, d_set_cm, d_meas_cm, v_set, v_meas, pwm, brake


def moving_average(arr, window=5):
    n = len(arr)
    half = window // 2
    out = []
    for i in range(n):
        lo = max(0, i - half)
        hi = min(n, i + half + 1)
        out.append(sum(arr[lo:hi]) / (hi - lo))
    return out


def central_derivative(t, y):
    n = len(t)
    dy = [0.0] * n
    for i in range(n):
        if i == 0:
            dt = max(1e-3, t[1] - t[0])
            dy[i] = (y[1] - y[0]) / dt
        elif i == n - 1:
            dt = max(1e-3, t[-1] - t[-2])
            dy[i] = (y[-1] - y[-2]) / dt
        else:
            dt = max(1e-3, t[i + 1] - t[i - 1])
            dy[i] = (y[i + 1] - y[i - 1]) / dt
    return dy


def compute_metrics(t_s, d_set_cm, d_meas_cm, v_set, v_meas, pwm, brake):
    n = len(t_s)
    if n < 2:
        return None

    t0 = t_s[0]
    t_rel = [t - t0 for t in t_s]
    duration = t_rel[-1]
    avg_freq = (n - 1) / duration if duration > 0 else 0.0

    d0 = d_meas_cm[0]
    d_min = min(d_meas_cm)
    d_max = max(d_meas_cm)
    tail_k = min(15, n)
    d_end = sum(d_meas_cm[-tail_k:]) / tail_k
    d_set_end = sum(d_set_cm[-tail_k:]) / tail_k
    ess = abs(d_end - d_set_end)

    v_max = max(abs(v) for v in v_meas)
    pwm_max = max(abs(p) for p in pwm)

    # Thời gian xác lập (±2.5 cm quanh D_set)
    last_out = -1
    for i in range(n):
        if abs(d_meas_cm[i] - d_set_cm[i]) > 2.5:
            last_out = i
    if last_out < n - 5:
        ts = t_rel[0 if last_out < 0 else last_out + 1]
    else:
        ts = None

    # Đếm Short-Brake
    brake_events = 0
    brake_time_s = 0.0
    prev_b = 0
    for i in range(n):
        if brake[i] == 1:
            if prev_b == 0:
                brake_events += 1
            if i > 0:
                brake_time_s += max(0.0, t_rel[i] - t_rel[i - 1])
        prev_b = brake[i]

    # Tính gia tốc a(t) và độ giật Jerk J(t) = da/dt
    v_smooth = moving_average(v_meas, window=5)
    acc = moving_average(central_derivative(t_rel, v_smooth), window=5)
    jerk = central_derivative(t_rel, acc)

    active_idx = [
        i for i in range(n)
        if abs(v_meas[i]) > 0.005 or abs(pwm[i]) > 1.0 or brake[i] == 1
    ]
    if not active_idx:
        active_idx = list(range(n))

    active_jerk = [jerk[i] for i in active_idx]
    j_rms = math.sqrt(sum(x * x for x in active_jerk) / len(active_jerk))
    j_peak = max(abs(x) for x in active_jerk)
    a_peak = max(abs(acc[i]) for i in active_idx)

    abs_dpwm = [0.0] + [abs(pwm[i] - pwm[i - 1]) for i in range(1, n)]
    dpwm_max = max(abs_dpwm)
    pwm_tv = sum(abs_dpwm)

    return {
        "n": n,
        "duration": duration,
        "avg_freq": avg_freq,
        "d0": d0,
        "d_min": d_min,
        "d_max": d_max,
        "d_end": d_end,
        "d_set_end": d_set_end,
        "ess": ess,
        "v_max": v_max,
        "pwm_max": pwm_max,
        "ts": ts,
        "brake_events": brake_events,
        "brake_time_ms": brake_time_s * 1000.0,
        "t_rel": t_rel,
        "v_smooth": v_smooth,
        "acc": acc,
        "jerk": jerk,
        "a_peak": a_peak,
        "j_rms": j_rms,
        "j_peak": j_peak,
        "dpwm_max": dpwm_max,
        "pwm_tv": pwm_tv,
    }


def plot_charts(csv_path, m, d_set_cm, d_meas_cm, v_set, v_meas, pwm, brake):
    t = m["t_rel"]
    fig, axes = plt.subplots(4, 1, figsize=(10.6, 10.4), sharex=True)
    fig.suptitle(infer_title(csv_path), fontsize=12.5, fontweight="bold")

    brake_spans = []
    in_b = False
    b_start = 0.0
    for i, b in enumerate(brake):
        if b == 1 and not in_b:
            in_b = True
            b_start = t[i]
        elif b == 0 and in_b:
            in_b = False
            brake_spans.append((b_start, t[i]))
    if in_b:
        brake_spans.append((b_start, t[-1]))

    def shade_brake(ax, label_text=None):
        for idx, (s, e) in enumerate(brake_spans):
            ax.axvspan(s, e, color="red", alpha=0.18, label=label_text if (label_text and idx == 0) else None)

    # 1. Khoảng cách
    ax = axes[0]
    ax.plot(t, d_set_cm, "--", color="#ff7f0e", linewidth=1.8, label="Khoảng cách an toàn đặt $d_{set}(v)$")
    ax.plot(t, d_meas_cm, "-", color="#1f77b4", linewidth=2.0, label="Khoảng cách đo thực tế $d_{meas}$ (VL53L1X)")
    ax.fill_between(
        t,
        [d - 1.5 for d in d_set_cm],
        [d + 1.5 for d in d_set_cm],
        color="#ff7f0e",
        alpha=0.12,
        label="Vùng chết ±1.5 cm",
    )
    shade_brake(ax, "Phanh động Short-Brake")
    ax.set_ylabel("Khoảng cách (cm)", fontweight="bold")
    ax.grid(True, linestyle=":", alpha=0.6)
    ax.legend(loc="best", fontsize=8.5)

    # 2. Vận tốc
    ax = axes[1]
    ax.plot(t, v_set, "--", color="#2ca02c", linewidth=1.6, label="Vận tốc mong muốn $v_{set}$ (Vòng ngoài)")
    ax.plot(t, v_meas, "-", color="#d62728", alpha=0.55, linewidth=1.3, label="Vận tốc đo thực tế $v_{meas}$ (Encoder)")
    ax.plot(t, m["v_smooth"], "-", color="#b71c1c", linewidth=1.8, label="Vận tốc lọc trung bình 100 ms")
    ax.axhline(0, color="#555", linewidth=0.7)
    shade_brake(ax)
    ax.set_ylabel("Vận tốc (m/s)", fontweight="bold")
    ax.grid(True, linestyle=":", alpha=0.6)
    ax.legend(loc="best", fontsize=8.5)

    # 3. Độ giật Jerk J(t) = da/dt
    ax = axes[2]
    ax.plot(
        t,
        m["jerk"],
        "-",
        color="#e65100",
        linewidth=1.7,
        label=f"Độ giật Jerk $J(t) = da/dt$ (RMS: {m['j_rms']:.2f} | Đỉnh: {m['j_peak']:.2f} m/s³)",
    )
    ax.axhline(2.0, color="#1565c0", linestyle="--", linewidth=1.1, alpha=0.8, label="Ngưỡng êm dịu tham chiếu (±2.0 m/s³)")
    ax.axhline(-2.0, color="#1565c0", linestyle="--", linewidth=1.1, alpha=0.8)
    ax.axhline(0, color="#555", linewidth=0.7)
    shade_brake(ax)
    ax.set_ylabel("Độ giật Jerk (m/s³)", fontweight="bold")
    ax.grid(True, linestyle=":", alpha=0.6)
    ax.legend(loc="best", fontsize=8.5)

    # 4. PWM & Phanh động
    ax = axes[3]
    ax.plot(
        t,
        pwm,
        "-",
        color="#7b1fa2",
        linewidth=1.7,
        label=f"Xung điều khiển PWM (%) — Đỉnh: {m['pwm_max']:.1f}% | |ΔPWM|_max: {m['dpwm_max']:.1f}%/20ms",
    )
    ax.axhline(0, color="#555", linewidth=0.8)
    shade_brake(ax, "Short-Brake = 1")
    ax.set_xlabel("Thời gian (giây)", fontweight="bold")
    ax.set_ylabel("PWM (%)", fontweight="bold")
    ax.grid(True, linestyle=":", alpha=0.6)
    ax.legend(loc="best", fontsize=8.5)

    plt.tight_layout(rect=[0, 0, 1, 0.96])

    out_png = os.path.splitext(csv_path)[0] + "_chart.png"
    plt.savefig(out_png, dpi=300)
    print(f"[OK] Đã lưu ảnh biểu đồ gộp 4 tầng (300 DPI) tại: {out_png}")
    plt.close(fig)


def main():
    csv_path = find_csv_file()
    if not csv_path:
        print("Không tìm thấy file CSV!")
        sys.exit(1)

    print(f"\nĐang phân tích file: {csv_path}")
    t_s, d_set_cm, d_meas_cm, v_set, v_meas, pwm, brake = load_csv(csv_path)
    m = compute_metrics(t_s, d_set_cm, d_meas_cm, v_set, v_meas, pwm, brake)
    if not m:
        print("File CSV quá ít dữ liệu (< 2 mẫu).")
        sys.exit(1)

    ts_str = f"{m['ts']:.2f} s" if m["ts"] is not None else "Đang bám liên tục (không đứng yên)"
    print("================ BẢNG CHỈ SỐ CHO SLIDE BÁO CÁO ================")
    print(f"• Số mẫu / Thời lượng       : {m['n']} mẫu / {m['duration']:.2f} s (~{m['avg_freq']:.1f} Hz)")
    print(f"• Khoảng cách ban đầu (D0)  : {m['d0']:.1f} cm | Dmin: {m['d_min']:.1f} cm | Dmax: {m['d_max']:.1f} cm")
    print(f"• Khoảng cách dừng cuối     : {m['d_end']:.1f} cm (Mốc đặt: {m['d_set_end']:.1f} cm) | ess: {m['ess']:.2f} cm")
    print(f"• Thời gian xác lập (±2.5cm): {ts_str}")
    print(f"• Vận tốc đỉnh / Gia tốc    : {m['v_max']:.2f} m/s | |a|_max: {m['a_peak']:.2f} m/s²")
    print(f"• Độ giật Jerk (RMS / Đỉnh) : {m['j_rms']:.2f} / {m['j_peak']:.2f} m/s³")
    print(f"• PWM đỉnh / |ΔPWM|_max     : {m['pwm_max']:.1f} % / {m['dpwm_max']:.1f} % (TV: {m['pwm_tv']:.1f} %)")
    print(f"• Kích hoạt Short-Brake     : {m['brake_events']} lần (tổng {m['brake_time_ms']:.0f} ms)")
    print("===============================================================")

    plot_charts(csv_path, m, d_set_cm, d_meas_cm, v_set, v_meas, pwm, brake)


if __name__ == "__main__":
    main()
