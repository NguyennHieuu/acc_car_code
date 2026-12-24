#!/usr/bin/env python3
"""
Script phân tích & vẽ đồ thị ĐỘ GIẬT (Acceleration, Jerk & PWM Chattering)
từ file CSV thực nghiệm của SmartCar ACC.

Cách chạy:
    python tools/plot_jerk_analysis.py <file.csv>
"""

import csv
import math
import os
import sys
import matplotlib.pyplot as plt


def infer_title(csv_path):
    name = os.path.basename(csv_path).lower()
    if "tc1" in name or "tinh" in name:
        return "PHÂN TÍCH ĐỘ GIẬT (JERK & CHATTERING) — TEST CASE 1: TIẾP CẬN TĨNH"
    if "tc2" in name or "bam" in name:
        return "PHÂN TÍCH ĐỘ GIẬT (JERK & CHATTERING) — TEST CASE 2: BÁM MỤC TIÊU"
    if "tc3" in name or "aeb" in name or "phanh" in name:
        return "PHÂN TÍCH ĐỘ GIẬT (JERK & CHATTERING) — TEST CASE 3: PHANH KHẨN CẤP AEB"
    return "PHÂN TÍCH ĐỘ GIẬT (JERK & CHATTERING) — SMART CAR ACC"


def load_csv(path):
    t_s, v_meas, pwm, brake = [], [], [], []
    with open(path, "r", encoding="utf-8-sig") as f:
        reader = csv.DictReader(f)
        for row in reader:
            try:
                t_ms = float(row["Time_ms"])
                # Bỏ qua dòng đầu tiên nếu bị tràn uint32 (tránh tạo bước dt giả ~4ms gây gai đạo hàm tại t=0)
                if t_ms > 1_000_000_000:
                    continue
                t_s.append(t_ms / 1000.0)
                v_meas.append(float(row["V_meas_ms"]))
                pwm.append(float(row["PWM_pct"]))
                brake.append(int(float(row["Brake"])))
            except (KeyError, ValueError):
                continue
    t0 = t_s[0] if t_s else 0.0
    t_rel = [t - t0 for t in t_s]
    return t_rel, v_meas, pwm, brake


def moving_average(arr, window=5):
    """Bộ lọc trung bình trượt đối xứng giúp giữ biên độ giật vật lý và giảm nhiễu lượng tử 20ms."""
    n = len(arr)
    half = window // 2
    out = []
    for i in range(n):
        lo = max(0, i - half)
        hi = min(n, i + half + 1)
        out.append(sum(arr[lo:hi]) / (hi - lo))
    return out


def central_derivative(t, y):
    """Đạo hàm sai phân trung tâm dy/dt theo lưới thời gian thực tế t."""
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


def analyze_jerk(t, v_meas, pwm, brake):
    # 1. Làm mượt nhẹ vận tốc (cửa sổ 5 mẫu ~ 100ms) trước khi đạo hàm tính gia tốc a(t) và độ giật J(t)
    v_smooth = moving_average(v_meas, window=5)
    acc = central_derivative(t, v_smooth)
    acc_smooth = moving_average(acc, window=5)
    jerk = central_derivative(t, acc_smooth)

    # 2. Tốc độ biến thiên PWM (Chattering): delta PWM mỗi mẫu (%) và tốc độ đổi (%/s)
    dpwm_step = [0.0] + [pwm[i] - pwm[i - 1] for i in range(1, len(pwm))]
    abs_dpwm = [abs(x) for x in dpwm_step]

    # Chỉ tính chỉ số trên giai đoạn xe đang chuyển động / đang điều khiển (|v| > 0.005 hoặc |pwm| > 1 hoặc brake=1)
    active_idx = [
        i for i in range(len(t))
        if abs(v_meas[i]) > 0.005 or abs(pwm[i]) > 1.0 or brake[i] == 1
    ]
    if not active_idx:
        active_idx = list(range(len(t)))

    active_acc = [acc_smooth[i] for i in active_idx]
    active_jerk = [jerk[i] for i in active_idx]

    a_peak = max(abs(x) for x in active_acc)
    j_peak = max(abs(x) for x in active_jerk)
    j_rms = math.sqrt(sum(x * x for x in active_jerk) / len(active_jerk))

    # Tổng biến thiên điều khiển (Total Variation của PWM) & số lần giật xung mạnh (|ΔPWM| >= 8% trong 1 nhịp 20ms)
    pwm_tv = sum(abs_dpwm)
    dpwm_max = max(abs_dpwm)
    chatter_spikes = sum(1 for x in abs_dpwm if x >= 8.0)

    # Đếm số nhịp "nhích - dừng" (Stick-Slip pulses: v_meas nhảy từ < 0.02 lên >= 0.08 m/s)
    stick_slip_count = 0
    for i in range(1, len(v_meas)):
        if v_meas[i - 1] < 0.02 and v_meas[i] >= 0.08:
            stick_slip_count += 1

    return {
        "v_smooth": v_smooth,
        "acc": acc_smooth,
        "jerk": jerk,
        "dpwm_step": dpwm_step,
        "a_peak": a_peak,
        "j_peak": j_peak,
        "j_rms": j_rms,
        "pwm_tv": pwm_tv,
        "dpwm_max": dpwm_max,
        "chatter_spikes": chatter_spikes,
        "stick_slip_count": stick_slip_count,
        "active_dur": (t[active_idx[-1]] - t[active_idx[0]]) if len(active_idx) > 1 else 0.0,
    }


def plot_jerk_charts(csv_path, t, v_meas, pwm, brake, res):
    fig, axes = plt.subplots(4, 1, figsize=(10.5, 10.2), sharex=True)
    fig.suptitle(infer_title(csv_path), fontsize=12.2, fontweight="bold")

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

    def shade_brake(ax, add_label=False):
        for idx, (s, e) in enumerate(brake_spans):
            ax.axvspan(s, e, color="red", alpha=0.16, label="Short-Brake" if (add_label and idx == 0) else None)

    # 1. Vận tốc thô vs lọc (thấy rõ đi giật cục / stick-slip)
    ax = axes[0]
    ax.plot(t, v_meas, "-", color="#d62728", alpha=0.45, linewidth=1.2, label="Vận tốc thô $v_{meas}$ (Encoder 20 rãnh)")
    ax.plot(t, res["v_smooth"], "-", color="#1f77b4", linewidth=2.0, label="Vận tốc lọc trung bình 100 ms")
    ax.axhline(0, color="#555", linewidth=0.7)
    shade_brake(ax, add_label=True)
    ax.set_ylabel("Vận tốc (m/s)", fontweight="bold")
    ax.grid(True, linestyle=":", alpha=0.6)
    ax.legend(loc="best", fontsize=8.5)

    # 2. Gia tốc dọc a(t) = dv/dt
    ax = axes[1]
    ax.plot(t, res["acc"], "-", color="#2ca02c", linewidth=1.8, label=f"Gia tốc dọc $a(t) = dv/dt$ (Đỉnh: {res['a_peak']:.2f} m/s²)")
    ax.axhline(0, color="#555", linewidth=0.7)
    shade_brake(ax)
    ax.set_ylabel("Gia tốc (m/s²)", fontweight="bold")
    ax.grid(True, linestyle=":", alpha=0.6)
    ax.legend(loc="best", fontsize=8.5)

    # 3. Độ giật Jerk J(t) = da/dt (Thước đo trực tiếp độ êm dịu)
    ax = axes[2]
    ax.plot(t, res["jerk"], "-", color="#e65100", linewidth=1.7,
            label=f"Độ giật Jerk $J(t) = da/dt$ (RMS: {res['j_rms']:.2f} | Đỉnh: {res['j_peak']:.2f} m/s³)")
    ax.axhline(2.0, color="#1565c0", linestyle="--", linewidth=1.1, alpha=0.8, label="Ngưỡng êm dịu tham chiếu (±2.0 m/s³)")
    ax.axhline(-2.0, color="#1565c0", linestyle="--", linewidth=1.1, alpha=0.8)
    ax.axhline(0, color="#555", linewidth=0.7)
    shade_brake(ax)
    ax.set_ylabel("Độ giật Jerk (m/s³)", fontweight="bold")
    ax.grid(True, linestyle=":", alpha=0.6)
    ax.legend(loc="best", fontsize=8.5)

    # 4. Độ giật xung điều khiển ΔPWM mỗi chu kỳ 20ms (Control Chattering)
    ax = axes[3]
    ax.plot(t, res["dpwm_step"], "-", color="#7b1fa2", linewidth=1.5,
            label=f"Bước nhảy điều khiển ΔPWM/20ms (Lớn nhất: {res['dpwm_max']:.1f}% | Số cú giật ≥8%: {res['chatter_spikes']})")
    ax.axhline(8.0, color="#c62828", linestyle=":", linewidth=1.0, alpha=0.7)
    ax.axhline(-8.0, color="#c62828", linestyle=":", linewidth=1.0, alpha=0.7)
    ax.axhline(0, color="#555", linewidth=0.7)
    shade_brake(ax)
    ax.set_xlabel("Thời gian (giây)", fontweight="bold")
    ax.set_ylabel("ΔPWM (%)", fontweight="bold")
    ax.grid(True, linestyle=":", alpha=0.6)
    ax.legend(loc="best", fontsize=8.5)

    plt.tight_layout(rect=[0, 0, 1, 0.96])

    out_png = os.path.splitext(csv_path)[0] + "_jerk_chart.png"
    plt.savefig(out_png, dpi=300)
    print(f"[OK] Đã lưu đồ thị độ giật 300 DPI tại: {out_png}")
    plt.close(fig)


def main():
    if len(sys.argv) < 2 or not os.path.isfile(sys.argv[1]):
        print("Cách dùng: python tools/plot_jerk_analysis.py <duong_dan_file.csv>")
        sys.exit(1)

    csv_path = sys.argv[1]
    t, v_meas, pwm, brake = load_csv(csv_path)
    res = analyze_jerk(t, v_meas, pwm, brake)

    print(f"\n=== CHỈ SỐ ĐỘ GIẬT (JERK & CHATTERING): {os.path.basename(csv_path)} ===")
    print(f"• Gia tốc dọc cực đại |a|_max         : {res['a_peak']:.2f} m/s²")
    print(f"• Độ giật RMS (J_RMS - khi xe chạy)   : {res['j_rms']:.2f} m/s³")
    print(f"• Độ giật đỉnh |J|_max                : {res['j_peak']:.2f} m/s³")
    print(f"• Tổng biến thiên PWM (Total Var)     : {res['pwm_tv']:.1f} %")
    print(f"• Bước nhảy PWM lớn nhất |ΔPWM|_max   : {res['dpwm_max']:.1f} % / 20ms")
    print(f"• Số lần giật xung mạnh (|ΔPWM| ≥ 8%) : {res['chatter_spikes']} lần")
    print(f"• Số nhịp giật nhích-dừng (Stick-Slip): {res['stick_slip_count']} nhịp")

    plot_jerk_charts(csv_path, t, v_meas, pwm, brake, res)


if __name__ == "__main__":
    main()
