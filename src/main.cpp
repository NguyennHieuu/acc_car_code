#include <Arduino.h>
#include "config.h"
#include "pid_controller.h"
#include "motor_driver.h"
#include "sensors.h"
#include "display.h"

// Khởi tạo các đối tượng hệ thống
MotorDriver   motor;
SensorManager sensors;
DisplayManager display;

// Khởi tạo 2 vòng PID theo đúng thông số mô phỏng
PIDController outerPID(OUTER_KP, OUTER_KI, OUTER_KD, OUTER_TF, OUTER_OUT_MIN, OUTER_OUT_MAX);
PIDController innerPID(INNER_KP, INNER_KI, INNER_KD, INNER_TF, INNER_OUT_MIN, INNER_OUT_MAX);

// Biến trạng thái điều khiển
float targetVelocityMS = 0.0f;
float targetDistanceM  = D_STANDSTILL_M;
float currentPwmPct    = 0.0f;

uint32_t lastInnerMillis   = 0;
uint32_t lastOuterMillis   = 0;
uint32_t lastDisplayMillis = 0;
uint32_t brakeEndMillis    = 0;
bool     isBraking         = false;

// Công thức khoảng cách an toàn động d(v) theo mục 10 đề cương
float computeDynamicSafeDistance(float velocityMS) {
    float v = max(0.0f, velocityMS); // Chỉ cộng giãn cách động khi xe đang tiến
    float dynamicGap = (v * REACTION_TIME_S) + ((v * v) / (2.0f * MAX_BRAKE_DECEL));
    return D_STANDSTILL_M + dynamicGap;
}

void setup() {
    Serial.begin(115200);
    Serial.println(F("\n=== KHOI DONG HE THONG ACC CASCADED PID ==="));

    motor.begin();
    display.begin();

    if (!sensors.begin()) {
        Serial.println(F("[LOI] Khong tim thay cam bien VL53L1X! Kiem tra day I2C."));
        while (true) {
            motor.coast();
            delay(500);
        }
    }

    Serial.println(F("[OK] Cam bien VL53L1X san sang."));
    Serial.println(F("Time_ms,D_set_m,D_meas_m,V_set_ms,V_meas_ms,PWM_pct,Brake"));

    uint32_t now = millis();
    lastInnerMillis   = now;
    lastOuterMillis   = now;
    lastDisplayMillis = now;
}

void loop() {
    uint32_t now = millis();

    // 1. Đọc cảm biến khoảng cách liên tục (non-blocking)
    sensors.updateDistance();

    // Chờ đến khi có dữ liệu khoảng cách hợp lệ đầu tiên mới chạy PID
    if (!sensors.isDistanceValid()) {
        motor.coast();
        return;
    }

    float dMeas = sensors.getDistanceMeters();

    // 2. VÒNG NGOÀI (DISTANCE CONTROL LOOP - 10 Hz)
    if (now - lastOuterMillis >= OUTER_LOOP_MS) {
        float dtOuter = (now - lastOuterMillis) / 1000.0f;
        lastOuterMillis = now;

        float vMeas = sensors.getVelocityMS();
        targetDistanceM = computeDynamicSafeDistance(vMeas);

        // Sai số khoảng cách: e_d = d_meas - d_setpoint
        // d_meas > d_setpoint => e_d > 0 => v_des > 0 (xe tiến)
        // d_meas < d_setpoint => e_d < 0 => v_des < 0 (xe lùi)
        float distError = dMeas - targetDistanceM;

        // Kiểm tra điều kiện kích hoạt Phanh động (Short-Brake) khi xe tiến quá sát
        if ((dMeas < AEB_CRITICAL_DIST_M || distError < BRAKE_ERR_THRESHOLD) && vMeas > 0.05f) {
            isBraking = true;
            brakeEndMillis = now + SHORT_BRAKE_MS;
            outerPID.reset();
            innerPID.reset();
            targetVelocityMS = 0.0f;
        } else if (fabs(distError) <= DISTANCE_DEADBAND) {
            // Trong vùng chết an toàn -> Giữ vận tốc mong muốn = 0 để tránh rung lắc
            targetVelocityMS = 0.0f;
        } else {
            // Truyền (dMeas, targetDistanceM) để error = dMeas - targetDistanceM
            targetVelocityMS = outerPID.compute(dMeas, targetDistanceM, dtOuter);
        }
    }

    // 3. VÒNG TRONG (SPEED CONTROL LOOP - 50 Hz)
    if (now - lastInnerMillis >= INNER_LOOP_MS) {
        float dtInner = (now - lastInnerMillis) / 1000.0f;
        lastInnerMillis = now;

        // Cập nhật vận tốc thực tế từ Encoder
        sensors.updateSpeed(dtInner, motor.getCurrentDirection());
        float vMeas = sensors.getVelocityMS();

        if (isBraking) {
            if (now < brakeEndMillis && dMeas < targetDistanceM) {
                motor.applyShortBrake();
                currentPwmPct = 0.0f;
            } else {
                isBraking = false;
                innerPID.reset();
            }
        }

        if (!isBraking) {
            if (targetVelocityMS == 0.0f && fabs(vMeas) < 0.02f) {
                currentPwmPct = 0.0f;
                innerPID.reset();
                motor.setSignedPWM(0.0f);
            } else {
                currentPwmPct = innerPID.compute(targetVelocityMS, vMeas, dtInner);
                motor.setSignedPWM(currentPwmPct);
            }
        }

        // Xuất Telemetry qua Serial để vẽ đồ thị đáp ứng trên PC (Teleplot / Serial Plotter)
        Serial.printf("%lu,%.3f,%.3f,%.3f,%.3f,%.1f,%d\n",
                      now, targetDistanceM, dMeas, targetVelocityMS, vMeas, currentPwmPct, isBraking ? 1 : 0);
    }

    // 4. CẬP NHẬT MÀN HÌNH OLED (4 Hz - Tách khỏi nhịp PID)
    if (now - lastDisplayMillis >= DISPLAY_LOOP_MS) {
        lastDisplayMillis = now;
        display.update(dMeas, targetDistanceM, sensors.getVelocityMS(), targetVelocityMS, currentPwmPct, motor.getMode());
    }
}