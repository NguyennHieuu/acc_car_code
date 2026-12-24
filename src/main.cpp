#include <Arduino.h>
#include "config.h"
#include "pid_controller.h"
#include "motor_driver.h"
#include "sensors.h"
#include "display.h"
#include "wifi_logger.h"

// Khởi tạo các đối tượng hệ thống
MotorDriver    motor;
SensorManager  sensors;
DisplayManager display;
WifiLogger     wifiLogger;

// Khởi tạo 2 vòng PID theo đúng thông số mô phỏng
PIDController outerPID(OUTER_KP, OUTER_KI, OUTER_KD, OUTER_TF, OUTER_OUT_MIN, OUTER_OUT_MAX);
PIDController innerPID(INNER_KP, INNER_KI, INNER_KD, INNER_TF, INNER_OUT_MIN, INNER_OUT_MAX);

// Thông số tinh chỉnh động (khởi tạo từ config.h)
float dStandstillM = D_STANDSTILL_M;

// Biến trạng thái điều khiển
bool     accRunning       = false;
float    targetVelocityMS = 0.0f;
float    targetDistanceM  = D_STANDSTILL_M;
float    currentPwmPct    = 0.0f;

uint32_t runStartMillis    = 0;
uint32_t lastInnerMillis   = 0;
uint32_t lastOuterMillis   = 0;
uint32_t lastDisplayMillis = 0;
uint32_t brakeEndMillis    = 0;
bool     isBraking         = false;

// Biến chống dội nút BOOT (GPIO 0)
bool     lastBtnState     = HIGH;
uint32_t lastBtnToggleMs  = 0;

// Công thức khoảng cách an toàn động d(v)
float computeDynamicSafeDistance(float velocityMS) {
    float v = max(0.0f, velocityMS); // Chỉ cộng giãn cách động khi xe đang tiến
    float dynamicGap = (v * REACTION_TIME_S) + ((v * v) / (2.0f * MAX_BRAKE_DECEL));
    return dStandstillM + dynamicGap;
}

void startAccRun() {
    if (!sensors.isTofReady()) {
        Serial.println(F("[CANH BAO] Khong the chay ACC vi chua ket noi duoc VL53L1X!"));
        return;
    }
    outerPID.reset();
    innerPID.reset();
    sensors.resetEncoder();
    wifiLogger.clearLog();

    isBraking        = false;
    targetVelocityMS = 0.0f;
    currentPwmPct    = 0.0f;
    targetDistanceM  = dStandstillM;

    uint32_t now     = millis();
    runStartMillis   = now;
    lastInnerMillis  = now;
    lastOuterMillis  = now;
    accRunning       = true;

    Serial.println(F("\n>>> [START] BAT DAU CHAY TU HANH ACC & GHI LOG 50Hz <<<"));
    Serial.println(F("Time_ms,D_set_m,D_meas_m,V_set_ms,V_meas_ms,PWM_pct,Brake"));
}

void stopAccRun() {
    accRunning       = false;
    isBraking        = false;
    targetVelocityMS = 0.0f;
    currentPwmPct    = 0.0f;
    outerPID.reset();
    innerPID.reset();
    motor.coast();

    Serial.printf("\n>>> [STOP] DA DUNG XE! Tong so mau da luu trong RAM: %u <<<\n", wifiLogger.getSampleCount());
    Serial.println(F("Mo http://192.168.4.1 tren dien thoai/laptop de xem chi so & tai file acc_log.csv"));
}

void handleSerialInput() {
    if (!Serial.available()) return;
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd.equalsIgnoreCase("start") || cmd.equalsIgnoreCase("s")) {
        startAccRun();
    } else if (cmd.equalsIgnoreCase("stop") || cmd.equalsIgnoreCase("x")) {
        stopAccRun();
    }
}

void handleBootButton(uint32_t now) {
    bool state = digitalRead(PIN_START_BUTTON);
    if (lastBtnState == HIGH && state == LOW && (now - lastBtnToggleMs > 400)) {
        lastBtnToggleMs = now;
        if (accRunning) {
            stopAccRun();
        } else {
            startAccRun();
        }
    }
    lastBtnState = state;
}

void setup() {
    Serial.begin(115200);
    Serial.println(F("\n=== KHOI DONG HE THONG ACC CASCADED PID + WI-FI LOGGER ==="));

    pinMode(PIN_START_BUTTON, INPUT_PULLUP);
    motor.begin();

    // Khởi tạo Wi-Fi AP trước để luôn truy cập được 192.168.4.1
    wifiLogger.setCurrentTunings({OUTER_KP, INNER_OUT_MAX, D_STANDSTILL_M});
    wifiLogger.begin();

    bool tofOk = sensors.begin();
    display.begin();

    if (!tofOk) {
        Serial.println(F("[LOI] Khong tim thay cam bien VL53L1X! Kiem tra day SDA(21), SCL(22), 3.3V."));
    } else {
        Serial.println(F("[OK] Cam bien VL53L1X san sang."));
    }

    Serial.println(F("-------------------------------------------------------------"));
    Serial.printf("Wi-Fi AP   : %s (Pass: %s)\n", WIFI_AP_SSID, WIFI_AP_PASS);
    Serial.println(F("Giao dien  : http://192.168.4.1"));
    Serial.println(F("Trang thai : STANDBY (An toan - Bam CHAY ACC tren Web hoac nut BOOT)"));
    Serial.println(F("-------------------------------------------------------------"));

    uint32_t now = millis();
    lastInnerMillis   = now;
    lastOuterMillis   = now;
    lastDisplayMillis = now;
}

void loop() {
    uint32_t now = millis();

    // 1. Xử lý Web Server, nút BOOT và lệnh Serial
    wifiLogger.handleClient();
    handleBootButton(now);
    handleSerialInput();

    // Xử lý yêu cầu từ giao diện Web
    if (wifiLogger.consumeStopRequest()) {
        stopAccRun();
    }
    if (wifiLogger.consumeStartRequest()) {
        startAccRun();
    }

    TuneParams newTunes;
    if (wifiLogger.consumeTuneRequest(newTunes)) {
        outerPID.setTunings(newTunes.outerKp, OUTER_KI, OUTER_KD, OUTER_TF);
        innerPID.setOutputLimits(-newTunes.maxPwmPct, newTunes.maxPwmPct);
        dStandstillM = newTunes.dStandstillM;
        Serial.printf("[TUNE] Kp=%.2f | MaxPWM=%.1f%% | d0=%.2f m\n",
                      newTunes.outerKp, newTunes.maxPwmPct, dStandstillM);
    }

    // 2. Đọc cảm biến khoảng cách liên tục (non-blocking)
    sensors.updateDistance();
    float dMeas = sensors.getDistanceMeters();

    // 3. CHẾ ĐỘ CHỜ (STANDBY): Giữ động cơ tắt nhưng vẫn đọc cảm biến để căn khoảng cách
    if (!accRunning) {
        motor.coast();
        targetDistanceM = dStandstillM;

        if (now - lastInnerMillis >= INNER_LOOP_MS) {
            float dt = (now - lastInnerMillis) / 1000.0f;
            lastInnerMillis = now;
            sensors.updateSpeed(dt, 0);
        }
    } else {
        // CHẾ ĐỘ TỰ HÀNH ACC ĐANG CHẠY
        if (!sensors.isDistanceValid()) {
            motor.coast();
        } else {
            // 3A. VÒNG NGOÀI (DISTANCE CONTROL LOOP - 10 Hz)
            if (now - lastOuterMillis >= OUTER_LOOP_MS) {
                float dtOuter = (now - lastOuterMillis) / 1000.0f;
                lastOuterMillis = now;

                float vMeas = sensors.getVelocityMS();
                targetDistanceM = computeDynamicSafeDistance(vMeas);

                // Sai số khoảng cách: e_d = d_meas - d_setpoint
                float distError = dMeas - targetDistanceM;

                // Kích hoạt Phanh động (Short-Brake) khi xe tiến quá sát
                if ((dMeas < AEB_CRITICAL_DIST_M || distError < BRAKE_ERR_THRESHOLD) && vMeas > 0.05f) {
                    isBraking = true;
                    brakeEndMillis = now + SHORT_BRAKE_MS;
                    outerPID.reset();
                    innerPID.reset();
                    targetVelocityMS = 0.0f;
                } else if (fabs(distError) <= DISTANCE_DEADBAND) {
                    targetVelocityMS = 0.0f;
                } else {
                    targetVelocityMS = outerPID.compute(dMeas, targetDistanceM, dtOuter);
                }
            }

            // 3B. VÒNG TRONG (SPEED CONTROL LOOP - 50 Hz)
            if (now - lastInnerMillis >= INNER_LOOP_MS) {
                float dtInner = (now - lastInnerMillis) / 1000.0f;
                lastInnerMillis = now;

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

                // Ghi mẫu vào bộ đệm RAM (50 Hz) & xuất CSV ra Serial
                uint32_t relMs = (now >= runStartMillis) ? (now - runStartMillis) : 0;
                wifiLogger.addSample(relMs, targetDistanceM, dMeas, targetVelocityMS, vMeas, currentPwmPct, isBraking ? 1 : 0);

                Serial.printf("%lu,%.3f,%.3f,%.3f,%.3f,%.1f,%d\n",
                              static_cast<unsigned long>(relMs),
                              targetDistanceM, dMeas, targetVelocityMS, vMeas, currentPwmPct, isBraking ? 1 : 0);
            }
        }
    }

    // 4. Cập nhật dữ liệu Live cho Web UI
    LiveTelemetry live;
    live.accRunning  = accRunning;
    live.tofReady    = sensors.isTofReady();
    live.distValid   = sensors.isDistanceValid();
    live.dSet        = targetDistanceM;
    live.dMeas       = dMeas;
    live.vSet        = targetVelocityMS;
    live.vMeas       = sensors.getVelocityMS();
    live.pwmPct      = currentPwmPct;
    live.totalPulses = sensors.getTotalPulses();
    live.mode        = motor.getMode();
    wifiLogger.updateLive(live);

    // 5. Cập nhật màn hình OLED (4 Hz - Tách khỏi nhịp PID)
    if (now - lastDisplayMillis >= DISPLAY_LOOP_MS) {
        lastDisplayMillis = now;
        display.update(dMeas, targetDistanceM, sensors.getVelocityMS(), targetVelocityMS, currentPwmPct, motor.getMode());
    }
}
