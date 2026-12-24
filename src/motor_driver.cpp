#include "motor_driver.h"
#include "config.h"
#include <esp_arduino_version.h>

namespace {
    constexpr uint8_t LEDC_CH_R = 0;
    constexpr uint8_t LEDC_CH_L = 1;

    inline void writePwmR(uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
        ledcWrite(PIN_BTS_R_PWM, duty);
#else
        ledcWrite(LEDC_CH_R, duty);
#endif
    }

    inline void writePwmL(uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
        ledcWrite(PIN_BTS_L_PWM, duty);
#else
        ledcWrite(LEDC_CH_L, duty);
#endif
    }
}

void MotorDriver::begin() {
    pinMode(PIN_BTS_R_EN, OUTPUT);
    pinMode(PIN_BTS_L_EN, OUTPUT);

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(PIN_BTS_R_PWM, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcAttach(PIN_BTS_L_PWM, PWM_FREQ_HZ, PWM_RES_BITS);
#else
    ledcSetup(LEDC_CH_R, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcSetup(LEDC_CH_L, PWM_FREQ_HZ, PWM_RES_BITS);

    ledcAttachPin(PIN_BTS_R_PWM, LEDC_CH_R);
    ledcAttachPin(PIN_BTS_L_PWM, LEDC_CH_L);
#endif

    coast();
}

void MotorDriver::setSignedPWM(float pwmPercent) {
    pwmPercent = constrain(pwmPercent, -100.0f, 100.0f);

    // Kích hoạt cầu H
    digitalWrite(PIN_BTS_R_EN, HIGH);
    digitalWrite(PIN_BTS_L_EN, HIGH);
    _mode = DriveMode::NORMAL_PID;

    uint16_t duty = static_cast<uint16_t>((fabs(pwmPercent) / 100.0f) * PWM_MAX_DUTY);

    if (pwmPercent > 0.5f) {
        // Chạy tiến
        writePwmR(duty);
        writePwmL(0);
        _direction = 1;
    } else if (pwmPercent < -0.5f) {
        // Chạy lùi
        writePwmR(0);
        writePwmL(duty);
        _direction = -1;
    } else {
        // Vùng chết PWM nhỏ -> Giữ đứng yên
        writePwmR(0);
        writePwmL(0);
        _direction = 0;
    }
}

void MotorDriver::applyShortBrake() {
    // R_EN = 1, L_EN = 1, R_PWM = 0, L_PWM = 0 -> Ngắn mạch 2 đầu động cơ qua MOSFET thấp
    digitalWrite(PIN_BTS_R_EN, HIGH);
    digitalWrite(PIN_BTS_L_EN, HIGH);
    writePwmR(0);
    writePwmL(0);
    _mode = DriveMode::SHORT_BRAKE;
}

void MotorDriver::coast() {
    digitalWrite(PIN_BTS_R_EN, LOW);
    digitalWrite(PIN_BTS_L_EN, LOW);
    writePwmR(0);
    writePwmL(0);
    _direction = 0;
    _mode = DriveMode::COAST;
}
