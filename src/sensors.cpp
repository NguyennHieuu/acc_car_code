#include "sensors.h"
#include "config.h"
#include <Wire.h>

namespace {
    volatile uint32_t g_pulseCount = 0;
    volatile uint32_t g_totalPulses = 0;
    volatile uint32_t g_lastPulseMicros = 0;

    void IRAM_ATTR encoderISR() {
        uint32_t now = micros();
        if (now - g_lastPulseMicros >= ENCODER_DEBOUNCE_US) {
            g_pulseCount = g_pulseCount + 1;
            g_totalPulses = g_totalPulses + 1;
            g_lastPulseMicros = now;
        }
    }
}

bool SensorManager::begin() {
    // Khởi tạo ngắt Encoder
    pinMode(PIN_ENCODER, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(PIN_ENCODER), encoderISR, RISING);

    // Khởi tạo bus I2C ổn định cho VL53L1X và OLED
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setClock(100000);
    delay(50);

    // Kiểm tra cảm biến VL53L1X có phản hồi tại địa chỉ 0x29 không
    Wire.beginTransmission(0x29);
    if (Wire.endTransmission() != 0) {
        _tofReady = false;
        return false;
    }

    _tof.setTimeout(50);
    if (!_tof.init()) {
        _tofReady = false;
        return false;
    }

    // Chế độ đo tầm trung (lên tới 3m), chu kỳ lấy mẫu ~33ms (~30Hz)
    _tof.setDistanceMode(VL53L1X::Medium);
    _tof.setMeasurementTimingBudget(33000);
    _tof.startContinuous(33);

    _tofReady = true;
    return true;
}

void SensorManager::updateDistance() {
    if (!_tofReady) return;
    if (_tof.dataReady()) {
        uint16_t rawMm = _tof.read(false);
        if (_tof.ranging_data.range_status == VL53L1X::RangeValid) {
            // Lọc thông thấp nhẹ cho tín hiệu khoảng cách để giảm nhiễu lượng tử mm
            float measuredM = rawMm / 1000.0f;
            if (!_distanceValid) {
                _distanceM = measuredM;
            } else {
                _distanceM = 0.7f * _distanceM + 0.3f * measuredM;
            }
            _distanceValid = true;
        }
    }
}

void SensorManager::updateSpeed(float dt, int8_t motorDirection) {
    if (dt <= 0.0f) return;

    noInterrupts();
    uint32_t pulses = g_pulseCount;
    g_pulseCount = 0;
    interrupts();

    // v = (Số xung / Số rãnh) * Chu vi bánh xe / dt
    float revolutions = static_cast<float>(pulses) / static_cast<float>(ENCODER_SLOTS);
    float speedMag = (revolutions * WHEEL_CIRCUM_M) / dt;

    // Gán dấu vận tốc theo chiều điều khiển hiện tại của động cơ (1 kênh encoder quang)
    float signedVel = speedMag * static_cast<float>(motorDirection);

    // Lọc thông thấp tốc độ để tránh giật khâu P/I vòng trong
    _velocityMS = 0.65f * _velocityMS + 0.35f * signedVel;
}

uint32_t SensorManager::getTotalPulses() const {
    noInterrupts();
    uint32_t total = g_totalPulses;
    interrupts();
    return total;
}

void SensorManager::resetEncoder() {
    noInterrupts();
    g_pulseCount = 0;
    g_totalPulses = 0;
    interrupts();
    _velocityMS = 0.0f;
}
