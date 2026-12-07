#ifndef MOTOR_DRIVER_H
#define MOTOR_DRIVER_H

#include <Arduino.h>

enum class DriveMode {
    COAST,       // Thả trôi tự do (R_EN=0, L_EN=0)
    NORMAL_PID,  // Chạy tiến/lùi theo PWM PID (R_EN=1, L_EN=1)
    SHORT_BRAKE  // Phanh động ngắn mạch cuộn dây (R_EN=1, L_EN=1, R_PWM=0, L_PWM=0)
};

class MotorDriver {
public:
    void begin();

    // Xuất lệnh điều khiển theo giá trị PWM có dấu (-100% đến +100%)
    // Dương (+): Tiến | Âm (-): Lùi | 0: Dừng/Phanh
    void setSignedPWM(float pwmPercent);

    // Kích hoạt phanh động Short-Brake (định luật Lenz)
    void applyShortBrake();

    // Thả trôi tự do (ngắt cầu H)
    void coast();

    // Lấy chiều chạy hiện tại (+1: tiến, -1: lùi, 0: đứng yên) để xác định dấu vận tốc Encoder
    int8_t getCurrentDirection() const { return _direction; }
    DriveMode getMode() const { return _mode; }

private:
    int8_t _direction = 0;
    DriveMode _mode = DriveMode::COAST;
};

#endif // MOTOR_DRIVER_H