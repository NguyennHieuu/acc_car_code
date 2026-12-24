#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

class PIDController {
public:
    PIDController(float kp, float ki, float kd, float tf, float outMin, float outMax);

    // Tính toán đầu ra PID với chu kỳ lấy mẫu dt (giây)
    float compute(float setpoint, float measurement, float dt);

    // Đặt lại trạng thái tích phân và bộ lọc khi chuyển chế độ (ví dụ sau khi phanh)
    void reset();

    // Cập nhật động hệ số nếu cần tinh chỉnh thực nghiệm
    void setTunings(float kp, float ki, float kd, float tf);

    // Cập nhật giới hạn đầu ra (ví dụ giới hạn PWM tối đa khi thử nghiệm trên sàn)
    void setOutputLimits(float outMin, float outMax);

private:
    float _kp;
    float _ki;
    float _kd;
    float _tf;
    float _outMin;
    float _outMax;

    float _integral;
    float _prevMeasurement;
    float _filteredDerivative;
    bool  _firstRun;
};

#endif // PID_CONTROLLER_H