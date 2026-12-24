#include "pid_controller.h"
#include <Arduino.h>

PIDController::PIDController(float kp, float ki, float kd, float tf, float outMin, float outMax)
    : _kp(kp), _ki(ki), _kd(kd), _tf(tf), _outMin(outMin), _outMax(outMax) {
    reset();
}

void PIDController::reset() {
    _integral = 0.0f;
    _prevMeasurement = 0.0f;
    _filteredDerivative = 0.0f;
    _firstRun = true;
}

void PIDController::setTunings(float kp, float ki, float kd, float tf) {
    _kp = kp;
    _ki = ki;
    _kd = kd;
    _tf = tf;
}

void PIDController::setOutputLimits(float outMin, float outMax) {
    _outMin = outMin;
    _outMax = outMax;
}

float PIDController::compute(float setpoint, float measurement, float dt) {
    if (dt <= 0.0f) return 0.0f;

    float error = setpoint - measurement;

    if (_firstRun) {
        _prevMeasurement = measurement;
        _firstRun = false;
    }

    // 1. Khâu tỉ lệ (P)
    float pTerm = _kp * error;

    // 2. Khâu đạo hàm trên biến đo + Bộ lọc thông thấp hằng số Tf (tránh Derivative Kick)
    float dTerm = 0.0f;
    if (_kd > 0.0f) {
        float rawDerivative = -(measurement - _prevMeasurement) / dt;
        if (_tf > 0.0f) {
            float alpha = dt / (_tf + dt);
            _filteredDerivative = _filteredDerivative + alpha * (rawDerivative - _filteredDerivative);
        } else {
            _filteredDerivative = rawDerivative;
        }
        dTerm = _kd * _filteredDerivative;
    }

    // 3. Khâu tích phân (I) kèm chống bão hòa (Anti-windup Clamping)
    float candidateIntegral = _integral + (_ki * error * dt);
    float unconstrainedOut = pTerm + candidateIntegral + dTerm;

    if (unconstrainedOut > _outMax) {
        // Chỉ tích phân nếu sai số giúp kéo đầu ra thoát khỏi vùng bão hòa trên
        if (error < 0.0f) {
            _integral = candidateIntegral;
        }
    } else if (unconstrainedOut < _outMin) {
        // Chỉ tích phân nếu sai số giúp kéo đầu ra thoát khỏi vùng bão hòa dưới
        if (error > 0.0f) {
            _integral = candidateIntegral;
        }
    } else {
        _integral = candidateIntegral;
    }

    // Tổng hợp và giới hạn đầu ra cuối cùng
    float output = pTerm + _integral + dTerm;
    output = constrain(output, _outMin, _outMax);

    _prevMeasurement = measurement;
    return output;
}