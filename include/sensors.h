#ifndef SENSORS_H
#define SENSORS_H

#include <Arduino.h>
#include <VL53L1X.h>

class SensorManager {
public:
    bool begin();

    // Cập nhật khoảng cách từ VL53L1X (non-blocking)
    void updateDistance();

    // Tính vận tốc thực tế (m/s) từ xung Encoder trong khoảng thời gian dt (giây)
    void updateSpeed(float dt, int8_t motorDirection);

    float    getDistanceMeters() const { return _distanceM; }
    float    getVelocityMS() const { return _velocityMS; }
    bool     isDistanceValid() const { return _distanceValid; }
    bool     isTofReady() const { return _tofReady; }
    uint32_t getTotalPulses() const;
    void     resetEncoder();

private:
    VL53L1X _tof;
    float   _distanceM     = 0.0f;
    float   _velocityMS    = 0.0f;
    bool    _distanceValid = false;
    bool    _tofReady      = false;
};

#endif // SENSORS_H
