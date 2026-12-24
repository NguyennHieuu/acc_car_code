#ifndef WIFI_LOGGER_H
#define WIFI_LOGGER_H

#include <Arduino.h>
#include "motor_driver.h"

struct LogSample {
    uint32_t timeMs;
    float    dSet;
    float    dMeas;
    float    vSet;
    float    vMeas;
    float    pwmPct;
    uint8_t  brake;
};

struct LiveTelemetry {
    bool      accRunning;
    bool      tofReady;
    bool      distValid;
    float     dSet;
    float     dMeas;
    float     vSet;
    float     vMeas;
    float     pwmPct;
    uint32_t  totalPulses;
    DriveMode mode;
};

struct TuneParams {
    float outerKp;
    float maxPwmPct;
    float dStandstillM;
};

class WifiLogger {
public:
    void begin();
    void handleClient();

    void clearLog();
    void addSample(uint32_t relTimeMs, float dSet, float dMeas, float vSet, float vMeas, float pwmPct, uint8_t brake);
    void updateLive(const LiveTelemetry& live);

    bool consumeStartRequest();
    bool consumeStopRequest();
    bool consumeTuneRequest(TuneParams& outParams);

    void setCurrentTunings(const TuneParams& params);

    uint16_t getSampleCount() const { return _sampleCount; }
    bool     isLogFull() const { return _sampleCount >= _maxSamples; }

private:
    void handleRoot();
    void handleStatus();
    void handleStart();
    void handleStop();
    void handleClear();
    void handleTune();
    void handleDownloadCsv();

    static constexpr uint16_t _maxSamples = 1500;
    LogSample     _buffer[_maxSamples];
    uint16_t      _sampleCount = 0;
    LiveTelemetry _live = {};
    TuneParams    _tunings = {1.5f, 58.0f, 0.25f};

    bool _startReq = false;
    bool _stopReq  = false;
    bool _tuneReq  = false;
};

#endif // WIFI_LOGGER_H

