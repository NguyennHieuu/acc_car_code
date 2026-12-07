#ifndef DISPLAY_H
#define DISPLAY_H

#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "motor_driver.h"

class DisplayManager {
public:
    bool begin();
    void update(float distMeas, float distSet, float velMeas, float velSet, float pwmPct, DriveMode mode);

private:
    Adafruit_SSD1306 _oled = Adafruit_SSD1306(128, 64, &Wire, -1);
    bool _initialized = false;
};

#endif // DISPLAY_H