#include "display.h"

bool DisplayManager::begin() {
    if (!_oled.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
        _initialized = false;
        return false;
    }
    _initialized = true;
    _oled.clearDisplay();
    _oled.setTextSize(1);
    _oled.setTextColor(SSD1306_WHITE);
    _oled.setCursor(0, 0);
    _oled.println(F("HUST - SmartCar ACC"));
    _oled.println(F("Khoi dong he thong..."));
    _oled.display();
    return true;
}

void DisplayManager::update(float distMeas, float distSet, float velMeas, float velSet, float pwmPct, DriveMode mode) {
    if (!_initialized) return;

    _oled.clearDisplay();
    _oled.setCursor(0, 0);

    _oled.print(F("D: "));
    _oled.print(distMeas * 100.0f, 1);
    _oled.print(F("/"));
    _oled.print(distSet * 100.0f, 1);
    _oled.println(F(" cm"));

    _oled.print(F("V: "));
    _oled.print(velMeas, 2);
    _oled.print(F("/"));
    _oled.print(velSet, 2);
    _oled.println(F(" m/s"));

    _oled.print(F("PWM: "));
    _oled.print(pwmPct, 1);
    _oled.println(F(" %"));

    _oled.print(F("Mode: "));
    switch (mode) {
        case DriveMode::NORMAL_PID:  _oled.println(F("ACC PID")); break;
        case DriveMode::SHORT_BRAKE: _oled.println(F("SHORT-BRAKE!")); break;
        case DriveMode::COAST:       _oled.println(F("COAST")); break;
    }

    _oled.display();
}