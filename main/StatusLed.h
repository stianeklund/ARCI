#pragma once

#include "led_strip.h"

#include <cstdint>

// The board's single WS2812 status LED: red while the radio is off, green while it is on.
class StatusLed {
public:
    StatusLed() = default;
    ~StatusLed();
    StatusLed(const StatusLed &) = delete;
    StatusLed &operator=(const StatusLed &) = delete;

    // Creates the RMT-driven strip on PIN_LED and turns it off. Logs and leaves the LED
    // unusable on failure; every other call is then a no-op with a warning.
    void initialize();

    void showRadioPower(bool radioOn);

private:
    void setColor(uint8_t red, uint8_t green, uint8_t blue, uint8_t brightnessPercent);

    led_strip_handle_t handle_ = nullptr;
};
