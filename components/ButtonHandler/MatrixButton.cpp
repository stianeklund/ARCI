#include "include/MatrixButton.h"

#include "esp_log.h"
#include "soc/gpio_num.h"

static const char* TAG = "MatrixButton";

MatrixButton::MatrixButton(const TCA8418Handler::MatrixKey key, const uint32_t debounceTime, const uint32_t longPressTime)
    : m_button(GPIO_NUM_NC, debounceTime, longPressTime)  // Use dummy GPIO pin
    , m_key(key)
    , m_lastTcaState(true)  // TCA8418 starts with released state (true)
{
}

void MatrixButton::updateState(const bool pressed, const int64_t eventTimeMs) {
    // TCA8418 logic: pressed=false means button down, pressed=true means button up.
    // Button logic is the inverse. No long-press evaluation here: that would use
    // the processing time, and a queued press drained late would turn a tap into
    // a long press. Long presses come from the release timestamp or update(nowMs).
    if (pressed == m_lastTcaState) {
        return;
    }
    m_lastTcaState = pressed;

    const bool buttonPressed = !pressed;
    ESP_LOGD(TAG, "Key 0x%02X %s at %lld ms", static_cast<uint8_t>(m_key), buttonPressed ? "down" : "up",
             static_cast<long long>(eventTimeMs));
    if (buttonPressed) {
        m_button.handlePress(eventTimeMs);
    } else {
        m_button.handleRelease(eventTimeMs);
    }
}

void MatrixButton::update(const int64_t nowMs) {
    m_button.update(nowMs);
}

void MatrixButton::discardEvents() {
    m_button.discardEvents();
}

bool MatrixButton::wasPressed() {
    return m_button.wasPressed();
}

bool MatrixButton::wasReleased() {
    return m_button.wasReleased();
}

bool MatrixButton::isPressed() const {
    return m_button.isPressed();
}

bool MatrixButton::isLongPressed() const {
    return m_button.isLongPressed();
}

bool MatrixButton::hasStateChanged() const {
    return m_button.hasStateChanged();
}

int64_t MatrixButton::pressedTime() const {
    return m_button.pressedTime();
}

bool MatrixButton::wasLongPressed() {
    return m_button.wasLongPressed();
}

bool MatrixButton::wasShortPressed() {
    return m_button.wasShortPressed();
}

bool MatrixButton::wasShortReleased() {
    return m_button.wasShortReleased();
}

bool MatrixButton::wasLongReleased() {
    return m_button.wasLongReleased();
}