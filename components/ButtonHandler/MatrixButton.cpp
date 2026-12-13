#include "include/MatrixButton.h"

#include "esp_log.h"

static const char* TAG = "MatrixButton";

MatrixButton::MatrixButton(const TCA8418Handler::MatrixKey key, const uint32_t longPressTime)
    : m_button(longPressTime)
    , m_key(key)
    , m_keyUp(true)
{
}

bool MatrixButton::updateState(const bool keyUp, const int64_t eventTimeMs) {
    // No long-press evaluation here: that would use the processing time, and a
    // queued press drained late would turn a tap into a long press. Long presses
    // come from the release timestamp or update(nowMs).
    if (keyUp == m_keyUp) {
        return false;
    }
    m_keyUp = keyUp;

    ESP_LOGD(TAG, "Key 0x%02X %s at %lld ms", static_cast<uint8_t>(m_key), keyUp ? "up" : "down",
             static_cast<long long>(eventTimeMs));
    if (keyUp) {
        m_button.handleRelease(eventTimeMs);
    } else {
        m_button.handlePress(eventTimeMs);
    }
    return true;
}

void MatrixButton::update(const int64_t nowMs) {
    m_button.update(nowMs);
}

void MatrixButton::discardEvents() {
    m_button.discardEvents();
}

bool MatrixButton::isPressed() const {
    return m_button.isPressed();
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
