#include "Button.h"

Button::Button(const uint32_t longPressTime)
    : m_longPressTime(longPressTime),
      m_state(false),
      m_stateChanged(false),
      m_pressedTime(0),
      m_longPressed(false),
      m_longPressReported(false),
      m_releasePending(false) {
}

bool Button::hasStateChanged() const { return m_stateChanged; }

void Button::update(const int64_t nowMs) {
    if (m_state && !m_longPressed && (nowMs - m_pressedTime >= m_longPressTime)) {
        m_longPressed = true;
    }
}

void Button::handlePress(const int64_t pressMs) {
    // Debouncing is done by the TCA8418; a repeated press edge is ignored.
    if (!m_state) {
        m_state = true;
        m_stateChanged = true;
        m_pressedTime = pressMs;
        m_longPressed = false;
        m_longPressReported = false;
        m_releasePending = false;
    }
}

void Button::handleRelease(const int64_t releaseMs) {
    if (m_state) {
        m_state = false;
        m_stateChanged = true;
        m_releasePending = true;
        // Decide from the edge timestamps, so a hold whose long-press time was
        // never observed while held (owner busy, or between two update() calls)
        // is still classified correctly.
        if (releaseMs - m_pressedTime >= m_longPressTime) {
            m_longPressed = true;
        }
    }
}

bool Button::isPressed() const {
    return m_state;
}

bool Button::wasLongPressed() {
    if (m_longPressed && !m_longPressReported) {
        m_longPressReported = true;
        return true;
    }
    return false;
}

bool Button::wasShortPressed() {
    if (m_releasePending && !m_longPressed) {
        m_releasePending = false;
        return true;
    }
    return false;
}

bool Button::wasShortReleased() {
    return wasShortPressed();
}

bool Button::wasLongReleased() {
    if (m_releasePending && m_longPressed) {
        m_releasePending = false;
        return true;
    }
    return false;
}

void Button::discardEvents() {
    m_stateChanged = false;
    m_longPressReported = m_longPressed;
    m_releasePending = false;
}