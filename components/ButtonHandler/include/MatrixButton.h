#pragma once

#include "Button.h"
#include "TCA8418Handler.h"

/**
 * @brief Wrapper class that provides Button-like interface for TCA8418 matrix keys
 *
 * Adapts TCA8418 raw key events to the Button press/hold state machine
 * (long press detection and one-shot events). The TCA8418 debounces in hardware.
 */

class MatrixButton {
public:
    explicit MatrixButton(TCA8418Handler::MatrixKey key, uint32_t longPressTime = 500);

    /**
     * @brief Apply a TCA8418 key edge
     * @param pressed The raw pressed state from TCA8418 (false = pressed, true = released)
     * @param eventTimeMs Timestamp (ms) of the physical key event (press or release).
     *        Long vs short is decided from these timestamps, not from when the
     *        queued event is processed.
     */
    void updateState(bool pressed, int64_t eventTimeMs);

    // Delegate to Button class methods
    void update(int64_t nowMs); // Long-press detection for a key known to be held at nowMs
    void discardEvents();       // Consume pending one-shot events without acting (gated input)
    [[nodiscard]] bool isPressed() const;
    [[nodiscard]] bool hasStateChanged() const;

    // One-shot press events
    bool wasLongPressed();    // Returns true once when long press is first detected
    bool wasShortPressed();    // Returns true once when short press is completed (on release)
    bool wasShortReleased();   // Returns true once when released after short press
    bool wasLongReleased();    // Returns true once when released after long press

    // Allow access to TCA state for transition detection
    [[nodiscard]] bool getLastTcaState() const { return m_lastTcaState; }

private:
    Button m_button;
    TCA8418Handler::MatrixKey m_key;
    bool m_lastTcaState;  // Track last TCA8418 state to detect changes
};