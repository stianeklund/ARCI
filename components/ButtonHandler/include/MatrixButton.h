#pragma once

#include "Button.h"
#include "TCA8418Handler.h"

/**
 * @brief Button press/hold state machine fed by TCA8418 key edges
 *
 * Long vs short is decided from event timestamps (see Button). The TCA8418
 * debounces in hardware.
 */
class MatrixButton {
public:
    explicit MatrixButton(TCA8418Handler::MatrixKey key, uint32_t longPressTime = 500);

    /**
     * @brief Apply a TCA8418 key edge
     * @param keyUp true for key up, false for key down. TCA8418Handler delivers
     *        this flag as its callback's isPressed argument.
     * @param eventTimeMs Timestamp (ms) of the physical key event. Long vs short is
     *        decided from these timestamps, not from when the queued event is processed.
     * @return true if the edge changed the key state; false for a repeated edge
     */
    bool updateState(bool keyUp, int64_t eventTimeMs);

    void update(int64_t nowMs); // Long-press detection for a key known to be held at nowMs
    void discardEvents();       // Consume pending one-shot events without acting (gated input)
    [[nodiscard]] bool isPressed() const;

    // One-shot press events
    bool wasLongPressed();    // Returns true once when long press is first detected
    bool wasShortPressed();   // Returns true once when short press is completed (on release)
    bool wasShortReleased();  // Same event as wasShortPressed()
    bool wasLongReleased();   // Returns true once when released after long press

private:
    Button m_button;
    TCA8418Handler::MatrixKey m_key;
    bool m_keyUp;  // Last applied TCA8418 state
};
