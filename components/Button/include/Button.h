#pragma once

#include <cstdint>

#include "driver/gpio.h"

/**
 * @brief Press/hold state machine for one key, driven by timestamped edges.
 *
 * Long vs short is decided only from event timestamps, never from the time the
 * owner happens to process an event (a queued event can be drained long after it
 * happened):
 * - on release: long when releaseMs - pressMs >= longPressTime;
 * - while held: update(nowMs) declares long once nowMs - pressMs >= longPressTime.
 *   The caller must pass a nowMs at which it knows the key was still held, i.e. a
 *   time taken after every earlier edge has been applied.
 *
 * The was*() accessors are one-shot: each reports its event once per press.
 * wasShortPressed() and wasShortReleased() are the same event (consuming one
 * consumes the other). A long press first detected at release reports both
 * wasLongPressed() and wasLongReleased().
 */
class Button {
public:
    // NOTE: pin and debounceTime are unused: TCA8418 matrix keys are debounced in hardware.
    explicit Button(gpio_num_t pin, uint32_t debounceTime = 50, uint32_t longPressTime = 1000);

    void update(int64_t nowMs);          // Declares a long press for a key still held at nowMs
    void handlePress(int64_t pressMs);   // Key went down at pressMs
    void handleRelease(int64_t releaseMs); // Key went up at releaseMs

    [[nodiscard]] bool isPressed() const;
    [[nodiscard]] bool hasStateChanged() const;
    bool wasPressed();
    bool wasReleased();
    [[nodiscard]] bool isLongPressed() const;
    [[nodiscard]] int64_t pressedTime() const;

    bool wasLongPressed();     // Once, when the hold first reaches the long-press time
    bool wasShortPressed();    // Once, on release of a short press
    bool wasShortReleased();   // Same event as wasShortPressed()
    bool wasLongReleased();    // Once, on release of a long press

    // Consume every pending one-shot event without acting on it (used when input
    // is gated, so a suppressed press cannot fire later).
    void discardEvents();

private:
    const uint32_t m_longPressTime;

    bool m_state;               // Key currently held
    bool m_stateChanged;        // Edge not yet consumed by wasPressed()/wasReleased()
    int64_t m_pressedTime;      // Timestamp (ms) of the current/last press edge
    bool m_longPressed;         // Current/last press reached the long-press time
    bool m_longPressReported;   // wasLongPressed() already reported this press
    bool m_releasePending;      // Release not yet consumed by a was*Released()/wasShortPressed()
};
