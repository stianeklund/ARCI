#pragma once

#include <cstdint>

/**
 * @brief Debounce and press-length detection for one push switch.
 *
 * Takes the first edge at once and ignores the contact for DEBOUNCE_US after it. Call
 * update() on every pin change and periodically: the periodic call picks up a level that
 * settled during the debounce time, and reports a hold while the switch is still down.
 */
class PushSwitch {
public:
    enum class Event : uint8_t {
        None,
        Press,        // went down
        ShortRelease, // came up before HOLD_US
        Hold,         // down for HOLD_US; the release after it is not reported
    };

    static constexpr int64_t DEBOUNCE_US = 20'000;
    static constexpr int64_t HOLD_US = 500'000; // as the panel keys

    // Adopts the level found at start-up without reporting it.
    void reset(bool down);
    Event update(bool down, int64_t nowUs);

    bool isPressed() const { return m_pressed; }
    // True for windowUs after the last press or release.
    bool changedWithin(int64_t windowUs, int64_t nowUs) const;

private:
    bool m_pressed{false};
    bool m_reported{true}; // hold reported, or nothing left to report for this press
    bool m_hasChanged{false};
    int64_t m_lastChangeUs{0};
};
