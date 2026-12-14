#pragma once

#include <atomic>
#include <cstdint>

namespace radio {

/// A gain knob (RF or AF) being turned: radio answers for that gain are ignored for a
/// short window after each detent, so polling does not snap the value back.
struct GainKnobActivity {
    std::atomic<bool> adjusting{false};
    std::atomic<uint64_t> lastAdjustUs{0}; // Set on every detent
};

/// What the operator is doing on the front panel, for code that must not fight it
/// (forwarding, auto-queries, the display wake logic).
struct PanelActivity {
    std::atomic<bool> vfoKnobActive{false}; // A VFO encoder gesture is in progress
    std::atomic<uint64_t> vfoKnobStopUs{0}; // When the last gesture ended (FA/FB grace window); 0 when spent
    std::atomic<uint64_t> lastButtonUs{0};  // Last panel key press
    std::atomic<uint64_t> lastEncoderUs{0}; // Last encoder detent, any encoder
    GainKnobActivity rfGainKnob;
    GainKnobActivity afGainKnob;
};

} // namespace radio
