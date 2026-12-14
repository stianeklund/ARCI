#pragma once

#include <atomic>
#include <cstdint>

namespace radio {

/**
 * @brief Settings that exist only in ARCI, not in the radio
 *
 * Every other RadioState field mirrors radio state. These are set through ARCI's
 * own UI commands and never come from a radio answer.
 */
struct ArciSettings {
    // Show FA/FB/IF to the display and CAT clients as transverter frequencies
    // (radio frequency shifted by the XO offset). Session-only.
    std::atomic<bool> transverterOffsetEnabled{false};

    // Per-band ATU policy, persisted in NVS. Bit positions follow bandNumber
    // (0=1.8 MHz ... 9=50 MHz, 10=general coverage). A configured band applies its
    // enabled bit (1=IN, 0=THRU) when it becomes the receive band.
    std::atomic<uint16_t> tunerConfiguredBands{0};
    std::atomic<uint16_t> tunerEnabledBands{0};

    // Auto IF-filter follow on split+CW (UIFF). UI-synced with the display, which
    // owns its persistence, so it resets to false on boot. Drives
    // RadioManager::applyAutoFilterPolicy().
    std::atomic<bool> autoFilterBSplitCw{false};
};

} // namespace radio
