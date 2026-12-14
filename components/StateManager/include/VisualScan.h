#pragma once

#include <cstdint>
#include <optional>

namespace radio {

/**
 * @brief Visual Scan status as the radio reports it in VS0 (P1 0-2)
 *
 * VS0 P1 3 (restart) is a set-only action that resumes a paused scan, so it is not a
 * status: the radio answers 1 afterwards. While the scan is On or Paused the radio
 * refuses band, VFO A/B, memory and quick memory changes and will not transmit; it
 * turns the scan off at power-off.
 */
enum class VisualScan : uint8_t { Off = 0, On = 1, Paused = 2 };

// Status carried by a VS0 answer; nullopt for anything but 0-2.
[[nodiscard]] constexpr std::optional<VisualScan> visualScanFromAnswer(const int p1)
{
    switch (p1) {
    case 0:
        return VisualScan::Off;
    case 1:
        return VisualScan::On;
    case 2:
        return VisualScan::Paused;
    default:
        return std::nullopt;
    }
}

// True while the radio's Visual Scan restrictions apply (On or Paused).
[[nodiscard]] constexpr bool isVisualScanActive(const VisualScan status)
{
    return status != VisualScan::Off;
}

} // namespace radio
