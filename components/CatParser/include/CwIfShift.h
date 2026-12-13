#pragma once

#include <optional>

/**
 * @brief TS-590SG DSP filter shift (IS) in CW/CW-R, per the CAT manual.
 *
 * The IS field takes 0000-9999 Hz, but the radio only uses 300-1000 Hz in 50 Hz
 * steps and rounds anything else: 299 or lower becomes 300, 1001 or higher 1000,
 * and an unlisted value the closest lower step (633 -> 600). IS is rejected in
 * every mode other than CW/CW-R.
 *
 * Menu EX040 (sidetone/pitch) uses the same grid: settings 0-14 are 300-1000 Hz
 * in 50 Hz steps (manual, EX menu table). A shift equal to the pitch centres the
 * passband on the tone being heard.
 */
namespace radio::cat::cw_if_shift {

inline constexpr int kMinHz = 300;
inline constexpr int kMaxHz = 1000;
inline constexpr int kStepHz = 50;
// Used for a reset when the pitch is unknown: the middle of the range.
inline constexpr int kMidHz = 650;

inline constexpr int kModeCw = 3;
inline constexpr int kModeCwR = 7;

constexpr bool appliesInMode(const int mode)
{
    return mode == kModeCw || mode == kModeCwR;
}

/// The shift the radio applies for a requested value (any int, not only 0-9999).
constexpr int effectiveHz(const int requestedHz)
{
    if (requestedHz <= kMinHz) {
        return kMinHz;
    }
    if (requestedHz >= kMaxHz) {
        return kMaxHz;
    }
    return requestedHz - (requestedHz - kMinHz) % kStepHz;
}

/// CW pitch in Hz for an EX040 setting (0-14); nullopt outside that range.
constexpr std::optional<int> pitchHzFromMenu040(const int setting)
{
    constexpr int kSettings = (kMaxHz - kMinHz) / kStepHz + 1;
    if (setting < 0 || setting >= kSettings) {
        return std::nullopt;
    }
    return kMinHz + setting * kStepHz;
}

// The manual's examples.
static_assert(effectiveHz(0) == 300 && effectiveHz(299) == 300 && effectiveHz(300) == 300);
static_assert(effectiveHz(633) == 600 && effectiveHz(649) == 600 && effectiveHz(650) == 650);
static_assert(effectiveHz(1000) == 1000 && effectiveHz(1001) == 1000 && effectiveHz(9999) == 1000);
static_assert(effectiveHz(-50) == 300);
static_assert(pitchHzFromMenu040(0) == 300 && pitchHzFromMenu040(10) == 800 && pitchHzFromMenu040(14) == 1000);
static_assert(!pitchHzFromMenu040(15) && !pitchHzFromMenu040(-1));
static_assert(effectiveHz(kMidHz) == kMidHz);

} // namespace radio::cat::cw_if_shift
