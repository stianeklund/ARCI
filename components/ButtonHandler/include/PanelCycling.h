#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

// Pure front-panel stepping rules: no radio access, so they are tested directly.
// Band numbers follow the TS-590SG BU/BD P1 enum (00 = 1.8 MHz ... 09 = 50 MHz,
// 10 = GENE). Mode numbers follow the MD P1 enum (0 and 8 are "setting failure").
namespace panel {

enum class Step : uint8_t {
    Up,
    Down,
};

inline constexpr int kHighestHamBand = 9; // 50 MHz; BND+/BND- never select GENE
inline constexpr int kGeneBand = 10;

inline constexpr int8_t kModeLsb = 1;
inline constexpr int8_t kModeUsb = 2;
inline constexpr int8_t kModeCw = 3;
inline constexpr int8_t kModeFm = 4;
inline constexpr int8_t kModeAm = 5;
inline constexpr int8_t kModeFsk = 6;
inline constexpr int8_t kModeCwR = 7;
inline constexpr int8_t kModeFskR = 9;

inline constexpr std::array<const char *, kGeneBand + 1> kBandNames{
    "1.8MHz", "3.5MHz", "7MHz", "10MHz", "14MHz", "18MHz", "21MHz", "24MHz", "28MHz", "50MHz", "GENE"};
inline constexpr std::array<const char *, 10> kModeNames{"Invalid", "LSB", "USB",  "CW",      "FM",
                                                         "AM",      "FSK", "CW-R", "Invalid", "FSK-R"};

// Every BU/BD band number, GENE included, has band stacking slots.
constexpr bool hasBandSlots(const int band)
{
    return band >= 0 && band <= kGeneBand;
}

// Band selected by a BND+/BND- short press. The cycle is 1.8-50 MHz; GENE and
// out-of-range values enter it at the wrap point (Up -> 1.8 MHz, Down -> 50 MHz).
constexpr int nextBand(const int band, const Step step)
{
    if (step == Step::Up) {
        return (band < 0 || band >= kHighestHamBand) ? 0 : band + 1;
    }
    return (band <= 0 || band > kHighestHamBand) ? kHighestHamBand : band - 1;
}

// 160, 80 and 40 m, where LSB is the conventional voice sideband.
constexpr bool isLsbBand(const uint64_t frequencyHz)
{
    return (frequencyHz >= 1800000 && frequencyHz <= 2000000) || (frequencyHz >= 3500000 && frequencyHz <= 4000000) ||
           (frequencyHz >= 7000000 && frequencyHz <= 7300000);
}

// MODE short press: SSB (LSB or USB by band) -> CW -> AM -> FSK -> SSB. CW-R, FSK-R
// and FM continue from CW, FSK and AM; any other mode starts the cycle at SSB.
constexpr int8_t nextCycleMode(const int8_t currentMode, const uint64_t rxFrequencyHz)
{
    const std::array<int8_t, 4> cycle{isLsbBand(rxFrequencyHz) ? kModeLsb : kModeUsb, kModeCw, kModeAm, kModeFsk};

    int8_t normalized = currentMode;
    if (normalized == kModeCwR)
        normalized = kModeCw;
    else if (normalized == kModeFskR)
        normalized = kModeFsk;
    else if (normalized == kModeFm)
        normalized = kModeAm;

    for (size_t i = 0; i < cycle.size(); ++i) {
        if (cycle[i] == normalized) {
            return cycle[(i + 1) % cycle.size()];
        }
    }
    return cycle[0];
}

// MODE long press: the mode's pair (LSB/USB, CW/CW-R, FM/AM, FSK/FSK-R). A mode
// without a pair gets LSB at or below 10 MHz, else USB.
constexpr int8_t alternateMode(const int8_t currentMode, const uint64_t frequencyHz)
{
    switch (currentMode) {
    case kModeLsb:
        return kModeUsb;
    case kModeUsb:
        return kModeLsb;
    case kModeCw:
        return kModeCwR;
    case kModeCwR:
        return kModeCw;
    case kModeFm:
        return kModeAm;
    case kModeAm:
        return kModeFm;
    case kModeFsk:
        return kModeFskR;
    case kModeFskR:
        return kModeFsk;
    default:
        return frequencyHz <= 10000000 ? kModeLsb : kModeUsb;
    }
}

constexpr const char *bandName(const int band)
{
    return hasBandSlots(band) ? kBandNames[static_cast<size_t>(band)] : "Unknown";
}

// RadioState::vfo.mode is -1 until the first MD answer.
constexpr const char *modeName(const int mode)
{
    return (mode >= 0 && static_cast<size_t>(mode) < kModeNames.size()) ? kModeNames[static_cast<size_t>(mode)]
                                                                        : "Unknown";
}

} // namespace panel
