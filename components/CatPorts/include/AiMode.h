#pragma once

#include <cstdint>
#include <optional>

namespace radio {

/// A CAT port's Auto Information setting (AIP1; P1 is 0, 2 or 4 per the TS-590SG spec).
enum class AiMode : uint8_t { Off = 0, On = 2, BackupOn = 4 };

constexpr std::optional<AiMode> toAiMode(const int value)
{
    switch (value) {
    case 0:
        return AiMode::Off;
    case 2:
        return AiMode::On;
    case 4:
        return AiMode::BackupOn;
    default:
        return std::nullopt;
    }
}

constexpr int aiModeValue(const AiMode mode)
{
    return static_cast<int>(mode);
}

/// True when the port gets unsolicited updates (AI2 and AI4).
constexpr bool sendsAutoInformation(const AiMode mode)
{
    return mode != AiMode::Off;
}

} // namespace radio
