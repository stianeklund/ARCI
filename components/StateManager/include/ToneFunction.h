#pragma once

#include <cstdint>
#include <optional>

namespace radio {

/**
 * @brief The radio's tone function, encoded as IF P13
 *
 * Tone, CTCSS and Cross Tone are mutually exclusive on the TS-590SG, so TO, CT and
 * IF P13 are three views of this one setting:
 *   IF P13  0 off, 1 Tone, 2 CTCSS, 3 Cross Tone
 *   TO P1   0 Tone off, 1 Tone on
 *   CT P1   0 CTCSS off, 1 CTCSS on, 2 Cross Tone on
 */
enum class ToneFunction : uint8_t { Off = 0, Tone = 1, Ctcss = 2, CrossTone = 3 };

[[nodiscard]] constexpr std::optional<ToneFunction> toneFunctionFromIf(const int p13)
{
    if (p13 < 0 || p13 > 3) {
        return std::nullopt;
    }
    return static_cast<ToneFunction>(p13);
}

[[nodiscard]] constexpr int ifValue(const ToneFunction function)
{
    return static_cast<int>(function);
}

// Which frequency index IF P14 carries: the Tone frequency (TN) when the function is
// off or Tone, the CTCSS frequency (CN) when it is CTCSS. Cross Tone transmits on the
// Tone frequency and receives on the CTCSS frequency; the manual does not say which
// one P14 then shows, so it is Unspecified.
enum class IfToneFrequency : uint8_t { Tone, Ctcss, Unspecified };

[[nodiscard]] constexpr IfToneFrequency ifToneFrequency(const ToneFunction function)
{
    switch (function) {
    case ToneFunction::Ctcss:
        return IfToneFrequency::Ctcss;
    case ToneFunction::CrossTone:
        return IfToneFrequency::Unspecified;
    default:
        return IfToneFrequency::Tone;
    }
}

[[nodiscard]] constexpr int toValue(const ToneFunction function)
{
    return function == ToneFunction::Tone ? 1 : 0;
}

[[nodiscard]] constexpr int ctValue(const ToneFunction function)
{
    switch (function) {
    case ToneFunction::Ctcss:
        return 1;
    case ToneFunction::CrossTone:
        return 2;
    default:
        return 0;
    }
}

// Applies TO P1 to the current function. TO0 turns Tone off and leaves CTCSS or
// Cross Tone alone. nullopt for a value outside 0-1.
[[nodiscard]] constexpr std::optional<ToneFunction> applyTo(const ToneFunction current, const int p1)
{
    switch (p1) {
    case 0:
        return current == ToneFunction::Tone ? ToneFunction::Off : current;
    case 1:
        return ToneFunction::Tone;
    default:
        return std::nullopt;
    }
}

// Applies CT P1 to the current function. CT0 turns CTCSS and Cross Tone off and
// leaves Tone alone. nullopt for a value outside 0-2.
[[nodiscard]] constexpr std::optional<ToneFunction> applyCt(const ToneFunction current, const int p1)
{
    switch (p1) {
    case 0:
        return current == ToneFunction::Ctcss || current == ToneFunction::CrossTone ? ToneFunction::Off : current;
    case 1:
        return ToneFunction::Ctcss;
    case 2:
        return ToneFunction::CrossTone;
    default:
        return std::nullopt;
    }
}

} // namespace radio
