#pragma once

#include <array>
#include <cstddef>
#include <string_view>

namespace radio::cat {

/**
 * @brief A READ frame whose spec format carries a selector (e.g. "SQP1;").
 *
 * Most CAT reads are a bare prefix ("FA;"), so a frame with parameters is normally
 * a SET (client) or an ANSWER (radio). These commands are the exceptions. A frame is
 * the read form when its parameter block has the read form's width and every
 * character lies within [minimum[i], maximum[i]]. No SET or ANSWER form in the spec
 * has the same width as its command's read form.
 *
 * allowRemoteRead: frames from CommandSource::Remote are classified Read only for
 * the prefixes that were already treated that way (RRC-1258 style polls); for all
 * other prefixes a Remote frame stays an Answer.
 */
struct ParameterizedReadForm {
    std::string_view prefix;    ///< 2-character CAT prefix
    std::string_view minimum;   ///< lowest allowed character per parameter position
    std::string_view maximum;   ///< highest allowed character per parameter position
    bool allowRemoteRead = false;
};

// Source: formats.read + params in spec/ts590sg_cat_commands_v3.json.
// CD0/CD1 and VS0/VS3/VS4 are separate spec keys sharing a 2-letter prefix.
// MR P2 is a right-justified, space-padded channel (" 05"), so its hundreds digit
// may be a space.
inline constexpr std::array<ParameterizedReadForm, 12> PARAMETERIZED_READ_FORMS{{
    {"AG", "0",       "0",       true},  // AGP1;        P1 = 0
    {"AS", "000",     "039"},            // ASP1P2P2;    P1 = 0, P2 = channel 00-31
    {"CD", "0",       "1",       true},  // CD0; CD1;
    {"EQ", "00",      "17"},             // EQP1P2;      P1 = TX/RX, P2 = mode 0-7
    {"EX", "0000000", "0990000", true},  // EX[menu 000-099][0000];
    {"MR", "0 00",    "1399"},           // MRP1P2P2P2;  P1 = 0/1, P2 = " 00".."309"
    {"SM", "0",       "0",       true},  // SM0;
    {"SQ", "0",       "0"},              // SQP1;        P1 = 0
    {"SS", "00",      "94"},             // SSP1P2;      P1 = 0-9, P2 = 0-4
    {"SU", "0",       "1"},              // SUP1;        P1 = 0/1
    {"VS", "0",       "0"},              // VS0;
    {"VS", "3",       "4"},              // VS3; VS4;
}};

/// True when a character lies within one position's bounds. A ' ' lower bound
/// admits a space or a digit (space-padded numeric field), nothing in between.
constexpr bool isWithinBounds(const char c, const char minimum, const char maximum) {
    if (minimum == ' ') {
        return c == ' ' || (c >= '0' && c <= maximum);
    }
    return c >= minimum && c <= maximum;
}

/**
 * @brief True when prefix + params is the spec read form of a parameterised read.
 * @param prefix 2-character CAT prefix
 * @param params parameter block (between the prefix and ';')
 * @param fromRadio true for CommandSource::Remote frames
 */
constexpr bool isParameterizedRead(const std::string_view prefix, const std::string_view params,
                                   const bool fromRadio = false) {
    for (const auto& form : PARAMETERIZED_READ_FORMS) {
        if (form.prefix != prefix || params.size() != form.minimum.size() ||
            (fromRadio && !form.allowRemoteRead)) {
            continue;
        }
        bool matches = true;
        for (std::size_t i = 0; i < params.size() && matches; ++i) {
            matches = isWithinBounds(params[i], form.minimum[i], form.maximum[i]);
        }
        if (matches) {
            return true;
        }
    }
    return false;
}

static_assert(isParameterizedRead("SQ", "0"));
static_assert(!isParameterizedRead("SQ", "0050"));
static_assert(isParameterizedRead("EQ", "00"));
static_assert(!isParameterizedRead("EQ", "013"));
static_assert(isParameterizedRead("MR", "0 05"));
static_assert(isParameterizedRead("MR", "1300"));
static_assert(!isParameterizedRead("MR", "0!05"));
static_assert(isParameterizedRead("VS", "3"));
static_assert(!isParameterizedRead("VS", "2"));
static_assert(!isParameterizedRead("SQ", "0", true));
static_assert(isParameterizedRead("EX", "0060000", true));
static_assert(!isParameterizedRead("FA", "0"));

} // namespace radio::cat
