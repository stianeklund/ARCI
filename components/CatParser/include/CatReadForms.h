#pragma once

#include <algorithm>
#include <array>
#include <string_view>

#include "CatSpec.h"

namespace radio::cat {

/**
 * @brief Prefixes whose parameterised read is a Read even when it comes from the radio.
 *
 * Frames from CommandSource::Remote are classified Read only for these prefixes
 * (RRC-1258 style polls: AG0;, CD0;, SM0;, EX...0000;); every other selector frame
 * from the radio stays an Answer. This is ARCI routing policy, not spec knowledge.
 */
inline constexpr std::array<std::string_view, 4> REMOTE_READ_PREFIXES{"AG", "CD", "EX", "SM"};

/**
 * @brief True when prefix + params is the spec read form of a parameterised read.
 *
 * Most CAT reads are a bare prefix ("FA;"), so a frame with parameters is normally a
 * SET (client) or an ANSWER (radio). The exceptions are the spec read forms that carry
 * a selector (SQ0;, EQ00;, MR0 05;, EX0060000;, CD1;, VS3;, ...), taken from the
 * generated spec table: widths, types, ranges and literals must all match. No SET or
 * ANSWER form in the spec has the same shape as its command's read form.
 *
 * @param prefix 2-character CAT prefix
 * @param params parameter block (between the prefix and ';')
 * @param fromRadio true for CommandSource::Remote frames
 */
constexpr bool isParameterizedRead(const std::string_view prefix, const std::string_view params,
                                   const bool fromRadio = false)
{
    if (params.empty()) {
        return false;
    }
    if (fromRadio && std::ranges::find(REMOTE_READ_PREFIXES, prefix) == REMOTE_READ_PREFIXES.end()) {
        return false;
    }
    return spec::isReadForm(prefix, params);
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
// Ranges come from the spec: AS channels 00-31, MR channels 000-309 (300-309 are the
// section channels its P2 description lists).
static_assert(isParameterizedRead("AS", "031") && !isParameterizedRead("AS", "032"));
static_assert(isParameterizedRead("MR", "0309") && !isParameterizedRead("MR", "0310"));

} // namespace radio::cat
