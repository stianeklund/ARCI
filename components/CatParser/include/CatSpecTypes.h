#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace radio::cat::spec {

/// Which spec format a frame follows ("formats" keys in the JSON spec).
enum class FrameKind : std::uint8_t { Set, Read, Answer };

/// How a parameter's characters are checked. tools/gen_cat_spec.py maps the spec
/// types onto these (e.g. spec "const", "character" and "spaces" all become Const).
enum class ParamType : std::uint8_t {
    Number,        ///< `width` digits whose value lies in [min, max]
    PaddedNumber,  ///< as Number, but leading zeros may be spaces (MR channel " 05")
    Digits,        ///< `width` digits; the spec gives no range (frequencies, "see MD" fields)
    Enum,          ///< one of the `width`-character values concatenated in `values`
    Const,         ///< exactly `values`
    Signed,        ///< a sign (' ', '+' or '-') followed by `width - 1` digits
    Text,          ///< `minWidth`..`width` printable ASCII characters other than ';'
};

/// One spec parameter. Only Text may have minWidth < width, and only as the last
/// element of a form, so a form's parameter positions are fixed up to that point.
struct ParamSpec {
    std::string_view id;      ///< spec id ("P1", "menu", ...)
    ParamType type;
    std::uint8_t width;       ///< characters on the wire (maximum for variable-width Text)
    std::uint8_t minWidth;    ///< equals width except for variable-width Text
    std::int32_t min;         ///< Number/PaddedNumber only
    std::int32_t max;         ///< Number/PaddedNumber only
    std::string_view values;  ///< Enum: concatenated values; Const: the constant
};

/**
 * @brief One spec format, covering the parameter section (after the 2-character
 * prefix, before ';').
 *
 * layout is a sequence of elements: a byte below 0x20 refers to parameter
 * params[byte - 1] (written as an octal escape, e.g. "\001"); any other byte is a
 * literal character (a selector digit such as the '0' of "CD0P1;", or the space of
 * "TC P1;"). An empty layout is a bare frame ("FA;").
 */
struct Form {
    FrameKind kind;
    std::string_view layout;
};

/// True when a layout byte refers to a parameter rather than a literal.
constexpr bool isParamRef(const char element) { return static_cast<unsigned char>(element) < 0x20; }

/// Index into CommandSpec::params for a layout byte where isParamRef() holds.
constexpr std::size_t paramIndex(const char element) { return static_cast<unsigned char>(element) - 1U; }

/**
 * @brief One spec command. key is the spec key: the 2-character prefix, plus a
 * selector digit for commands the spec splits by selector (CD0/CD1/CD2, VS0..VS4).
 */
struct CommandSpec {
    std::string_view key;
    std::span<const ParamSpec> params;
    std::span<const Form> forms;
    /// The complete read frame when the read form needs no caller-supplied value
    /// ("FA;", "AG0;", "SQ0;"); empty when the command has no read or needs a selector.
    std::string_view fixedRead;

    constexpr std::string_view prefix() const { return key.substr(0, 2); }
};

} // namespace radio::cat::spec
