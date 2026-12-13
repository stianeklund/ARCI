#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

#include "CatSpecTable.h"

/**
 * @file CatSpec.h
 * @brief Allocation-free lookups and checks over the generated CAT spec table.
 *
 * CatSpecTable.h is generated from spec/ts590sg_cat_commands_v3.json by
 * tools/gen_cat_spec.py; this header only reads it.
 */
namespace radio::cat::spec {

namespace detail {

constexpr bool isDigit(const char c)
{
    return c >= '0' && c <= '9';
}

constexpr bool allDigits(const std::string_view text)
{
    return !text.empty() && std::ranges::all_of(text, isDigit);
}

/// Value of a digit string. Ranged fields are at most 9 digits wide (the generator
/// enforces it), so this cannot overflow for them.
constexpr std::int64_t toNumber(const std::string_view digits)
{
    std::int64_t value = 0;
    for (const char c : digits) {
        value = value * 10 + (c - '0');
    }
    return value;
}

constexpr bool inRange(const ParamSpec &param, const std::string_view digits)
{
    if (!allDigits(digits)) {
        return false;
    }
    const std::int64_t value = toNumber(digits);
    return value >= param.min && value <= param.max;
}

constexpr bool isEnumValue(const ParamSpec &param, const std::string_view field)
{
    for (std::size_t at = 0; at + param.width <= param.values.size(); at += param.width) {
        if (param.values.substr(at, param.width) == field) {
            return true;
        }
    }
    return false;
}

constexpr bool isTextChar(const char c)
{
    return c >= ' ' && c <= '~' && c != ';';
}

constexpr bool sameKey(const CommandSpec &a, const CommandSpec &b)
{
    return a.key == b.key;
}

} // namespace detail

/// True when `field` (already cut to this parameter's position) is a valid value.
constexpr bool matchesParam(const ParamSpec &param, const std::string_view field)
{
    if (field.size() < param.minWidth || field.size() > param.width) {
        return false;
    }
    switch (param.type) {
    case ParamType::Number:
        return detail::inRange(param, field);
    case ParamType::PaddedNumber: {
        const std::size_t firstDigit = field.find_first_not_of(' ');
        return firstDigit != std::string_view::npos && detail::inRange(param, field.substr(firstDigit));
    }
    case ParamType::Digits:
        return detail::allDigits(field);
    case ParamType::Enum:
        return detail::isEnumValue(param, field);
    case ParamType::Const:
        return field == param.values;
    case ParamType::Signed:
        // The spec writes a positive offset with a space; '+' is accepted too because
        // ARCI and common CAT software emit it (FrequencyVfoCommandHandler RO answers).
        return (field.front() == ' ' || field.front() == '+' || field.front() == '-') &&
               detail::allDigits(field.substr(1));
    case ParamType::Text:
        return std::ranges::all_of(field, detail::isTextChar);
    }
    return false;
}

/**
 * @brief Cuts a parameter section (between prefix and ';') at the positions of
 * `layout` and checks every field with matchesParam().
 *
 * onField(param, field) is called for each valid field in layout order; returning
 * false from it stops the walk. True when the literals match, every field is valid
 * and nothing is left over.
 */
template <typename OnField>
constexpr bool cutLayout(const CommandSpec &command, const std::string_view layout, const std::string_view params,
                         OnField &&onField)
{
    std::size_t pos = 0;
    for (const char element : layout) {
        if (!isParamRef(element)) {
            if (pos >= params.size() || params[pos] != element) {
                return false;
            }
            ++pos;
            continue;
        }
        const ParamSpec &param = command.params[paramIndex(element)];
        // Variable-width Text is always the last element: it takes what is left.
        const std::size_t width = std::min<std::size_t>(param.width, params.size() - pos);
        const std::string_view field = params.substr(pos, width);
        if (!matchesParam(param, field) || !onField(param, field)) {
            return false;
        }
        pos += width;
    }
    return pos == params.size();
}

/// True when a parameter section (between prefix and ';') follows `layout` of `command`.
constexpr bool matchesLayout(const CommandSpec &command, const std::string_view layout, const std::string_view params)
{
    return cutLayout(command, layout, params, [](const ParamSpec &, std::string_view) { return true; });
}

/// True when the command has at least one form of `kind`.
constexpr bool supports(const CommandSpec &command, const FrameKind kind)
{
    return std::ranges::any_of(command.forms, [kind](const Form &form) { return form.kind == kind; });
}

/// All spec commands for a 2-character prefix (several for CD and VS, none if unknown).
constexpr std::span<const CommandSpec> commandsWithPrefix(const std::string_view prefix)
{
    const auto [first, last] = std::ranges::equal_range(COMMANDS, prefix, std::ranges::less{},
                                                        [](const CommandSpec &c) { return c.prefix(); });
    return {first, last};
}

/// The command with exactly this spec key ("FA", "CD0"), or nullptr.
constexpr const CommandSpec *findCommand(const std::string_view key)
{
    const auto it = std::ranges::lower_bound(COMMANDS, key, std::ranges::less{}, &CommandSpec::key);
    return (it != COMMANDS.end() && it->key == key) ? &*it : nullptr;
}

/// True when prefix + params follows any spec form of `kind`.
constexpr bool matchesKind(const std::string_view prefix, const std::string_view params, const FrameKind kind)
{
    for (const CommandSpec &command : commandsWithPrefix(prefix)) {
        for (const Form &form : command.forms) {
            if (form.kind == kind && matchesLayout(command, form.layout, params)) {
                return true;
            }
        }
    }
    return false;
}

/// True when prefix + params is a spec read form (e.g. "SQ" + "0", "MR" + "0 05", "FA" + "").
constexpr bool isReadForm(const std::string_view prefix, const std::string_view params)
{
    return matchesKind(prefix, params, FrameKind::Read);
}

/**
 * @brief Checks a whole frame ("AG0128;") against the spec forms of `kind`: prefix,
 * widths, types, ranges, enum values, constants and literals.
 */
constexpr bool validate(const std::string_view frame, const FrameKind kind)
{
    if (frame.size() < 3 || frame.back() != ';') {
        return false;
    }
    return matchesKind(frame.substr(0, 2), frame.substr(2, frame.size() - 3), kind);
}

/// The fixed read frame for a spec key ("AG" -> "AG0;"), empty when there is none.
constexpr std::string_view fixedReadFrame(const std::string_view key)
{
    const CommandSpec *command = findCommand(key);
    return command != nullptr ? command->fixedRead : std::string_view{};
}

/// True when every spec command with this prefix has forms and they are all Set forms
/// (BD, EM, QD, ...). VS is not: VS1/VS2 are set-only but VS0 is readable.
constexpr bool isSetOnly(const std::string_view prefix)
{
    const auto commands = commandsWithPrefix(prefix);
    return !commands.empty() && std::ranges::all_of(commands, [](const CommandSpec &c) {
        return !c.forms.empty() && !supports(c, FrameKind::Read) && !supports(c, FrameKind::Answer);
    });
}

// Lookups rely on COMMANDS being sorted by key with no duplicates.
static_assert(std::ranges::is_sorted(COMMANDS, std::ranges::less{}, &CommandSpec::key));
static_assert(std::ranges::adjacent_find(COMMANDS, detail::sameKey) == COMMANDS.end());

static_assert(validate("AG0128;", FrameKind::Set));
static_assert(!validate("AG0256;", FrameKind::Set));
static_assert(!validate("AG;", FrameKind::Read) && validate("AG0;", FrameKind::Read));
static_assert(!validate("GT3;", FrameKind::Set) && validate("GT03;", FrameKind::Set) &&
              !validate("GT21;", FrameKind::Set));
static_assert(!validate("RU0010;", FrameKind::Set) && validate("RU00010;", FrameKind::Set));
static_assert(!validate("LK1;", FrameKind::Set) && validate("LK10;", FrameKind::Set));
static_assert(validate("SM00030;", FrameKind::Answer) && !validate("SM00031;", FrameKind::Answer) &&
              !validate("SM0015;", FrameKind::Answer));
static_assert(validate("UP;", FrameKind::Set) && validate("UP05;", FrameKind::Set));
static_assert(validate("XI000101320002000;", FrameKind::Answer) && !validate("XI0001013200020;", FrameKind::Answer) &&
              !validate("XI0001013200020000;", FrameKind::Answer));
static_assert(validate("SQ0;", FrameKind::Read));
static_assert(validate("MR0 05;", FrameKind::Read));
static_assert(validate("CD1;", FrameKind::Read));
static_assert(!validate("CD2;", FrameKind::Read));
static_assert(fixedReadFrame("AG") == "AG0;");
static_assert(fixedReadFrame("EX").empty());
static_assert(isSetOnly("QD") && !isSetOnly("VS") && !isSetOnly("FA"));

} // namespace radio::cat::spec
