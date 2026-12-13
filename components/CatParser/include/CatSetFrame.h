#pragma once

#include <algorithm>
#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <optional>
#include <span>
#include <string_view>

#include "CatSpec.h"

/**
 * @file CatSetFrame.h
 * @brief Spec-checked parsing and building of CAT Set frames, without allocation.
 *
 * Handlers do not forward a client's Set frame as typed. They parse it with
 * parseSet() (which applies every spec check), act on the fields, and send the
 * frame that formatSet() rebuilds from them. For a valid frame the rebuilt bytes
 * equal the input; a frame the spec rejects never reaches the radio.
 */
namespace radio::cat::spec {

namespace detail {

constexpr std::size_t setFieldCount(const Form& form) {
    return static_cast<std::size_t>(std::ranges::count_if(form.layout, isParamRef));
}

/// Characters of a full frame for `form`: prefix, parameter section and ';'.
constexpr std::size_t frameLength(const CommandSpec& command, const Form& form) {
    std::size_t length = command.prefix().size() + 1U;
    for (const char element : form.layout) {
        length += isParamRef(element) ? command.params[paramIndex(element)].width : 1U;
    }
    return length;
}

template <typename Measure>
constexpr std::size_t maxOverSetForms(Measure measure) {
    std::size_t most = 0;
    for (const CommandSpec& command : COMMANDS) {
        for (const Form& form : command.forms) {
            if (form.kind == FrameKind::Set) {
                most = std::max(most, measure(command, form));
            }
        }
    }
    return most;
}

} // namespace detail

/// Longest Set frame in the spec (MW), including prefix and ';'.
inline constexpr std::size_t MAX_SET_FRAME_LENGTH = detail::maxOverSetForms(detail::frameLength);

/// Most parameters in one Set form (UR/UT: 18 bands).
inline constexpr std::size_t MAX_SET_FIELDS =
    detail::maxOverSetForms([](const CommandSpec&, const Form& form) { return detail::setFieldCount(form); });

// Both live on handler stacks; keep them small.
static_assert(MAX_SET_FRAME_LENGTH <= 64);
static_assert(MAX_SET_FIELDS <= 24);

/// A Set frame in a fixed buffer. Appends that would overflow fail and change nothing.
class SetFrame {
public:
    constexpr std::string_view view() const { return {chars_.data(), size_}; }
    constexpr std::size_t size() const { return size_; }

    constexpr bool append(const std::string_view text) {
        if (text.size() > chars_.size() - size_) {
            return false;
        }
        for (const char c : text) {
            chars_[size_++] = c;
        }
        return true;
    }

    /// Appends `value` as exactly `width` digits, zero-padded on the left.
    constexpr bool appendDigits(std::uint64_t value, const std::size_t width) {
        if (width > chars_.size() - size_) {
            return false;
        }
        for (std::size_t at = width; at > 0; --at) {
            chars_[size_ + at - 1U] = static_cast<char>('0' + value % 10U);
            value /= 10U;
        }
        if (value != 0U) {
            return false;  // did not fit in `width` digits; size_ is unchanged
        }
        size_ += width;
        return true;
    }

private:
    std::array<char, MAX_SET_FRAME_LENGTH> chars_{};
    std::size_t size_ = 0;
};

/// One value for formatSet(): a number (zero-padded to the parameter's width) or text
/// (written as given, e.g. an EX value "5" or "05", or a constant such as "0000").
class Field {
public:
    constexpr Field() = default;
    template <std::integral T>
        requires(!std::same_as<T, bool> && !std::same_as<T, char>)
    constexpr Field(const T number) : number_(static_cast<std::int64_t>(number)), isNumber_(true) {}
    constexpr Field(const std::string_view text) : text_(text) {}
    constexpr Field(const char* text) : text_(text) {}

    /// Appends this value for `param`; false when it cannot be written at its width.
    constexpr bool appendTo(SetFrame& frame, const ParamSpec& param) const {
        if (!isNumber_) {
            return text_.size() <= param.width && frame.append(text_);
        }
        // A sign is never guessed: Signed parameters take text.
        return number_ >= 0 && param.type != ParamType::Signed && param.type != ParamType::Text &&
               frame.appendDigits(static_cast<std::uint64_t>(number_), param.width);
    }

private:
    std::string_view text_{};
    std::int64_t number_ = 0;
    bool isNumber_ = false;
};

/// The fields of a frame that follows a spec Set form, in form order (constants included).
struct SetFields {
    const CommandSpec* command = nullptr;
    std::array<std::string_view, MAX_SET_FIELDS> values{};
    std::size_t count = 0;

    constexpr std::string_view operator[](const std::size_t index) const { return values[index]; }

    /// Value of a digit field (leading spaces skipped). Only meaningful for numeric fields,
    /// which parseSet() has already checked.
    constexpr std::int64_t number(const std::size_t index) const {
        std::int64_t value = 0;
        for (const char c : values[index]) {
            if (detail::isDigit(c)) {
                value = value * 10 + (c - '0');
            }
        }
        return value;
    }
};

/**
 * @brief Cuts a whole frame ("EQ013;") into the fields of the first spec Set form it
 * follows. nullopt when no Set form matches (wrong count, width, type or range).
 */
constexpr std::optional<SetFields> parseSet(const std::string_view frame) {
    if (frame.size() < 3 || frame.back() != ';') {
        return std::nullopt;
    }
    const std::string_view params = frame.substr(2, frame.size() - 3);
    for (const CommandSpec& command : commandsWithPrefix(frame.substr(0, 2))) {
        for (const Form& form : command.forms) {
            if (form.kind != FrameKind::Set) {
                continue;
            }
            SetFields fields{&command};
            const bool matched = cutLayout(command, form.layout, params,
                                           [&fields](const ParamSpec&, const std::string_view field) {
                                               fields.values[fields.count++] = field;
                                               return true;
                                           });
            if (matched) {
                return fields;
            }
        }
    }
    return std::nullopt;
}

/// True when the frame follows a spec Set form.
constexpr bool validateSet(const std::string_view frame) { return parseSet(frame).has_value(); }

/**
 * @brief Builds the Set frame of spec command `key` ("EQ", "VS2", ...) from one value per
 * parameter, in form order. The result is checked like parseSet() checks a frame;
 * nullopt when no Set form of `key` takes these values.
 */
constexpr std::optional<SetFrame> formatSet(const std::string_view key, const std::span<const Field> fields) {
    const CommandSpec* command = findCommand(key);
    if (command == nullptr) {
        return std::nullopt;
    }
    for (const Form& form : command->forms) {
        if (form.kind != FrameKind::Set || detail::setFieldCount(form) != fields.size()) {
            continue;
        }
        SetFrame frame;
        bool built = frame.append(command->prefix());
        std::size_t next = 0;
        for (const char element : form.layout) {
            if (!built) {
                break;
            }
            if (!isParamRef(element)) {
                built = frame.append(std::string_view(&element, 1));
                continue;
            }
            const ParamSpec& param = command->params[paramIndex(element)];
            const std::size_t start = frame.size();
            built = fields[next++].appendTo(frame, param) && matchesParam(param, frame.view().substr(start));
        }
        if (built && frame.append(";")) {
            return frame;
        }
    }
    return std::nullopt;
}

constexpr std::optional<SetFrame> formatSet(const std::string_view key, const std::initializer_list<Field> fields) {
    return formatSet(key, std::span<const Field>(fields.begin(), fields.size()));
}

/// Rebuilds a parsed Set frame from its fields.
constexpr std::optional<SetFrame> formatSet(const SetFields& parsed) {
    if (parsed.command == nullptr) {
        return std::nullopt;
    }
    std::array<Field, MAX_SET_FIELDS> fields{};
    for (std::size_t i = 0; i < parsed.count; ++i) {
        fields[i] = Field(parsed.values[i]);
    }
    return formatSet(parsed.command->key, std::span<const Field>(fields.data(), parsed.count));
}

static_assert(formatSet("AG", {"0", 128})->view() == "AG0128;");
static_assert(!formatSet("AG", {"0", 256}).has_value());
static_assert(formatSet("VS2", {3})->view() == "VS23;");
static_assert(formatSet("EX", {"006", "0000", "5"})->view() == "EX00600005;");
static_assert(formatSet(*parseSet("SU0101010101011;"))->view() == "SU0101010101011;");
static_assert(parseSet("SS12" "00014074000;")->number(2) == 14'074'000);
static_assert(!validateSet("VS2;") && !validateSet("EQ018;") && validateSet("EQ013;"));

} // namespace radio::cat::spec
