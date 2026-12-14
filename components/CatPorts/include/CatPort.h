#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include "RadioCommand.h"

namespace radio {

/**
 * @brief An interface that speaks CAT to ARCI and has its own AI mode and forwarding state.
 *
 * Differs from RadioCommand::isCatClient(), which means USB or TCP only: the display is a
 * CAT port (it sets AI and receives forwarded frames) but not a CAT client.
 */
enum class CatPort : uint8_t { UsbCdc0, UsbCdc1, Tcp0, Tcp1, Display };

inline constexpr std::array<CatPort, 5> ALL_CAT_PORTS{CatPort::UsbCdc0, CatPort::UsbCdc1, CatPort::Tcp0, CatPort::Tcp1,
                                                      CatPort::Display};

constexpr std::size_t catPortIndex(const CatPort port)
{
    return static_cast<std::size_t>(port);
}

/// The CAT port a command came from; nullopt for the radio, the panel and macros.
constexpr std::optional<CatPort> toCatPort(const CommandSource source)
{
    switch (source) {
    case CommandSource::UsbCdc0:
        return CatPort::UsbCdc0;
    case CommandSource::UsbCdc1:
        return CatPort::UsbCdc1;
    case CommandSource::Tcp0:
        return CatPort::Tcp0;
    case CommandSource::Tcp1:
        return CatPort::Tcp1;
    case CommandSource::Display:
        return CatPort::Display;
    case CommandSource::Remote:
    case CommandSource::Panel:
    case CommandSource::Macro:
        return std::nullopt;
    }
    return std::nullopt;
}

constexpr CommandSource toCommandSource(const CatPort port)
{
    switch (port) {
    case CatPort::UsbCdc0:
        return CommandSource::UsbCdc0;
    case CatPort::UsbCdc1:
        return CommandSource::UsbCdc1;
    case CatPort::Tcp0:
        return CommandSource::Tcp0;
    case CatPort::Tcp1:
        return CommandSource::Tcp1;
    case CatPort::Display:
        return CommandSource::Display;
    }
    return CommandSource::UsbCdc0;
}

static_assert(catPortIndex(CatPort::Display) + 1 == ALL_CAT_PORTS.size());

} // namespace radio
