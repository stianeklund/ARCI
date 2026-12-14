#include "RadioState.h"
#include "RadioCommand.h" // For CommandSource enum

namespace radio {

RadioState::InterfaceForwardState &RadioState::accessForwardState(const CommandSource sink) const
{
    // Members are declared mutable, so direct access from const method is valid
    switch (sink) {
    case CommandSource::UsbCdc0:
        return usb0ForwardState;
    case CommandSource::UsbCdc1:
        return usb1ForwardState;
    case CommandSource::Tcp0:
        return tcp0ForwardState;
    case CommandSource::Tcp1:
        return tcp1ForwardState;
    case CommandSource::Display:
        return displayForwardState;
    default:
        // Panel/Remote reuse USB0 state to avoid null references; they do not rely on AI dedup
        return usb0ForwardState;
    }
}

} // namespace radio
