#include "CATHandler.h"
#include "CatParser.h"
#include "CommandDispatcher.h"
#include "RadioManager.h"
#include "ISerialChannel.h"
#include "esp_log.h"

namespace radio {

CATHandler::CATHandler(CommandDispatcher &dispatcher, RadioManager &manager, ISerialChannel &radioSerial,
                       ISerialChannel &usbSerial, const CommandSource source)
    : dispatcher_(dispatcher), manager_(manager), radioSerial_(radioSerial), usbSerial_(usbSerial), source_(source)
{
    const char *sourceStr = source == CommandSource::UsbCdc0   ? "Usb0"
                            : source == CommandSource::UsbCdc1 ? "Usb1"
                            : source == CommandSource::Display ? "Display"
                            : source == CommandSource::Panel   ? "Panel"
                                                               : "Remote";
    ESP_LOGD(CATHandler::TAG, "CATHandler initialized in %s mode", sourceStr);

    // Set error callback (string_view to avoid copies)
    unifiedParser_.setErrorCallback([this](std::string_view error) { this->reportError(error); });
}

CATHandler::~CATHandler() = default;

bool CATHandler::parseMessage(const std::string_view message)
{
    if (message.empty()) {
        return false;
    }

    logMessage(message);

    bool anyCommandHandled = false;
    unifiedParser_.parseMessage(message, source_, [this, &anyCommandHandled](const RadioCommand &command) {
        if (dispatcher_.dispatchCommand(command, radioSerial_, usbSerial_, manager_)) {
            anyCommandHandled = true;
        } else {
            ESP_LOGW(CATHandler::TAG, "Command not handled by dispatcher: %s", command.describe().c_str());
        }
    });

    return anyCommandHandled;
}

void CATHandler::reportError(std::string_view error) const
{
    const char *sourceStr = source_ == CommandSource::UsbCdc0   ? "Usb0"
                            : source_ == CommandSource::UsbCdc1 ? "Usb1"
                            : source_ == CommandSource::Display ? "Display"
                            : source_ == CommandSource::Panel   ? "Panel"
                                                                : "Remote";
    ESP_LOGW(CATHandler::TAG, "%s mode error: %.*s", sourceStr, static_cast<int>(error.size()), error.data());
}

void CATHandler::logMessage(std::string_view message) const
{
    const char *sourceStr = source_ == CommandSource::UsbCdc0   ? "Usb0"
                            : source_ == CommandSource::UsbCdc1 ? "Usb1"
                            : source_ == CommandSource::Display ? "Display"
                            : source_ == CommandSource::Panel   ? "Panel"
                                                                : "Remote";
    ESP_LOGV(CATHandler::TAG, "%s message: '%.*s'", sourceStr, static_cast<int>(message.length()), message.data());
}

} // namespace radio
