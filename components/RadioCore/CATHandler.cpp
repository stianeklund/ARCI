#include "CATHandler.h"
#include "CatParser.h"
#include "CommandDispatcher.h"
#include "RadioManager.h"
#include "ISerialChannel.h"
#include "OpenRrc.h"
#include "esp_log.h"

namespace radio {

CATHandler::CATHandler(CommandDispatcher &dispatcher, RadioManager &manager, ISerialChannel &radioSerial,
                       ISerialChannel &usbSerial, const CommandSource source)
    : dispatcher_(dispatcher), manager_(manager), radioSerial_(radioSerial), usbSerial_(usbSerial), source_(source)
{
    [[maybe_unused]] const std::string_view name = RadioCommand::sourceName(source);
    ESP_LOGD(CATHandler::TAG, "CATHandler initialized in %.*s mode", static_cast<int>(name.size()), name.data());

    // Set error callback (string_view to avoid copies)
    unifiedParser_.setErrorCallback([this](const std::string_view error) { this->reportError(error); });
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
        // OpenRRC extensions (RRM) are not Kenwood commands. It is consumed
        // here, malformed frames included, and never reaches the dispatcher, a
        // CAT client or the radio. Only the radio's solicited reply has an effect.
        // Intercepted before the dispatcher: its pre-handler bookkeeping would
        // record a local RRM as a pending radio request.
        if (OpenRrc::isOpenRrcFrame(command.originalMessage)) {
            if (source_ == CommandSource::Remote) {
                manager_.handleOpenRrcFrame(command.originalMessage);
            } else {
                manager_.sendToSource(source_, "?;");
            }
            anyCommandHandled = true;
            return;
        }
        if (dispatcher_.dispatchCommand(command, radioSerial_, usbSerial_, manager_)) {
            anyCommandHandled = true;
        } else {
            ESP_LOGW(CATHandler::TAG, "Command not handled by dispatcher: %s", command.describe().c_str());
        }
    });

    return anyCommandHandled;
}

void CATHandler::reportError(const std::string_view error) const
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
    [[maybe_unused]] const std::string_view name = RadioCommand::sourceName(source_);
    ESP_LOGV(CATHandler::TAG, "%.*s message: '%.*s'", static_cast<int>(name.size()), name.data(),
             static_cast<int>(message.length()), message.data());
}

} // namespace radio
