#include "ScanCommandHandler.h"
#include "RadioManager.h"
#include "esp_log.h"

namespace radio {

ScanCommandHandler::ScanCommandHandler()
    : BaseCommandHandler({
        "SC", "SS", "SU"
    }, "Scan & Sweep Commands") {
}

bool ScanCommandHandler::handleCommand(const RadioCommand& command,
                                     ISerialChannel& radioSerial,
                                     ISerialChannel& usbSerial,
                                     RadioManager& radioManager) {
    ESP_LOGV(TAG, "Handling scan command: %s", command.describe().c_str());
    
    if (command.command == "SC") {
        return handleSC(command, radioSerial, usbSerial, radioManager);
    } else if (command.command == "SS") {
        return handleSS(command, radioSerial, usbSerial, radioManager);
    } else if (command.command == "SU") {
        return handleSU(command, radioSerial, usbSerial, radioManager);
    }
    
    return false;
}

bool ScanCommandHandler::handleSC(const RadioCommand& command,
                                 ISerialChannel& radioSerial,
                                 ISerialChannel& usbSerial,
                                 RadioManager& radioManager) {
    // SC - Scan start/stop
    if (isQuery(command)) {
        if (shouldSendToRadio(command)) {
            if (command.isCatClient()) {
                radioManager.getState().queryTracker.recordQuery("SC", esp_timer_get_time());
            }
            sendToRadio(radioSerial, buildCommand("SC"));
        } else {
            // Return current scan state (0 = off, 1 = on)
            std::string response = "SC0;"; // Default to off
            respondToSource(command, response, usbSerial, radioManager);
        }
        return true;
    }

    if (isSet(command)) {
        int scanState = parseOnOffValue(command);
        if (scanState < 0) {
            ESP_LOGW(TAG, "Invalid scan state in SC command");
            return false;
        }

        if (shouldSendToRadio(command)) {
            std::string cmdStr = buildCommand("SC", std::to_string(scanState));
            sendToRadio(radioSerial, cmdStr);
        }

        ESP_LOGD(TAG, "Scan %s", scanState ? "started" : "stopped");
        return true;
    }

    if (command.type == CommandType::Answer) {
        // Answer is SCP2P3; (two digits); forward the frame so both keep their width.
        routeAnswerResponse(command, command.originalMessage, usbSerial, radioManager);
        return true;
    }

    return false;
}

bool ScanCommandHandler::handleSU(const RadioCommand& command,
                                 ISerialChannel& radioSerial,
                                 ISerialChannel& usbSerial,
                                 RadioManager& radioManager) {
    // SU - Program scan section / memory scan group.
    // Read SUP1; set/answer SUP1..P13; (13 one-digit flags, each 0 or 1).
    return handleForwardedEntry(command, radioSerial, usbSerial, radioManager, isValidScanGroupSet);
}

bool ScanCommandHandler::handleSS(const RadioCommand& command,
                                 ISerialChannel& radioSerial,
                                 ISerialChannel& usbSerial,
                                 RadioManager& radioManager) {
    // SS - Program slow scan frequency.
    // Read SSP1P2; set/answer SSP1P2 + 11-digit frequency (P1 0-9, P2 0-4).
    return handleForwardedEntry(command, radioSerial, usbSerial, radioManager, isValidSlowScanSet);
}

bool ScanCommandHandler::handleForwardedEntry(const RadioCommand& command,
                                              ISerialChannel& radioSerial,
                                              ISerialChannel& usbSerial,
                                              RadioManager& radioManager,
                                              bool (*isValidSet)(std::string_view)) {
    // ARCI keeps no copy of these tables: reads go to the radio with the query
    // origin recorded, sets are validated and forwarded verbatim, answers routed.
    if (isQuery(command)) {
        if (shouldSendToRadio(command)) {
            const uint64_t nowUs = esp_timer_get_time();
            if (command.source != CommandSource::Macro) {
                radioManager.getState().queryTracker.recordQuery(command.command, nowUs);
                radioManager.noteQueryOrigin(command.command, command.source, nowUs);
            }
            sendToRadio(radioSerial, command.originalMessage);
        }
        return true;
    }

    if (isSet(command)) {
        if (!isValidSet(cat::ParserUtils::getParameters(command.originalMessage))) {
            ESP_LOGW(TAG, "Invalid %s set: %s", command.command.c_str(), command.originalMessage.c_str());
            return false;
        }
        if (shouldSendToRadio(command)) {
            sendToRadio(radioSerial, command.originalMessage);
        }
        return true;
    }

    if (command.type == CommandType::Answer) {
        routeAnswerResponse(command, command.originalMessage, usbSerial, radioManager);
        return true;
    }

    return false;
}

bool ScanCommandHandler::isValidScanGroupSet(const std::string_view params) {
    return params.size() == 13 && params.find_first_not_of("01") == std::string_view::npos;
}

bool ScanCommandHandler::isValidSlowScanSet(const std::string_view params) {
    return params.size() == 13 &&
           params.find_first_not_of("0123456789") == std::string_view::npos &&
           params[1] <= '4';
}

} // namespace radio
