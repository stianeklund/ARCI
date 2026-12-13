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
        return forwardSpecSet(command, radioSerial);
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
    return handleForwardedEntry(command, radioSerial, usbSerial, radioManager);
}

bool ScanCommandHandler::handleSS(const RadioCommand& command,
                                 ISerialChannel& radioSerial,
                                 ISerialChannel& usbSerial,
                                 RadioManager& radioManager) {
    // SS - Program slow scan frequency.
    // Read SSP1P2; set/answer SSP1P2 + 11-digit frequency (P1 0-9, P2 0-4).
    return handleForwardedEntry(command, radioSerial, usbSerial, radioManager);
}

bool ScanCommandHandler::handleForwardedEntry(const RadioCommand& command,
                                              ISerialChannel& radioSerial,
                                              ISerialChannel& usbSerial,
                                              RadioManager& radioManager) {
    // ARCI keeps no copy of these tables: reads go to the radio with the query
    // origin recorded, sets are checked against the spec and rebuilt, answers routed.
    if (isQuery(command)) {
        if (!isSpecRead(command)) {
            return false;
        }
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
        return forwardSpecSet(command, radioSerial);
    }

    if (command.type == CommandType::Answer) {
        routeAnswerResponse(command, command.originalMessage, usbSerial, radioManager);
        return true;
    }

    return false;
}

} // namespace radio
