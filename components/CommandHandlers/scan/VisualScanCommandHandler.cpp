#include "VisualScanCommandHandler.h"
#include "CatSetFrame.h"
#include "RadioManager.h"
#include "esp_log.h"

namespace radio {

VisualScanCommandHandler::VisualScanCommandHandler()
    : BaseCommandHandler({
        "VS"
    }, "Visual Scan Commands") {
}

bool VisualScanCommandHandler::handleCommand(const RadioCommand& command,
                                           ISerialChannel& radioSerial,
                                           ISerialChannel& usbSerial,
                                           RadioManager& radioManager) {
    ESP_LOGV(TAG, "Handling visual scan command: %s", command.describe().c_str());
    
    if (command.command == "VS") {
        return handleVS(command, radioSerial, usbSerial, radioManager);
    }
    
    return false;
}

bool VisualScanCommandHandler::handleVS(const RadioCommand& command,
                                        ISerialChannel& radioSerial,
                                        ISerialChannel& usbSerial,
                                        RadioManager& radioManager) {
    // The spec splits VS into VS0..VS4 by the selector digit after the prefix.
    const std::string_view frame = command.originalMessage;
    const char selector = frame.size() > 3 ? frame[2] : ';';
    switch (selector) {
        case '0': return handleVS0(command, radioSerial, usbSerial, radioManager);
        case '1': return handleVS1(command, radioSerial, usbSerial, radioManager);
        case '2': return handleVS2(command, radioSerial, usbSerial, radioManager);
        case '3': return handleVS3(command, radioSerial, usbSerial, radioManager);
        case '4': return handleVS4(command, radioSerial, usbSerial, radioManager);
        default: break;
    }
    if (command.type == CommandType::Answer) {
        routeAnswerResponse(command, command.originalMessage, usbSerial, radioManager);
        return true;
    }
    ESP_LOGW(TAG, "Not a spec VS frame: %s", command.originalMessage.c_str());
    return false;
}

bool VisualScanCommandHandler::handleVS0(const RadioCommand& command,
                                        ISerialChannel& radioSerial,
                                        ISerialChannel& usbSerial,
                                        RadioManager& radioManager) {
    // VS0 - Visual Scan start/stop/pause status
    if (isQuery(command)) {
        if (shouldSendToRadio(command)) {
            if (command.isCatClient()) {
                radioManager.getState().queryTracker.recordQuery("VS0", esp_timer_get_time());
            }
            sendToRadio(radioSerial, buildCommand("VS0"));
        } else {
            std::string response = "VS00;"; // Default to OFF
            respondToSource(command, response, usbSerial, radioManager);
        }
        return true;
    }

    if (isSet(command)) {
        const auto fields = cat::spec::parseSet(command.originalMessage);
        const auto frame = fields ? cat::spec::formatSet(*fields) : std::nullopt;
        if (!frame) {
            ESP_LOGW(TAG, "VS0 set rejected by spec: %s", command.originalMessage.c_str());
            return false;
        }
        const int status = static_cast<int>(fields->number(0));  // 0-3 per spec
        radioManager.getState().visualScanStatus = status;

        if (shouldSendToRadio(command)) {
            sendToRadio(radioSerial, frame->view());
        }

        const char* statusStr[] = {"OFF", "ON", "Pause", "Restart"};
        ESP_LOGD(TAG, "Visual scan status set to %s (%d)", statusStr[status], status);
        return true;
    }

    if (command.type == CommandType::Answer) {
        int status = parseVS0Status(command);
        if (status >= VS0_OFF && status <= VS0_RESTART) {
            // Update local state from radio response
            radioManager.getState().visualScanStatus = status;
            ESP_LOGD(TAG, "Updated visual scan status from radio: %d", status);
            
            // Route answer response
            std::string response = buildCommand("VS0", std::to_string(status));
            routeAnswerResponse(command, response, usbSerial, radioManager);
        }
        return true;
    }

    return false;
}

bool VisualScanCommandHandler::handleVS1(const RadioCommand& command,
                                        ISerialChannel& radioSerial,
                                        ISerialChannel& usbSerial,
                                        RadioManager& radioManager) {
    // VS1 - Set Visual Scan center frequency (set only): VS1 + 11-digit frequency in Hz
    if (isSet(command)) {
        const auto fields = cat::spec::parseSet(command.originalMessage);
        const auto frame = fields ? cat::spec::formatSet(*fields) : std::nullopt;
        // A zero centre frequency is outside every band; the radio would answer ?;.
        if (!frame || fields->number(0) == 0) {
            ESP_LOGW(TAG, "VS1 set rejected: %s", command.originalMessage.c_str());
            return false;
        }

        if (shouldSendToRadio(command)) {
            sendToRadio(radioSerial, frame->view());
        }

        ESP_LOGD(TAG, "Visual scan center frequency set to %llu Hz",
                 static_cast<unsigned long long>(fields->number(0)));
        return true;
    }

    return false;
}

bool VisualScanCommandHandler::handleVS2(const RadioCommand& command,
                                        ISerialChannel& radioSerial,
                                        ISerialChannel& usbSerial,
                                        RadioManager& radioManager) {
    // VS2 - Set Visual Scan span (set only): VS2P1; with P1 0-6
    if (isSet(command)) {
        const auto fields = cat::spec::parseSet(command.originalMessage);
        const auto frame = fields ? cat::spec::formatSet(*fields) : std::nullopt;
        if (!frame) {
            ESP_LOGW(TAG, "VS2 set rejected by spec: %s", command.originalMessage.c_str());
            return false;
        }

        if (shouldSendToRadio(command)) {
            sendToRadio(radioSerial, frame->view());
        }

        const int span = static_cast<int>(fields->number(0));
        const char* spanStr[] = {"20kHz", "50kHz", "100kHz", "200kHz", "500kHz", "1MHz", "2MHz"};
        ESP_LOGD(TAG, "Visual scan span set to %s (%d)", spanStr[span], span);
        return true;
    }

    return false;
}

bool VisualScanCommandHandler::handleVS3(const RadioCommand& command,
                                        ISerialChannel& radioSerial,
                                        ISerialChannel& usbSerial,
                                        RadioManager& radioManager) {
    // VS3 - Read Visual Scan frequencies and span (read only)
    if (isQuery(command)) {
        if (shouldSendToRadio(command)) {
            if (command.isCatClient()) {
                radioManager.getState().queryTracker.recordQuery("VS3", esp_timer_get_time());
            }
            sendToRadio(radioSerial, buildCommand("VS3"));
        } else {
            // Default response: lower freq (11 digits) + center freq (11 digits) + upper freq (11 digits) + span (1 digit)
            std::string response = "VS3000000000000000000000000000000000000;"; // All zeros as default
            respondToSource(command, response, usbSerial, radioManager);
        }
        return true;
    }

    if (command.type == CommandType::Answer) {
        // The 34-digit answer is routed from originalMessage: the selector is already
        // part of it, and a ParamValue would truncate it to 15 characters.
        routeAnswerResponse(command, command.originalMessage, usbSerial, radioManager);
        return true;
    }

    return false;
}

bool VisualScanCommandHandler::handleVS4(const RadioCommand& command,
                                        ISerialChannel& radioSerial,
                                        ISerialChannel& usbSerial,
                                        RadioManager& radioManager) {
    // VS4 - Read Visual Scan sweep frequency and signal level (read only)
    if (isQuery(command)) {
        if (shouldSendToRadio(command)) {
            if (command.isCatClient()) {
                radioManager.getState().queryTracker.recordQuery("VS4", esp_timer_get_time());
            }
            sendToRadio(radioSerial, buildCommand("VS4"));
        } else {
            // Default response: sweep frequency (11 digits) + signal level (4 digits)
            std::string response = "VS4000000000000000;"; // All zeros as default
            respondToSource(command, response, usbSerial, radioManager);
        }
        return true;
    }

    if (command.type == CommandType::Answer) {
        // Routed from originalMessage, which already carries the selector (see VS3).
        routeAnswerResponse(command, command.originalMessage, usbSerial, radioManager);
        return true;
    }

    return false;
}

int VisualScanCommandHandler::parseVS0Status(const RadioCommand& command) const {
    // For VS0X commands, we need to extract X from the parameter
    // Handles both "01" format and "1" format (when parser converts to int)
    const std::string paramStr = getStringParam(command, 0, "");
    
    if (paramStr.empty()) {
        return -1;
    }
    
    // Case 1: VS0X format like "01" -> extract the second character
    if (paramStr.length() >= 2 && paramStr[0] == '0') {
        const char statusChar = paramStr[1];
        if (statusChar >= '0' && statusChar <= '3') {
            return statusChar - '0';
        }
    }
    
    // Case 2: Single digit format like "1" (parser converted "01" to int 1, then back to string "1")
    if (paramStr.length() == 1 && paramStr[0] >= '0' && paramStr[0] <= '3') {
        return paramStr[0] - '0';
    }
    
    // Fallback to regular int parsing
    return getIntParam(command, 0, -1);
}

} // namespace radio
