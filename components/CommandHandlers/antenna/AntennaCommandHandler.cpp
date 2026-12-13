#include "AntennaCommandHandler.h"
#include "RadioManager.h"
#include "RadioState.h"
#include "esp_log.h"
#include "esp_timer.h"

namespace radio {

bool AntennaCommandHandler::handleCommand(const RadioCommand& command,
                                          ISerialChannel& radioSerial,
                                          ISerialChannel& usbSerial,
                                          RadioManager& radioManager) {
    ESP_LOGV(TAG, "Handling antenna command: %s", command.describe().c_str());
    
    if (command.command == "AC") {
        return handleAC(command, radioSerial, usbSerial, radioManager);
    }
    if (command.command == "AN") {
        return handleAN(command, radioSerial, usbSerial, radioManager);
    }

    return false;
}

bool AntennaCommandHandler::handleAC(const RadioCommand& command,
                                     ISerialChannel& radioSerial,
                                     ISerialChannel& usbSerial,
                                     RadioManager& radioManager) {
    auto &state = radioManager.getState();

    // Handle query (AC;) - use base class standardized handling
    if (isQuery(command)) {
        return handleLocalQueryStandard(command, radioSerial, usbSerial, radioManager,
                                        "AC", TTL_STATUS,
                                        [this](const RadioState &s) { return formatACResponse(s); });
    }

    switch (command.type) {
        case CommandType::Set: {
            const auto [rxAt, txAt, tuning, valid] = parseACParams(command);
            if (!valid) {
                ESP_LOGW(TAG, "Invalid AC parameters");
                return false;
            }

            // P1 (RX-AT) is read-only on the TS-590SG. Keep its last reported
            // value; only P2 and P3 are applied by an AC Set command.
            state.txAtIn = txAt == 1;
            state.atTuning = tuning == 1;
            state.commandCache.update("AC", esp_timer_get_time());

            // Starting a tune with TX-AT IN (AC111) also enables the tuner for this
            // band. Do not treat AC001 as a request to save THRU: its zero TX-AT bit
            // merely starts a tune cycle, rather than changing the user's preference.
            if (tuning == 0 || txAt == 1)
            {
                radioManager.setCurrentBandTunerEnabled(txAt == 1);
            }

            ESP_LOGD(TAG, "Set AC: RX-AT request=%s (read-only), TX-AT=%s, Tuning=%s",
                     rxAt ? "IN" : "THRU",
                     txAt ? "IN" : "THRU",
                     tuning ? "START" : "STOP");

            // Forward to radio if from local source
            if (command.shouldSendToRadio()) {
                const std::string cmdStr = "AC" + std::to_string(rxAt) +
                                           std::to_string(txAt) +
                                           std::to_string(tuning) + ";";
                radioSerial.sendMessage(cmdStr);
                ESP_LOGV(TAG, "Sent to radio: %s", cmdStr.c_str());
            }
            return true;
        }

        case CommandType::Read:
            // This case should not be reached with the new query pattern
            ESP_LOGW(TAG, "Unexpected CommandType::Read for AC");
            return false;

        case CommandType::Answer: {
            auto params = parseACParams(command);
            if (params.valid) {
                state.rxAtIn = params.rxAt == 1;
                state.txAtIn = params.txAt == 1;
                state.atTuning = params.tuning == 1;
                state.commandCache.update("AC", esp_timer_get_time());
                if (params.tuning == 0 || params.txAt == 1)
                {
                    radioManager.setCurrentBandTunerEnabled(params.txAt == 1);
                }
                ESP_LOGD(TAG, "Updated AC from radio");
            }

            // Route via unified policy
            {
                const std::string response = formatACResponse(state);
                routeAnswerResponse(command, response, usbSerial, radioManager);
            }
            return true;
        }
        default: return false;
    }
}

bool AntennaCommandHandler::handleAN(const RadioCommand& command,
                                     ISerialChannel& radioSerial,
                                     ISerialChannel& usbSerial,
                                     RadioManager& radioManager) {
    auto& state = radioManager.getState();
    
    // Handle query (AN;) - use base class standardized handling
    if (isQuery(command)) {
        return handleLocalQueryStandard(command, radioSerial, usbSerial, radioManager,
                                        "AN", TTL_STATUS, 
                                        [this](const RadioState& s) { return formatANResponse(s); });
    }
    
    switch (command.type) {
        case CommandType::Set: {

            auto [mainAnt, rxAnt, drvOut, valid] = parseANParams(command);

            if (!valid) {
                ESP_LOGW(TAG, "Invalid AN parameters");
                return false;
            }
            
            // Update local state (9 means no change)
            if (mainAnt != 9) {
                state.mainAntenna = mainAnt; // Store antenna number directly
            }
            if (rxAnt != 9) {
                state.rxAnt.store(rxAnt == 1, std::memory_order_relaxed);
            }
            if (drvOut != 9) {
                state.drvOut.store(drvOut == 1, std::memory_order_relaxed);
            }
            state.commandCache.update("AN", esp_timer_get_time());
            
            ESP_LOGD(TAG, "Set AN: MainAnt=%d, RxAnt=%d, DrvOut=%d", mainAnt, rxAnt, drvOut);
            
            // Forward to radio if from local source
            if (command.shouldSendToRadio()) {
                const std::string cmdStr = "AN" + std::to_string(mainAnt) +
                                   std::to_string(rxAnt) +
                                   std::to_string(drvOut) + ";";

                radioSerial.sendMessage(cmdStr);
                ESP_LOGV(TAG, "Sent to radio: %s", cmdStr.c_str());
            }
            return true;
        }
        
        case CommandType::Read:
            // This case should not be reached with the new query pattern
            ESP_LOGW(TAG, "Unexpected CommandType::Read for AN");
            return false;
        
        case CommandType::Answer: {
            if (auto [mainAnt, rxAnt, drvOut, valid] = parseANParams(command); valid) {
                if (mainAnt != 9) {
                    state.mainAntenna = mainAnt; // Store antenna number directly
                }
                if (rxAnt != 9) {
                    state.rxAnt.store(rxAnt == 1, std::memory_order_relaxed);
                }
                if (drvOut != 9) {
                    state.drvOut.store(drvOut == 1, std::memory_order_relaxed);
                }
                state.commandCache.update("AN", esp_timer_get_time());
                ESP_LOGD(TAG, "Updated AN from radio");
            }
            
            // Route via unified policy
            {
                const std::string response = formatANResponse(state);
                routeAnswerResponse(command, response, usbSerial, radioManager);
            }
            return true;
        }
        default: return false;
    }
}


AntennaCommandHandler::ACParams AntennaCommandHandler::parseACParams(const RadioCommand& command) const {
    // ACP1P2P3: three 1-digit flags. Read from originalMessage so "010" keeps all
    // three positions.
    ACParams result = {0, 0, 0, false};
    const std::string_view params = cat::ParserUtils::getParameters(command.originalMessage);
    if (params.size() != 3) {
        return result;
    }

    result.rxAt = params[0] - '0';
    result.txAt = params[1] - '0';
    result.tuning = params[2] - '0';

    if (result.rxAt >= 0 && result.rxAt <= 1 &&
        result.txAt >= 0 && result.txAt <= 1 &&
        result.tuning >= 0 && result.tuning <= 1) {
        result.valid = true;
    }

    return result;
}

AntennaCommandHandler::ANParams AntennaCommandHandler::parseANParams(const RadioCommand& command) const {
    ANParams result = {1, 0, 0, false};

    // Expect 3-digit format: P1P2P3
    const std::string_view paramStr = cat::ParserUtils::getParameters(command.originalMessage);
    if (paramStr.length() != 3) {
        return result;
    }
    
    // Parse each digit
    result.mainAnt = paramStr[0] - '0';
    result.rxAnt = paramStr[1] - '0';
    result.drvOut = paramStr[2] - '0';
    
    // Validate ranges (0-1 for main antenna per JSON spec, 0-1 or 9 for others)
    if (((result.mainAnt >= 0 && result.mainAnt <= 1) || result.mainAnt == 9) &&
        ((result.rxAnt >= 0 && result.rxAnt <= 1) || result.rxAnt == 9) &&
        ((result.drvOut >= 0 && result.drvOut <= 1) || result.drvOut == 9)) {
        result.valid = true;
    }
    
    return result;
}


std::string AntennaCommandHandler::formatACResponse(const RadioState& state) const {
    std::string result;
    result.reserve(6); // "AC" + 3 digits + ";"
    result.append("AC");
    result.push_back(state.rxAtIn ? '1' : '0');
    result.push_back(state.txAtIn ? '1' : '0');
    result.push_back(state.atTuning ? '1' : '0');
    result.push_back(';');
    return result;
}

std::string AntennaCommandHandler::formatANResponse(const RadioState& state) const {
    std::string result;
    result.reserve(6); // "AN" + 3 digits + ";"
    result.append("AN");
    result.push_back('0' + state.mainAntenna); // Direct antenna number (1 or 2)
    result.push_back(state.rxAnt ? '1' : '0');
    result.push_back(state.drvOut ? '1' : '0');
    result.push_back(';');
    return result;
}

} // namespace radio
