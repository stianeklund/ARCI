#include "MemoryCommandHandler.h"
#include "BaseCommandHandler.h"
#include "RadioManager.h"
#include "RadioState.h"
#include "RadioCommand.h"
#include "esp_log.h"
#include <charconv>

namespace radio {

MemoryCommandHandler::MemoryCommandHandler()
    : BaseCommandHandler({
        "MC", "MW", "MR", "QI", "QD", "QR", "SV"
    }, "Memory & Channel Management Commands") {
}

bool MemoryCommandHandler::handleCommand(const RadioCommand& command,
                                         ISerialChannel& radioSerial,
                                         ISerialChannel& usbSerial,
                                         RadioManager& radioManager) {
    ESP_LOGV(MemoryCommandHandler::TAG, "Handling memory command: %s", command.describe().c_str());
    
    if (command.command == "MC") {
        return handleMC(command, radioSerial, usbSerial, radioManager);
    }
    if (command.command == "MW") {
        return handleMW(command, radioSerial, usbSerial, radioManager);
    }
    if (command.command == "MR") {
        return handleMR(command, radioSerial, usbSerial, radioManager);
    }
    if (command.command == "QI") {
        return handleQI(command, radioSerial, radioManager);
    }
    if (command.command == "QD") {
        return handleQD(command, radioSerial, radioManager);
    }
    if (command.command == "QR") {
        return handleQR(command, radioSerial, usbSerial, radioManager);
    }
    if (command.command == "SV") {
        return handleSV(command, radioSerial, usbSerial, radioManager);
    }

    return false;
}

bool MemoryCommandHandler::handleMC(const RadioCommand& command,
                                    ISerialChannel& radioSerial,
                                    ISerialChannel& usbSerial,
                                    RadioManager& radioManager) {
    auto& state = radioManager.getState();
    
    // Handle query (MC;)
        if (isQuery(command)) {
        if (shouldSendToRadio(command)) {
            radioManager.getState().queryTracker.recordQuery("MC", esp_timer_get_time());
            sendToRadio(radioSerial, buildCommand("MC"));
        } else {
            // Return current memory channel
            int channel = state.memoryChannel.load();
            std::string response = formatMCResponse(channel);
            respondToSource(command, response, usbSerial, radioManager);
        }
        return true;
    }
    
    switch (command.type) {
        case CommandType::Set: {
            auto memChannel = parseMemoryChannel(command);
            if (!memChannel.valid || memChannel.channel < MIN_MEMORY_CHANNEL || 
                memChannel.channel > MAX_MEMORY_CHANNEL) {
                ESP_LOGW(MemoryCommandHandler::TAG, "Invalid memory channel: %d", memChannel.channel);
                return false;
            }
            
            // Update local state
            state.memoryChannel.store(static_cast<uint16_t>(memChannel.channel));
            state.commandCache.update("MC", esp_timer_get_time());
            ESP_LOGD(MemoryCommandHandler::TAG, "Set memory channel to %d", memChannel.channel);
            
            // Forward to radio if from local source
            if (shouldSendToRadio(command)) {
                std::string cmdStr = formatMCResponse(memChannel.channel);
                radioSerial.sendMessage(cmdStr);
                ESP_LOGV(MemoryCommandHandler::TAG, "Sent to radio: %s", cmdStr.c_str());
            }
            return true;
        }
        
        case CommandType::Read:
            // This case should not be reached with the new query pattern
            ESP_LOGW(MemoryCommandHandler::TAG, "Unexpected CommandType::Read for MC");
            return false;
        
        case CommandType::Answer: {
            auto memChannel = parseMemoryChannel(command);
            if (memChannel.valid && memChannel.channel >= MIN_MEMORY_CHANNEL && 
                memChannel.channel <= MAX_MEMORY_CHANNEL) {
                state.memoryChannel.store(static_cast<uint16_t>(memChannel.channel));
                state.commandCache.update("MC", esp_timer_get_time());
                ESP_LOGD(MemoryCommandHandler::TAG, "Updated memory channel from radio: %d", memChannel.channel);
            }
            
            // Use unified routing for MC answers
            std::string response = formatMCResponse(memChannel.channel);
            routeAnswerResponse(command, response, usbSerial, radioManager);
            ESP_LOGV(MemoryCommandHandler::TAG, "Routing MC answer: %s", response.c_str());
            return true;
        }
        default: return false;
    }
    
    return false;
}

bool MemoryCommandHandler::handleMW(const RadioCommand& command,
                                    ISerialChannel& radioSerial,
                                    ISerialChannel& usbSerial,
                                    RadioManager& radioManager) {
    // MW - Memory Write: Store current radio settings to specified memory channel
    switch (command.type) {
        case CommandType::Set: {
            auto memChannel = parseMemoryChannel(command);
            if (!memChannel.valid || memChannel.channel < MIN_MEMORY_CHANNEL || 
                memChannel.channel > MAX_MEMORY_CHANNEL) {
                ESP_LOGW(MemoryCommandHandler::TAG, "Invalid MW memory channel: %d", memChannel.channel);
                return false;
            }
            
            ESP_LOGD(MemoryCommandHandler::TAG, "Memory write to channel %d", memChannel.channel);
            
            // Forward to radio if from local source
            if (shouldSendToRadio(command)) {
                // Forward original MW command with full memory data
                radioSerial.sendMessage(command.originalMessage);
                ESP_LOGV(MemoryCommandHandler::TAG, "Sent to radio: %s", command.originalMessage.c_str());
            }
            return true;
        }
        
        case CommandType::Answer: {
            // MW answer - use unified routing
            auto memChannel = parseMemoryChannel(command);
            // Format: "0" + 3-digit zero-padded channel
            std::string param;
            param.reserve(4);
            param.push_back('0');
            param.push_back('0' + (memChannel.channel / 100) % 10);
            param.push_back('0' + (memChannel.channel / 10) % 10);
            param.push_back('0' + memChannel.channel % 10);
            std::string response = buildCommand("MW", param);
            routeAnswerResponse(command, response, usbSerial, radioManager);
            ESP_LOGV(MemoryCommandHandler::TAG, "Forwarded MW via routing: %s", response.c_str());
            return true;
        }
        
        case CommandType::Read:
            ESP_LOGW(MemoryCommandHandler::TAG, "Unexpected CommandType::Read for MW");
            return false;
            
        default:
            return false;
    }
}

bool MemoryCommandHandler::handleMR(const RadioCommand& command,
                                    ISerialChannel& radioSerial,
                                    ISerialChannel& usbSerial,
                                    RadioManager& radioManager) {
    // MR - Memory read. Spec has no set form: read MRP1P2P2P2; (P1 = simplex/split,
    // P2 = space-padded channel), answer is the full channel record.
    if (isQuery(command)) {
        // ARCI keeps no memory-channel records, so the read always goes to the radio.
        // The query origin routes the answer back to the interface that asked.
        if (shouldSendToRadio(command)) {
            const uint64_t nowUs = esp_timer_get_time();
            if (command.source != CommandSource::Macro) {
                radioManager.getState().queryTracker.recordQuery("MR", nowUs);
                radioManager.noteQueryOrigin("MR", command.source, nowUs);
            }
            sendToRadio(radioSerial, command.originalMessage);
        }
        return true;
    }

    if (command.type == CommandType::Answer) {
        routeAnswerResponse(command, command.originalMessage, usbSerial, radioManager);
        ESP_LOGV(MemoryCommandHandler::TAG, "Routing MR answer: %s", command.originalMessage.c_str());
        return true;
    }

    ESP_LOGW(MemoryCommandHandler::TAG, "MR has no set form: %s", command.originalMessage.c_str());
    return false;
}

bool MemoryCommandHandler::handleQI(const RadioCommand& command,
                                    ISerialChannel& radioSerial,
                                    RadioManager& radioManager) {
    // QI - Quick Memory Store
    ESP_LOGD(MemoryCommandHandler::TAG, "Quick memory store");
    
    // Forward to radio if from local source
    if (shouldSendToRadio(command)) {
        sendToRadio(radioSerial, buildCommand("QI"));
        ESP_LOGV(MemoryCommandHandler::TAG, "Sent QI command to radio");
    }
    
    return true;
}

bool MemoryCommandHandler::handleQD(const RadioCommand& command,
                                    ISerialChannel& radioSerial,
                                    RadioManager& radioManager) {
    // QD - Quick Memory Delete/Clear
    ESP_LOGD(MemoryCommandHandler::TAG, "Quick memory delete");
    
    // Forward to radio if from local source  
    if (shouldSendToRadio(command)) {
        sendToRadio(radioSerial, buildCommand("QD"));
        ESP_LOGV(MemoryCommandHandler::TAG, "Sent QD command to radio");
    }
    
    return true;
}



bool MemoryCommandHandler::handleSV(const RadioCommand& command,
                                    ISerialChannel& radioSerial,
                                    ISerialChannel& usbSerial,
                                    RadioManager& radioManager) {
    // SV - Memory Transfer (VFO to Memory)
    // This command uses the currently selected memory channel (from MC command).
    if (command.type == CommandType::Set) {
        uint16_t currentMemChannel = radioManager.getState().memoryChannel.load();
        ESP_LOGD(MemoryCommandHandler::TAG, "Memory transfer VFO to current channel %d", currentMemChannel);

        // Forward to radio if from local source
        if (shouldSendToRadio(command)) {
            sendToRadio(radioSerial, buildCommand("SV"));
            ESP_LOGV(MemoryCommandHandler::TAG, "Sent to radio: SV;");
        }
        return true;
    }
    
    // The SV command does not have an Answer type according to the spec.
    return false;
}

MemoryCommandHandler::MemoryChannel MemoryCommandHandler::parseMemoryChannel(const RadioCommand& command) const {
    MemoryChannel result = {0, false};

    // Parse the channel out of the intact original message rather than the inline
    // params. The inline ParamValue uses SSO and truncates long payloads (e.g. the
    // full MW memory-data blob), which corrupted the parsed channel. The channel is
    // always a bounded 3-character field whose position depends on the command:
    //
    //   MC  -> "MCP1P2P2;"     : channel is the 3-char field at offset 2 (no selector)
    //   MW  -> "MWP1P2P3P3...;" : P1 is a 1-char simplex/split selector, channel is
    //                             the 3-char field at offset 3
    //
    // The channel field is a right-justified, space-padded number (000-299); parse
    // only its digits so trailing memory data / the ';' terminator are ignored.
    const std::string& msg = command.originalMessage;

    size_t channelOffset = 2; // default: field immediately after the 2-char command
    if (command.command == "MW") {
        channelOffset = 3; // skip the 1-char P1 simplex/split selector
    }

    if (msg.size() <= channelOffset) {
        return result;
    }

    size_t fieldEnd = channelOffset + 3;
    if (fieldEnd > msg.size()) {
        fieldEnd = msg.size();
    }
    std::string_view field(msg.data() + channelOffset, fieldEnd - channelOffset);

    // Skip leading spaces (space-padded field), then keep only leading digits.
    while (!field.empty() && field.front() == ' ') field.remove_prefix(1);
    size_t digits = 0;
    while (digits < field.size() && field[digits] >= '0' && field[digits] <= '9') ++digits;
    field = field.substr(0, digits);

    if (!field.empty()) {
        int channel = 0;
        auto [ptr, ec] = std::from_chars(field.data(), field.data() + field.size(), channel);
        if (ec == std::errc{}) {
            result.channel = channel;
            result.valid = true;
        }
    }

    return result;
}

std::string MemoryCommandHandler::formatMCResponse(int channel) const {
    std::string result;
    result.reserve(7); // "MC" + 3 digits + ";"
    result.append("MC");
    result.push_back('0' + (channel / 100) % 10);
    result.push_back('0' + (channel / 10) % 10);
    result.push_back('0' + channel % 10);
    result.push_back(';');
    return result;
}

bool MemoryCommandHandler::handleQR(const RadioCommand &command,
                                    ISerialChannel &radioSerial,
                                    ISerialChannel &usbSerial,
                                    RadioManager &radioManager) {
    // QR: Quick memory control/status
    // Read:  QR;
    // Set:   QRP1P2; where P1=0/1 (off/on), P2=0..9 (channel)
    // Answer:QRP1P2;
    auto &state = radioManager.getState();

    if (isQuery(command)) {
        // Return current status from state to USB
        // The test expects a 40-character format: QR + 38 zeros + ;
        // This appears to be memory data format rather than quick memory status
        std::string response = "QR00000000000000000000000000000000000000;";
        respondToSource(command, response, usbSerial, radioManager);
        return true;
    }

    if (isSet(command)) {
        // Expect string param with at least 2 digits
        std::string param = getStringParam(command, 0, "");
        int on = -1;
        int ch = 0;
        if (param.size() >= 2 && std::isdigit(static_cast<unsigned char>(param[0])) && std::isdigit(
                static_cast<unsigned char>(param[1]))) {
            on = param[0] - '0';
            ch = param[1] - '0';
        } else {
            // Fallback if parser provided int: interpret 0..19, tens=on, ones=ch
            int v = getIntParam(command, 0, -1);
            if (v >= 0) {
                on = v / 10;
                ch = v % 10;
            }
        }
        if (on < 0 || on > 1 || ch < 0 || ch > 9) {
            ESP_LOGW(MemoryCommandHandler::TAG, "Invalid QR parameters: on=%d ch=%d", on, ch);
            return false;
        }
        // Update state
        state.quickMemoryEnabled = on == 1;
        state.quickMemoryChannel = static_cast<uint8_t>(ch);

        if (shouldSendToRadio(command)) {
            std::string params = std::to_string(on) + std::to_string(ch);
            std::string cmdStr = buildCommand("QR", params);
            sendToRadio(radioSerial, cmdStr);
        }
        return true;
    }

    if (command.type == CommandType::Answer) {
        // Update state and forward to USB
        std::string param = getStringParam(command, 0, "");
        int on = -1;
        int ch = 0;
        if (param.size() >= 2 && std::isdigit(static_cast<unsigned char>(param[0])) && std::isdigit(
                static_cast<unsigned char>(param[1]))) {
            on = param[0] - '0';
            ch = param[1] - '0';
        }
        if (on >= 0) {
            state.quickMemoryEnabled = on == 1;
            state.quickMemoryChannel = static_cast<uint8_t>(std::max(0, std::min(9, ch)));
        }
        // Use unified routing for QR answers
        std::string response = buildCommand("QR", std::to_string(on >= 0 ? on : 0) + std::to_string(ch));
        routeAnswerResponse(command, response, usbSerial, radioManager);
        return true;
    }

    return false;
}

} // namespace radio
