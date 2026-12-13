#include "ReceiverProcessingCommandHandler.h"
#include "CwIfShift.h"
#include "RadioManager.h"
#include "esp_log.h"
#include <string_view>

namespace radio {

ReceiverProcessingCommandHandler::ReceiverProcessingCommandHandler()
    : BaseCommandHandler({
        "PA", "RA", "IS", "FL", "FW", "SH", "SL", "GC", "GT", 
        "NB", "NL", "NR", "RL", "NT", "BP", "BC"
    }, "Receiver Signal Processing Commands") {
}

bool ReceiverProcessingCommandHandler::handleCommand(const RadioCommand& command,
                                                   ISerialChannel& radioSerial,
                                                   ISerialChannel& usbSerial,
                                                   RadioManager& radioManager) {
    ESP_LOGV(TAG, "Handling receiver processing command: %s", command.command.c_str());
    
    // Commands moved from other handlers
    if (command.command == "PA") {
        return handlePA(command, radioSerial, usbSerial, radioManager);
    } else if (command.command == "RA") {
        return handleRA(command, radioSerial, usbSerial, radioManager);
    } else if (command.command == "IS") {
        return handleIS(command, radioSerial, usbSerial, radioManager);
    }
    // New DSP and receiver processing commands
    else if (command.command == "FL") {
        return handleFL(command, radioSerial, usbSerial, radioManager);
    } else if (command.command == "FW") {
        return handleFW(command, radioSerial, usbSerial, radioManager);
    } else if (command.command == "SH") {
        return handleSH(command, radioSerial, usbSerial, radioManager);
    } else if (command.command == "SL") {
        return handleSL(command, radioSerial, usbSerial, radioManager);
    } else if (command.command == "GC") {
        return handleGC(command, radioSerial, usbSerial, radioManager);
    } else if (command.command == "GT") {
        return handleGT(command, radioSerial, usbSerial, radioManager);
    } else if (command.command == "NB") {
        return handleNB(command, radioSerial, usbSerial, radioManager);
    } else if (command.command == "NL") {
        return handleNL(command, radioSerial, usbSerial, radioManager);
    } else if (command.command == "NR") {
        return handleNR(command, radioSerial, usbSerial, radioManager);
    } else if (command.command == "RL") {
        return handleRL(command, radioSerial, usbSerial, radioManager);
    } else if (command.command == "NT") {
        return handleNT(command, radioSerial, usbSerial, radioManager);
    } else if (command.command == "BP") {
        return handleBP(command, radioSerial, usbSerial, radioManager);
    } else if (command.command == "BC") {
        return handleBC(command, radioSerial, usbSerial, radioManager);
    }
    
    return false;
}

// =============================================================================
// Commands moved from AntennaCommandHandler
// =============================================================================

bool ReceiverProcessingCommandHandler::handlePA(const RadioCommand& command,
                                               ISerialChannel& radioSerial,
                                               ISerialChannel& usbSerial,
                                               RadioManager& radioManager) {
    // PA (Preamp) command - simple on/off
    if (isSet(command)) {
        int onOff = parseOnOffValue(command);
        if (onOff < 0 || onOff > 1) {
            ESP_LOGW(TAG, "Invalid PA value: %d", onOff);
            return false;
        }

        // Update local state
        radioManager.getState().preAmplifier = onOff == 1;
        ESP_LOGD(TAG, "Set preamp %s", onOff ? "ON" : "OFF");
        
        // Forward to radio if from local source
        if (shouldSendToRadio(command)) {
            std::string cmdStr = buildCommand("PA", std::to_string(onOff));
            sendToRadio(radioSerial, cmdStr);
            ESP_LOGV(TAG, "Sent to radio: %s", cmdStr.c_str());
        }
        return true;
    }
    
    if (isQuery(command)) {
        // Answer format PAP1P2 (P2 always 0)
        return handleLocalQueryStandard(command, radioSerial, usbSerial, radioManager, "PA", TTL_STATUS,
                                        [](const RadioState& st) {
                                            return buildCommand("PA", st.preAmplifier.load() ? "10" : "00");
                                        });
    }
    
    if (command.type == CommandType::Answer) {
        const int onOff = parseOnOffValue(command);
        if (onOff < 0 || onOff > 1) {
            ESP_LOGW(TAG, "PA answer with invalid value, not forwarding");
            return true;
        }
        radioManager.getState().preAmplifier = onOff == 1;
        radioManager.getState().commandCache.update("PA", esp_timer_get_time());
        routeAnswerResponse(command, buildCommand("PA", onOff == 1 ? "10" : "00"), usbSerial, radioManager);
        return true;
    }
    
    return false;
}

bool ReceiverProcessingCommandHandler::handleRA(const RadioCommand& command,
                                               ISerialChannel& radioSerial,
                                               ISerialChannel& usbSerial,
                                               RadioManager& radioManager) {
    auto& state = radioManager.getState();
    
    if (isSet(command)) {
        int onOff = parseOnOffValue(command);
        if (onOff < 0 || onOff > 1) {
            ESP_LOGW(TAG, "Invalid RA value: %d", onOff);
            return false;
        }
        
        // Update local state
        state.attenuator = onOff == 1;
        ESP_LOGD(TAG, "Set attenuator %s", onOff ? "ON" : "OFF");
        
        // Forward to radio if from local source
        if (shouldSendToRadio(command)) {
            std::string cmdStr = std::string("RA") + (onOff ? "01" : "00") + ";";
            sendToRadio(radioSerial, cmdStr);
            ESP_LOGV(TAG, "Sent to radio: %s", cmdStr.c_str());
        }
        return true;
    }
    
    if (isQuery(command)) {
        // Answer format RAP1P1P2P2 (P2 always 00)
        return handleLocalQueryStandard(command, radioSerial, usbSerial, radioManager, "RA", TTL_STATUS,
                                        [](const RadioState& st) {
                                            return buildCommand("RA", st.attenuator.load() ? "0100" : "0000");
                                        });
    }
    
    if (command.type == CommandType::Answer) {
        const int onOff = parseOnOffValue(command);
        if (onOff < 0 || onOff > 1) {
            ESP_LOGW(TAG, "RA answer with invalid value, not forwarding");
            return true;
        }
        state.attenuator = onOff == 1;
        state.commandCache.update("RA", esp_timer_get_time());
        routeAnswerResponse(command, buildCommand("RA", onOff == 1 ? "0100" : "0000"), usbSerial, radioManager);
        return true;
    }
    
    return false;
}

// =============================================================================
// Commands moved from GainCommandHandler (DSP related)
// =============================================================================

bool ReceiverProcessingCommandHandler::handleIS(const RadioCommand& command,
                                               ISerialChannel& radioSerial,
                                               ISerialChannel& usbSerial,
                                               RadioManager& radioManager) {
    auto& state = radioManager.getState();
    ESP_LOGV(TAG, "IS frame: %s", command.originalMessage.c_str());

    if (isSet(command)) {
        const int shift = parseFrequencyValue(command);

        if (!isValidIFShift(shift)) {
            ESP_LOGW(TAG, "Invalid IF shift value: %d", shift);
            return false;
        }
        // The radio rejects IS outside CW/CW-R. An unknown mode (-1) is left to the radio.
        if (const int mode = state.mode.load(); mode >= 0 && !cat::cw_if_shift::appliesInMode(mode)) {
            ESP_LOGW(TAG, "IF shift rejected: mode %d is not CW/CW-R", mode);
            return false;
        }

        // Store and send the shift the radio applies (300-1000 Hz, 50 Hz steps), so
        // a cached IS; matches the radio rather than the value as typed.
        const int effective = cat::cw_if_shift::effectiveHz(shift);
        state.ifShiftValue.store(effective);
        state.commandCache.update("IS", esp_timer_get_time());
        ESP_LOGD(TAG, "Set IF shift to %d Hz (requested %d)", effective, shift);

        if (shouldSendToRadio(command)) {
            sendToRadio(radioSerial, formatResponse4D("IS ", effective));
        }
        return true;
    }

    if (isQuery(command)) {
        return handleLocalQueryStandard(command, radioSerial, usbSerial, radioManager, "IS", TTL_STATUS,
                                        [](const RadioState& st) {
                                            return formatResponse4D("IS ", st.ifShiftValue.load());
                                        });
    }

    if (command.type == CommandType::Answer) {
        const int shift = parseFrequencyValue(command);
        if (!isValidIFShift(shift)) {
            ESP_LOGW(TAG, "IS answer with invalid shift %d, not forwarding", shift);
            return true;
        }
        state.ifShiftValue.store(shift);
        state.commandCache.update("IS", esp_timer_get_time());
        routeAnswerResponse(command, formatResponse4D("IS ", shift), usbSerial, radioManager);
        return true;
    }
    
    return false;
}

// =============================================================================
// New DSP and Receiver Processing Commands
// =============================================================================

bool ReceiverProcessingCommandHandler::handleFL(const RadioCommand& command,
                                               ISerialChannel& radioSerial,
                                               ISerialChannel& usbSerial,
                                               RadioManager& radioManager) {
    // FL: IF filter select (A/B)
    // Spec: Set = FLP1; where P1 is 1 (A) or 2 (B)
    //       Read = FL;
    //       Answer = FLP1;
    auto& state = radioManager.getState();

    if (isQuery(command)) {
        return handleLocalQueryStandard(command, radioSerial, usbSerial, radioManager, "FL", TTL_STATUS,
                                        [](const RadioState& st) {
                                            return buildCommand("FL", st.ifFilter.load() == 2 ? "2" : "1");
                                        });
    }

    if (isSet(command)) {
        int filter = getIntParam(command, 0, -1);
        if (filter < 1 || filter > 2) {
            ESP_LOGW(TAG, "Invalid FL filter value: %d", filter);
            return false;
        }

        // Update state
        state.ifFilter = filter;

        if (shouldSendToRadio(command)) {
            std::string cmdStr = buildCommand("FL", std::to_string(filter));
            sendToRadio(radioSerial, cmdStr);
        }

        ESP_LOGD(TAG, "Set IF filter to %s", filter == 1 ? "A" : "B");
        return true;
    }

    if (command.type == CommandType::Answer) {
        const int filter = getIntParam(command, 0, -1);
        if (filter < 1 || filter > 2) {
            ESP_LOGW(TAG, "FL answer with invalid filter %d, not forwarding", filter);
            return true;
        }
        state.ifFilter = filter;
        state.commandCache.update("FL", esp_timer_get_time());
        routeAnswerResponse(command, buildCommand("FL", filter == 2 ? "2" : "1"), usbSerial, radioManager);
        return true;
    }

    return false;
}

bool ReceiverProcessingCommandHandler::handleFW(const RadioCommand& command,
                                               ISerialChannel& radioSerial,
                                               ISerialChannel& usbSerial,
                                               RadioManager& radioManager) {
    // FW: DSP filter bandwidth (for CW/FSK)
    if (isQuery(command)) {
        return handleLocalQueryStandard(command, radioSerial, usbSerial, radioManager, "FW", TTL_STATUS,
                                        [](const RadioState& st) {
                                            return formatResponse4D("FW", st.dspFilterBandwidth.load());
                                        });
    }
    
    if (isSet(command)) {
        int bandwidth = parseFrequencyValue(command);
        if (!isValidFilterBandwidth(bandwidth)) {
            ESP_LOGW(TAG, "Invalid FW bandwidth value: %d", bandwidth);
            return false;
        }
        
        // Update local state
        radioManager.getState().dspFilterBandwidth = bandwidth;
        
        if (shouldSendToRadio(command)) {
            sendToRadio(radioSerial, formatResponse4D("FW", bandwidth));
        }

        ESP_LOGD(TAG, "Set DSP filter bandwidth to %d Hz", bandwidth);
        return true;
    }

    if (command.type == CommandType::Answer) {
        const int bandwidth = parseFrequencyValue(command);
        if (!isValidFilterBandwidth(bandwidth)) {
            ESP_LOGW(TAG, "FW answer with invalid bandwidth %d, not forwarding", bandwidth);
            return true;
        }
        radioManager.getState().dspFilterBandwidth = bandwidth;
        radioManager.getState().commandCache.update("FW", esp_timer_get_time());
        routeAnswerResponse(command, formatResponse4D("FW", bandwidth), usbSerial, radioManager);
        return true;
    }
    
    return false;
}

bool ReceiverProcessingCommandHandler::handleSH(const RadioCommand& command,
                                               ISerialChannel& radioSerial,
                                               ISerialChannel& usbSerial,
                                               RadioManager& radioManager) {
    // SH: Receive high-cut / DSP Shift
    if (isQuery(command)) {
        return handleLocalQueryStandard(command, radioSerial, usbSerial, radioManager, "SH", TTL_STATUS,
                                        [](const RadioState& st) {
                                            return formatResponse2D("SH", st.receiveHighCut.load());
                                        });
    }

    if (isSet(command)) {
        int value = getIntParam(command, 0, -1);
        if (value < 0 || value > 99) {
            ESP_LOGW(TAG, "Invalid SH value: %d", value);
            return false;
        }

        // Update local state
        radioManager.getState().receiveHighCut = value;

        if (shouldSendToRadio(command)) {
            sendToRadio(radioSerial, formatResponse2D("SH", value));
        }

        ESP_LOGD(TAG, "Set receive high-cut to %d", value);
        return true;
    }

    if (command.type == CommandType::Answer) {
        int value = getIntParam(command, 0, -1);
        if (value >= 0 && value <= 99) {
            radioManager.getState().receiveHighCut = value;
            ESP_LOGD(TAG, "Updated receive high-cut from radio: %d", value);

            // Update cache timestamp when we receive valid answer from radio
            radioManager.getState().commandCache.update("SH", esp_timer_get_time());

            routeAnswerResponse(command, formatResponse2D("SH", value), usbSerial, radioManager);
        } else {
            ESP_LOGW(TAG, "SH: Invalid value %d from radio, not forwarding", value);
        }
        return true;
    }

    return false;
}

bool ReceiverProcessingCommandHandler::handleSL(const RadioCommand& command,
                                               ISerialChannel& radioSerial,
                                               ISerialChannel& usbSerial,
                                               RadioManager& radioManager) {
    // SL: Receive low-cut / DSP Width
    if (isQuery(command)) {
        // Served from state only once an SL answer has been received; until then the
        // query goes to the radio (RadioManager::setLowCut relies on this to initialise).
        return handleLocalQueryStandard(command, radioSerial, usbSerial, radioManager, "SL", TTL_STATUS,
                                        [](const RadioState& st) {
                                            return formatResponse2D("SL", st.receiveLowCut.load());
                                        });
    }

    if (isSet(command)) {
        int value = getIntParam(command, 0, -1);
        if (value < 0 || value > 99) {
            ESP_LOGW(TAG, "Invalid SL value: %d", value);
            return false;
        }

        // Update local state
        radioManager.getState().receiveLowCut = value;

        if (shouldSendToRadio(command)) {
            sendToRadio(radioSerial, formatResponse2D("SL", value));
        }

        ESP_LOGD(TAG, "Set receive low-cut to %d", value);
        return true;
    }

    if (command.type == CommandType::Answer) {
        int value = getIntParam(command, 0, -1);
        if (value >= 0 && value <= 99) {
            radioManager.getState().receiveLowCut = value;
            ESP_LOGD(TAG, "Updated receive low-cut from radio: %d", value);
            // Update cache timestamp when we receive valid answer from radio
            radioManager.getState().commandCache.update("SL", esp_timer_get_time());
            routeAnswerResponse(command, formatResponse2D("SL", value), usbSerial, radioManager);
        } else {
            ESP_LOGW(TAG, "SL: Invalid value %d from radio, not forwarding", value);
        }
        return true;
    }
    
    return false;
}

bool ReceiverProcessingCommandHandler::handleGC(const RadioCommand& command,
                                               ISerialChannel& radioSerial,
                                               ISerialChannel& usbSerial,
                                               RadioManager& radioManager) {
    // GC: AGC mode (Off, Slow, Fast)
    if (isQuery(command)) {
        return handleLocalQueryStandard(command, radioSerial, usbSerial, radioManager, "GC", TTL_STATUS,
                                        [](const RadioState& st) {
                                            return buildCommand("GC", std::to_string(st.agcMode.load()));
                                        });
    }
    
    if (isSet(command)) {
        int agcMode = parseOnOffValue(command);

        // Validate: 0-3 are valid, ≥4 causes error
        if (agcMode < AGC_OFF || agcMode > AGC_RESTORE) {
            ESP_LOGW(TAG, "Invalid GC AGC mode: %d (valid: 0-3)", agcMode);
            return false;
        }

        // Handle AGC_RESTORE (value 3): restore to previous Slow/Fast state
        if (agcMode == AGC_RESTORE) {
            int currentAgcMode = radioManager.getState().agcMode;

            if (currentAgcMode == AGC_OFF) {
                // AGC is OFF - restore to previous Slow/Fast state
                agcMode = radioManager.getState().previousAgcMode;
                ESP_LOGI(TAG, "GC3: Restoring AGC from OFF to previous mode %d (%s)",
                         agcMode, agcMode == AGC_SLOW ? "Slow" : "Fast");
            } else {
                // AGC already ON - value 3 has no effect
                ESP_LOGD(TAG, "GC3: AGC already ON (%d) - no effect, ignoring", currentAgcMode);
                return true;
            }
        }

        // Save previous state when turning AGC OFF (only if current state is Slow or Fast)
        int currentAgcMode = radioManager.getState().agcMode;
        if (agcMode == AGC_OFF && (currentAgcMode == AGC_SLOW || currentAgcMode == AGC_FAST)) {
            radioManager.getState().previousAgcMode = currentAgcMode;
            ESP_LOGD(TAG, "Saving previous AGC mode %d before turning OFF", currentAgcMode);
        }

        // Update state
        radioManager.getState().agcMode = agcMode;

        if (shouldSendToRadio(command)) {
            std::string cmdStr = buildCommand("GC", std::to_string(agcMode));
            sendToRadio(radioSerial, cmdStr);
        }

        ESP_LOGD(TAG, "Set AGC mode to %d", agcMode);
        return true;
    }
    
    if (command.type == CommandType::Answer) {
        const int agcMode = parseOnOffValue(command);
        if (agcMode < AGC_OFF || agcMode > AGC_FAST) {
            ESP_LOGW(TAG, "GC answer with invalid AGC mode %d, not forwarding", agcMode);
            return true;
        }

        // Track previous state when radio reports AGC turning OFF
        int currentAgcMode = radioManager.getState().agcMode;
        if (agcMode == AGC_OFF && (currentAgcMode == AGC_SLOW || currentAgcMode == AGC_FAST)) {
            radioManager.getState().previousAgcMode = currentAgcMode;
            ESP_LOGD(TAG, "Radio reported AGC OFF - saved previous mode %d", currentAgcMode);
        }

        radioManager.getState().agcMode = agcMode;
        radioManager.getState().commandCache.update("GC", esp_timer_get_time());
        routeAnswerResponse(command, buildCommand("GC", std::to_string(agcMode)), usbSerial, radioManager);
        return true;
    }
    
    return false;
}

bool ReceiverProcessingCommandHandler::handleGT(const RadioCommand& command,
                                               ISerialChannel& radioSerial,
                                               ISerialChannel& usbSerial,
                                               RadioManager& radioManager) {
    // GT: AGC time constant
    // Spec: GTP1P1; P1 01-20 (2 digits)
    if (isQuery(command)) {
        return handleLocalQueryStandard(command, radioSerial, usbSerial, radioManager, "GT", TTL_STATUS,
                                        [](const RadioState& st) {
                                            return formatResponse2D("GT", st.agcTimeConstant.load());
                                        });
    }

    if (isSet(command)) {
        const int val = getIntParam(command, 0, -1);
        if (val < MIN_AGC_TIME_CONSTANT || val > MAX_AGC_TIME_CONSTANT) {
            ESP_LOGW(TAG, "Invalid GT value: %d", val);
            return false;
        }
        radioManager.getState().agcTimeConstant = val;
        if (shouldSendToRadio(command)) {
            sendToRadio(radioSerial, formatResponse2D("GT", val));
        }
        return true;
    }

    if (command.type == CommandType::Answer) {
        const int val = getIntParam(command, 0, -1);
        if (val < MIN_AGC_TIME_CONSTANT || val > MAX_AGC_TIME_CONSTANT) {
            ESP_LOGW(TAG, "GT answer with invalid value %d, not forwarding", val);
            return true;
        }
        radioManager.getState().agcTimeConstant = val;
        radioManager.getState().commandCache.update("GT", esp_timer_get_time());
        routeAnswerResponse(command, formatResponse2D("GT", val), usbSerial, radioManager);
        return true;
    }

    return false;
}

bool ReceiverProcessingCommandHandler::handleNB(const RadioCommand& command,
                                               ISerialChannel& radioSerial,
                                               ISerialChannel& usbSerial,
                                               RadioManager& radioManager) {
    // NB: Noise blanker (type)
    if (isQuery(command)) {
        return handleLocalQueryStandard(command, radioSerial, usbSerial, radioManager, "NB", TTL_STATUS,
                                        [](const RadioState& st) {
                                            return buildCommand("NB", std::to_string(st.noiseBlanker.load()));
                                        });
    }
    
    if (isSet(command)) {
        const int nbType = parseOnOffValue(command);

        if (nbType < NB_OFF || nbType > NB3) {
            ESP_LOGW(TAG, "Invalid NB noise blanker type: %d", nbType);
            return false;
        }
        // Update state
        radioManager.getState().noiseBlanker = nbType;
        if (shouldSendToRadio(command)) {
            const std::string cmdStr = buildCommand("NB", std::to_string(nbType));
            sendToRadio(radioSerial, cmdStr);
        }
        
        ESP_LOGD(TAG, "Set noise blanker to %d", nbType);
        return true;
    }
    
    if (command.type == CommandType::Answer) {
        const int nbType = parseOnOffValue(command);
        if (nbType < NB_OFF || nbType > NB3) {
            ESP_LOGW(TAG, "NB answer with invalid type %d, not forwarding", nbType);
            return true;
        }
        radioManager.getState().noiseBlanker = nbType;
        radioManager.getState().commandCache.update("NB", esp_timer_get_time());
        routeAnswerResponse(command, buildCommand("NB", std::to_string(nbType)), usbSerial, radioManager);
        return true;
    }
    
    return false;
}

bool ReceiverProcessingCommandHandler::handleNL(const RadioCommand& command,
                                               ISerialChannel& radioSerial,
                                               ISerialChannel& usbSerial,
                                               RadioManager& radioManager) {
    // NL: Noise blanker level
    if (isQuery(command)) {
        return handleLocalQueryStandard(command, radioSerial, usbSerial, radioManager, "NL", TTL_STATUS,
                                        [](const RadioState& st) {
                                            return formatResponse3D("NL", st.noiseBlankerLevel.load());
                                        });
    }
    
    if (isSet(command)) {
        int level = parseLevel(command);
        if (level < MIN_LEVEL || level > MAX_LEVEL) {
            ESP_LOGW(TAG, "Invalid NL noise blanker level: %d", level);
            return false;
        }
        // Update state
        radioManager.getState().noiseBlankerLevel = level;
        if (shouldSendToRadio(command)) {
            sendToRadio(radioSerial, formatResponse3D("NL", level));
        }

        ESP_LOGD(TAG, "Set noise blanker level to %d", level);
        return true;
    }

    if (command.type == CommandType::Answer) {
        const int level = parseLevel(command);
        if (level < MIN_LEVEL || level > MAX_LEVEL) {
            ESP_LOGW(TAG, "NL answer with invalid level %d, not forwarding", level);
            return true;
        }
        radioManager.getState().noiseBlankerLevel = level;
        radioManager.getState().commandCache.update("NL", esp_timer_get_time());
        routeAnswerResponse(command, formatResponse3D("NL", level), usbSerial, radioManager);
        return true;
    }
    
    return false;
}

void ReceiverProcessingCommandHandler::setNoiseReductionMode(RadioState& state, const int nrMode) {
    // RL reads the NR1 level or the NR2 speed depending on the mode, and the radio
    // does not broadcast RL when NR changes: a cached RL is stale after a mode change.
    if (state.noiseReductionMode.exchange(nrMode) != nrMode) {
        state.commandCache.invalidate("RL");
    }
}

bool ReceiverProcessingCommandHandler::handleNR(const RadioCommand& command,
                                               ISerialChannel& radioSerial,
                                               ISerialChannel& usbSerial,
                                               RadioManager& radioManager) {
    // NR: Noise Reduction mode (NR1/NR2)
    if (isQuery(command)) {
        return handleLocalQueryStandard(command, radioSerial, usbSerial, radioManager, "NR", TTL_STATUS,
                                        [](const RadioState& st) {
                                            return buildCommand("NR", std::to_string(st.noiseReductionMode.load()));
                                        });
    }
    
    if (isSet(command)) {
        int nrMode = parseOnOffValue(command);
        if (nrMode < NR_OFF || nrMode > NR2) {
            ESP_LOGW(TAG, "Invalid NR noise reduction mode: %d", nrMode);
            return false;
        }
        setNoiseReductionMode(radioManager.getState(), nrMode);
        if (shouldSendToRadio(command)) {
            std::string cmdStr = buildCommand("NR", std::to_string(nrMode));
            sendToRadio(radioSerial, cmdStr);
        }
        
        ESP_LOGD(TAG, "Set noise reduction to %d", nrMode);
        return true;
    }
    
    if (command.type == CommandType::Answer) {
        const int nrMode = parseOnOffValue(command);
        if (nrMode < NR_OFF || nrMode > NR2) {
            ESP_LOGW(TAG, "NR answer with invalid mode %d, not forwarding", nrMode);
            return true;
        }
        setNoiseReductionMode(radioManager.getState(), nrMode);
        radioManager.getState().commandCache.update("NR", esp_timer_get_time());
        routeAnswerResponse(command, buildCommand("NR", std::to_string(nrMode)), usbSerial, radioManager);
        return true;
    }
    
    return false;
}

bool ReceiverProcessingCommandHandler::handleRL(const RadioCommand& command,
                                               ISerialChannel& radioSerial,
                                               ISerialChannel& usbSerial,
                                               RadioManager& radioManager) {
    // RL: Noise Reduction level
    // RL command format: RLP1P1; where P1 is 2 digits (01-10 for NR1, 00-09 for NR2)
    if (isQuery(command)) {
        return handleLocalQueryStandard(command, radioSerial, usbSerial, radioManager, "RL", TTL_STATUS,
                                        [](const RadioState& st) {
                                            const int level = (st.noiseReductionMode.load() == NR2) ? st.nr2Speed.load()
                                                                                                     : st.nr1Level.load();
                                            return formatResponse2D("RL", level);
                                        });
    }

    if (isSet(command)) {
        int level = parseLevel(command);
        if (level < MIN_LEVEL || level > MAX_LEVEL) {
            ESP_LOGW(TAG, "Invalid RL noise reduction level: %d", level);
            return false;
        }

        // Update local state - store in appropriate field based on NR mode
        // NR1 uses levels 1-10, NR2 uses SPAC speed 0-9
        auto& state = radioManager.getState();
        if (state.noiseReductionMode == 2) {
            state.nr2Speed = level;
        } else {
            state.nr1Level = level;
        }

        if (shouldSendToRadio(command)) {
            sendToRadio(radioSerial, formatResponse2D("RL", level));
        }

        ESP_LOGD(TAG, "Set noise reduction level to %d (NR%d)", level, state.noiseReductionMode.load());
        return true;
    }

    if (command.type == CommandType::Answer) {
        const int level = parseLevel(command);
        if (level < 0 || level > 99) {
            ESP_LOGW(TAG, "RL answer with invalid level %d, not forwarding", level);
            return true;
        }
        // Store in appropriate field based on NR mode
        auto& state = radioManager.getState();
        if (state.noiseReductionMode == NR2) {
            state.nr2Speed = level;
        } else {
            state.nr1Level = level;
        }
        state.commandCache.update("RL", esp_timer_get_time());
        routeAnswerResponse(command, formatResponse2D("RL", level), usbSerial, radioManager);
        return true;
    }
    
    return false;
}

bool ReceiverProcessingCommandHandler::handleNT(const RadioCommand& command,
                                               ISerialChannel& radioSerial,
                                               ISerialChannel& usbSerial,
                                               RadioManager& radioManager) {
    // NT: Notch Filter (Auto/Manual)
    // Spec variant in tests: two digits where first = mode (0=off,1=auto,2=manual), second = bandwidth (0=narrow,1=wide)
    if (isQuery(command)) {
        return handleLocalQueryStandard(command, radioSerial, usbSerial, radioManager, "NT", TTL_STATUS,
                                        [](const RadioState& st) {
                                            return formatNotchFrame(st.notchFilterMode.load(),
                                                                    st.notchFilterBandwidth.load());
                                        });
    }
    
    if (isSet(command)) {
        // Per JSON spec: P1 (mode) and P2 (bandwidth) are separate 1-digit params
        const int mode = getIntParam(command, 0, -1);
        const int bw = getIntParam(command, 1, 0);  // Default 0 if not specified

        if (mode < 0 || mode > 2) {
            ESP_LOGW(TAG, "Invalid NT notch mode: %d", mode);
            return false;
        }
        // Update state
        auto& state = radioManager.getState();
        state.notchFilterMode = mode;
        state.notchFilterBandwidth = bw;
        if (shouldSendToRadio(command)) {
            std::string params = std::to_string(mode) + std::to_string(bw);
            std::string cmdStr = buildCommand("NT", params);
            sendToRadio(radioSerial, cmdStr);
        }
        ESP_LOGD(TAG, "NT SET: mode=%d bw=%d", mode, bw);
        return true;
    }
    
    if (command.type == CommandType::Answer) {
        // Spec: NTP1P2; read from the raw frame (P1 mode 0-2, P2 bandwidth 0-1)
        const std::string_view params = cat::ParserUtils::getParameters(command.originalMessage);
        if (params.size() != 2 || params[0] < '0' || params[0] > '2' || params[1] < '0' || params[1] > '1') {
            ESP_LOGW(TAG, "NT answer malformed (%s), not forwarding", command.originalMessage.c_str());
            return true;
        }
        const int mode = params[0] - '0';
        const int bw = params[1] - '0';

        auto& state = radioManager.getState();
        state.notchFilterMode = mode;
        state.notchFilterBandwidth = bw;
        state.commandCache.update("NT", esp_timer_get_time());
        routeAnswerResponse(command, formatNotchFrame(mode, bw), usbSerial, radioManager);
        return true;
    }
    
    return false;
}

bool ReceiverProcessingCommandHandler::handleBP(const RadioCommand& command,
                                               ISerialChannel& radioSerial,
                                               ISerialChannel& usbSerial,
                                               RadioManager& radioManager) {
    // BP: Manual notch frequency
    // According to JSON spec: P1 is 3-digit number, min: 0, max: 127 (not frequency in Hz)
    auto& state = radioManager.getState();
    
    if (isQuery(command)) {
        return handleLocalQueryStandard(command, radioSerial, usbSerial, radioManager, "BP", TTL_STATUS,
                                        [](const RadioState& st) {
                                            return formatResponse3D("BP", st.manualNotchFrequency.load());
                                        });
    }

    if (isSet(command)) {
        int notchValue = parseFrequencyValue(command);  // Using this parser but it's really a setting value 0-127
        if (notchValue < 0 || notchValue > 127) {
            ESP_LOGW(TAG, "Invalid BP notch setting: %d (must be 0-127)", notchValue);
            return false;
        }

        // Update state directly
        auto& state = radioManager.getState();
        state.manualNotchFrequency = notchValue;

        // Forward to radio if from local source
        if (shouldSendToRadio(command)) {
            sendToRadio(radioSerial, formatResponse3D("BP", notchValue));
        }

        ESP_LOGD(TAG, "Set manual notch frequency setting to %d", notchValue);
        return true;
    }

    if (command.type == CommandType::Answer) {
        // Update state from radio response
        int notchValue = parseFrequencyValue(command);
        if (notchValue >= 0 && notchValue <= 127) {
            state.manualNotchFrequency = notchValue;
            state.commandCache.update("BP", esp_timer_get_time());
            ESP_LOGD(TAG, "Updated manual notch from radio: %d", notchValue);
            routeAnswerResponse(command, formatResponse3D("BP", notchValue), usbSerial, radioManager);
        }
        return true;
    }
    
    return false;
}

bool ReceiverProcessingCommandHandler::handleBC(const RadioCommand& command,
                                               ISerialChannel& radioSerial,
                                               ISerialChannel& usbSerial,
                                               RadioManager& radioManager) {
    // BC: Beat Cancel status (NOT the band change command from MiscCommandHandler)
    // According to JSON spec: 0=BC OFF, 1=BC1 ON, 2=BC2 ON
    auto& state = radioManager.getState();
    
    if (isQuery(command)) {
        return handleLocalQueryStandard(command, radioSerial, usbSerial, radioManager, "BC", TTL_STATUS,
                                        [](const RadioState& st) {
                                            return buildCommand("BC", std::to_string(st.beatCancelMode.load()));
                                        });
    }
    
    if (isSet(command)) {
        int beatCancel = parseOnOffValue(command);
        if (beatCancel < 0 || beatCancel > 2) { // 0=OFF, 1=BC1, 2=BC2
            ESP_LOGW(TAG, "Invalid BC beat cancel value: %d", beatCancel);
            return false;
        }
        
        // Update state directly
        state.beatCancelMode = static_cast<int8_t>(beatCancel);
        
        // Forward to radio if from local source
        if (shouldSendToRadio(command)) {
            std::string cmdStr = buildCommand("BC", std::to_string(beatCancel));
            sendToRadio(radioSerial, cmdStr);
        }
        
        ESP_LOGD(TAG, "Set beat cancel to %d (%s)", beatCancel, 
                 beatCancel == 0 ? "OFF" : (beatCancel == 1 ? "BC1" : "BC2"));
        return true;
    }
    
    if (command.type == CommandType::Answer) {
        // Update state from radio response
        int beatCancel = parseOnOffValue(command);
        if (beatCancel >= 0 && beatCancel <= 2) {
            state.beatCancelMode = static_cast<int8_t>(beatCancel);
            state.commandCache.update("BC", esp_timer_get_time());
            ESP_LOGD(TAG, "Updated beat cancel from radio: %d", beatCancel);
            const std::string response = buildCommand("BC", std::to_string(beatCancel));
            routeAnswerResponse(command, response, usbSerial, radioManager);
        }
        return true;
    }
    
    return false;
}

// =============================================================================
// Helper Functions
// =============================================================================


int ReceiverProcessingCommandHandler::parseFrequencyValue(const RadioCommand& command) const {
    return getIntParam(command, 0, -1);
}

int ReceiverProcessingCommandHandler::parseLevel(const RadioCommand& command) const {
    return getIntParam(command, 0, -1);
}

bool ReceiverProcessingCommandHandler::isValidIFShift(int shift) const {
    return shift >= MIN_IF_SHIFT && shift <= MAX_IF_SHIFT;
}

bool ReceiverProcessingCommandHandler::isValidFilterBandwidth(int bandwidth) const {
    // FM reports 0000 (normal) / 0001 (narrow); CW/FSK report a bandwidth in Hz
    return bandwidth == FW_FM_NORMAL || bandwidth == FW_FM_NARROW ||
           (bandwidth >= MIN_FILTER_BANDWIDTH && bandwidth <= MAX_FILTER_BANDWIDTH);
}

std::string ReceiverProcessingCommandHandler::formatNotchFrame(const int mode, const int bandwidth) {
    std::string frame = "NT";
    appendClampedDigits(frame, mode, 1);
    appendClampedDigits(frame, bandwidth, 1);
    frame.push_back(';');
    return frame;
}

bool ReceiverProcessingCommandHandler::isValidNotchFrequency(int frequency) const {
    return frequency >= MIN_NOTCH_FREQ && frequency <= MAX_NOTCH_FREQ;
}

} // namespace radio
