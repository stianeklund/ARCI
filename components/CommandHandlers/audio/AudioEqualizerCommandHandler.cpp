#include "AudioEqualizerCommandHandler.h"
#include "RadioManager.h"
#include "esp_log.h"

namespace radio {
    AudioEqualizerCommandHandler::AudioEqualizerCommandHandler()
        : BaseCommandHandler({
                                 "EQ", "UR", "UT"
                             }, "Audio Processing & Equalizer Commands") {
    }

    bool AudioEqualizerCommandHandler::handleCommand(const RadioCommand &command,
                                                     ISerialChannel &radioSerial,
                                                     ISerialChannel &usbSerial,
                                                     RadioManager &radioManager) {
        ESP_LOGV(TAG, "Handling audio/equalizer command: %s", command.describe().c_str());

        if (command.command == "EQ") {
            return handleEQ(command, radioSerial, usbSerial, radioManager);
        }
        if (command.command == "UR" || command.command == "UT") {
            return handleUserEqualizer(command, radioSerial, usbSerial, radioManager);
        }

        return false;
    }

    bool AudioEqualizerCommandHandler::handleEQ(const RadioCommand &command,
                                                ISerialChannel &radioSerial,
                                                ISerialChannel &usbSerial,
                                                RadioManager &radioManager) {
        // EQ - Equalizer curve per target and mode.
        // Read EQP1P2; set/answer EQP1P2P3; (P1 = TX/RX, P2 = mode, P3 = curve).
        // The curve is per mode and ARCI does not cache it, so reads go to the radio.
        if (isQuery(command)) {
            if (shouldSendToRadio(command)) {
                const uint64_t nowUs = esp_timer_get_time();
                if (command.source != CommandSource::Macro) {
                    radioManager.getState().queryTracker.recordQuery("EQ", nowUs);
                    radioManager.noteQueryOrigin("EQ", command.source, nowUs);
                }
                sendToRadio(radioSerial, command.originalMessage);
            }
            return true;
        }

        if (isSet(command)) {
            if (!isValidEqSetting(cat::ParserUtils::getParameters(command.originalMessage))) {
                ESP_LOGW(TAG, "Invalid EQ set: %s", command.originalMessage.c_str());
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

    bool AudioEqualizerCommandHandler::handleUserEqualizer(const RadioCommand &command,
                                                           ISerialChannel &radioSerial,
                                                           ISerialChannel &usbSerial,
                                                           RadioManager &radioManager) {
        // UR (RX) / UT (TX) - 18-band user equalizer, 2 digits per band (00-30).
        // The 36-digit band block is read from originalMessage: a ParamValue only
        // holds 15 characters.
        if (isQuery(command)) {
            if (shouldSendToRadio(command)) {
                radioManager.getState().queryTracker.recordQuery(command.command, esp_timer_get_time());
                sendToRadio(radioSerial, buildCommand(command.command));
            } else {
                // Flat curve: every band at 06 (0 dB).
                std::string response = command.command;
                for (int band = 0; band < EQ_BAND_COUNT; ++band) {
                    response.append("06");
                }
                response.push_back(';');
                respondToSource(command, response, usbSerial, radioManager);
            }
            return true;
        }

        const std::string_view bands = cat::ParserUtils::getParameters(command.originalMessage);
        const bool valid = isValidBandLevels(bands);

        if (isSet(command)) {
            if (!valid) {
                ESP_LOGW(TAG, "Invalid %s band data (%zu chars): %s",
                         command.command.c_str(), bands.size(), command.originalMessage.c_str());
                return false;
            }
            if (shouldSendToRadio(command)) {
                sendToRadio(radioSerial, command.originalMessage);
            }
            return true;
        }

        if (command.type == CommandType::Answer) {
            if (valid) {
                routeAnswerResponse(command, command.originalMessage, usbSerial, radioManager);
            } else {
                ESP_LOGW(TAG, "Dropping malformed %s answer (%zu chars)", command.command.c_str(), bands.size());
            }
            return true;
        }

        return false;
    }

    bool AudioEqualizerCommandHandler::isValidEqSetting(const std::string_view params) {
        const auto inRange = [](const char c, const char max) { return c >= '0' && c <= max; };
        return params.size() == 3 &&
               inRange(params[0], MAX_EQ_TARGET) &&
               inRange(params[1], MAX_EQ_MODE) &&
               inRange(params[2], MAX_EQ_CURVE);
    }

    bool AudioEqualizerCommandHandler::isValidBandLevels(const std::string_view bands) {
        if (bands.size() != static_cast<size_t>(EQ_BAND_COUNT) * 2) {
            return false;
        }
        for (size_t i = 0; i < bands.size(); i += 2) {
            const auto level = cat::ParserUtils::parseNumber<unsigned>(bands.substr(i, 2));
            if (!level || *level > MAX_EQ_BAND_LEVEL) {
                return false;
            }
        }
        return true;
    }
} // namespace radio
