#include "AudioEqualizerCommandHandler.h"
#include "CatSpec.h"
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
            if (!isSpecRead(command)) {
                return false;
            }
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
            return forwardSpecSet(command, radioSerial);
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
        // Frames are checked against the spec from originalMessage: a ParamValue only
        // holds 15 characters of the 36-digit band block.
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

        if (isSet(command)) {
            return forwardSpecSet(command, radioSerial);
        }

        if (command.type == CommandType::Answer) {
            if (cat::spec::validate(command.originalMessage, cat::spec::FrameKind::Answer)) {
                routeAnswerResponse(command, command.originalMessage, usbSerial, radioManager);
            } else {
                ESP_LOGW(TAG, "Dropping malformed answer: %s", command.originalMessage.c_str());
            }
            return true;
        }

        return false;
    }
} // namespace radio
