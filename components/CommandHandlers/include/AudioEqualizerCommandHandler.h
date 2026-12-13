#pragma once

#include "BaseCommandHandler.h"

namespace radio {

/**
 * @brief Handler for audio processing and equalizer commands
 * 
 * Handles audio equalization commands for the TS-590SG according to specification.
 * 
 * Commands handled:
 * - EQ: Audio equalizer mode
 * - UR: RX equalizer (18-band user levels)
 * - UT: TX equalizer (18-band user levels)
 */
class AudioEqualizerCommandHandler : public BaseCommandHandler {
public:
    AudioEqualizerCommandHandler();

    // ICommandHandler interface
    bool handleCommand(const RadioCommand &command,
                       ISerialChannel &radioSerial,
                       ISerialChannel &usbSerial,
                       RadioManager &radioManager) override;

private:
    static constexpr const char* TAG = "AudioEqualizerCommandHandler";
    
    static bool handleEQ(const RadioCommand& command,
                         ISerialChannel& radioSerial,
                         ISerialChannel& usbSerial,
                         RadioManager& radioManager);

    static bool handleUserEqualizer(const RadioCommand& command,
                                    ISerialChannel& radioSerial,
                                    ISerialChannel& usbSerial,
                                    RadioManager& radioManager);

    static constexpr int EQ_BAND_COUNT = 18;
};

} // namespace radio