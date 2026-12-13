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

    static bool isValidEqSetting(std::string_view params);
    static bool isValidBandLevels(std::string_view bands);

    static constexpr char MAX_EQ_TARGET = '1';
    static constexpr char MAX_EQ_MODE = '7';
    static constexpr char MAX_EQ_CURVE = '7';
    static constexpr unsigned MAX_EQ_BAND_LEVEL = 30;
    static constexpr int EQ_BAND_COUNT = 18;
};

} // namespace radio