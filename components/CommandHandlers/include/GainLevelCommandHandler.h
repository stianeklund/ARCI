#pragma once

#include "AntennaCommandHandler.h"
#include "BaseCommandHandler.h"

namespace radio {

/**
 * @brief Handler for gain and level control commands
 * 
 * This group manages all gain and level settings. These related parameters
 * often interact (e.g., AGC and RF Gain).
 * 
 * Commands handled:
 * - AG: AF (Audio Frequency) gain
 * - RG: RF (Radio Frequency) Gain
 * - MG: Microphone gain
 * - CG: Carrier level (for AM/FM modes)
 * - ML: TX Monitor output level
 * - VG: VOX gain
 */
class GainLevelCommandHandler : public BaseCommandHandler {
public:
    GainLevelCommandHandler();

    // ICommandHandler interface
    bool canHandle(const RadioCommand& command) const override;
    bool handleCommand(const RadioCommand &command,
                       ISerialChannel &radioSerial,
                       ISerialChannel &usbSerial,
                       RadioManager &radioManager) override;

private:
    // Existing commands from GainCommandHandler
    bool handleAG(const RadioCommand& command, ISerialChannel& radioSerial,
                  ISerialChannel& usbSerial, RadioManager& radioManager) const;
    bool handleRG(const RadioCommand& command, ISerialChannel& radioSerial,
                  ISerialChannel& usbSerial, RadioManager& radioManager) const;

    // New commands to implement
    bool handleMG(const RadioCommand& command, ISerialChannel& radioSerial,
                  ISerialChannel& usbSerial, RadioManager& radioManager) const;
    bool handleCG(const RadioCommand& command, ISerialChannel& radioSerial,
                  ISerialChannel& usbSerial, RadioManager& radioManager);
    bool handleML(const RadioCommand& command, ISerialChannel& radioSerial,
                  ISerialChannel& usbSerial, RadioManager& radioManager);
    bool handleVG(const RadioCommand& command, ISerialChannel& radioSerial,
                  ISerialChannel& usbSerial, RadioManager& radioManager);

    // Helper functions
    int parseGainValue(const RadioCommand& command) const;
    static int parseAfGain(const RadioCommand& command);
    bool isValidGainValue(int value) const;
    bool isValidVoxLevel(int level) const;

    static constexpr bool isInRange(const int value, const int min, const int max) {
        return value >= min && value <= max;
    }

    // Ranges from spec/ts590sg_cat_commands_v3.json
    static constexpr int MIN_VOX_LEVEL = 0;      // VG 000-009
    static constexpr int MAX_VOX_LEVEL = 9;

    static constexpr int MIN_GAIN = 0;           // AG P2, RG 000-255
    static constexpr int MAX_GAIN = 255;

    static constexpr int MIN_MIC_GAIN = 0;       // MG 000-100
    static constexpr int MAX_MIC_GAIN = 100;

    static constexpr int MIN_MONITOR_LEVEL = 0;  // ML 000-020 (TS-590SG; 000 = OFF)
    static constexpr int MAX_MONITOR_LEVEL = 20;


    static constexpr int MIN_CARRIER_LEVEL = 0;
    static constexpr int MAX_CARRIER_LEVEL = 100;
    
    static constexpr const char* TAG = "GainLevelCommandHandler";
};

} // namespace radio