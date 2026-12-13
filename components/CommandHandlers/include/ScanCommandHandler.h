#pragma once

#include "BaseCommandHandler.h"

namespace radio {

/**
 * @brief Handler for scan and sweep operation commands
 * 
 * Handles all scan, sweep and related search operations on the TS-590SG.
 * 
 * Commands handled (consolidated to avoid prefix collisions):
 * - SC: Scan status/control
 * - SS: Program Slow Scan Frequency
 * - SU: Scan group setup / step
 */
class ScanCommandHandler : public BaseCommandHandler {
public:
    ScanCommandHandler();

    // ICommandHandler interface
    bool handleCommand(const RadioCommand &command,
                       ISerialChannel &radioSerial,
                       ISerialChannel &usbSerial,
                       RadioManager &radioManager) override;

private:
    static constexpr const char* TAG = "ScanCommandHandler";
    
    bool handleSC(const RadioCommand& command,
                  ISerialChannel& radioSerial,
                  ISerialChannel& usbSerial,
                  RadioManager& radioManager);
    
    static bool handleSS(const RadioCommand& command,
                         ISerialChannel& radioSerial,
                         ISerialChannel& usbSerial,
                         RadioManager& radioManager);

    static bool handleSU(const RadioCommand& command,
                         ISerialChannel& radioSerial,
                         ISerialChannel& usbSerial,
                         RadioManager& radioManager);

    /// Shared SS/SU flow: forward reads with query origin, validate + forward sets,
    /// route answers. Frames are taken from originalMessage verbatim.
    static bool handleForwardedEntry(const RadioCommand& command,
                                     ISerialChannel& radioSerial,
                                     ISerialChannel& usbSerial,
                                     RadioManager& radioManager,
                                     bool (*isValidSet)(std::string_view));

    static bool isValidScanGroupSet(std::string_view params);
    static bool isValidSlowScanSet(std::string_view params);
};

} // namespace radio
