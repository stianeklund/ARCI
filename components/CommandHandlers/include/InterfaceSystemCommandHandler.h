#pragma once

#include "BaseCommandHandler.h"

namespace radio
{

    /**
     * @brief Handler for interface and system control commands
     *
     * These commands manage the CAT interface itself, transceiver power state,
     * and other system-level functions like panel lock and resets.
     *
     * Commands handled:
     * - AI: Auto Information (AI) function
     * - PS: Power control
     * - SR: Reset the transceiver
     * - LK: Panel lock
     * - TC: Terminal Control (indicates a program like ARCP is connected)
     */
    class InterfaceSystemCommandHandler final : public BaseCommandHandler
    {
    public:
        InterfaceSystemCommandHandler();

        // ICommandHandler interface
        bool handleCommand(const RadioCommand &cmd, ISerialChannel &radioSerial, ISerialChannel &usbSerial,
                           RadioManager &rm) override;

        // Public AI coordination helper for external monitoring
        static void logAiCoordinationSnapshot(const RadioState &state);

        // Return the physical-radio AI mode required by ARCI's collector.
        // This is independent from each CAT client's virtual AI preference.
        static int calculateRadioAIMode(const RadioState &state);

        // True when the radio's reported AI mode gives the collector what desiredMode
        // asks for. AI2 and AI4 both send auto-information and differ only in whether
        // the radio keeps the setting across power-off, so AI4 also satisfies a desired
        // AI2. A desired AI4 (a client explicitly asked for backup) still needs AI4.
        // RadioState::AI_MODE_UNKNOWN (radio never answered) satisfies nothing.
        static constexpr bool isRadioAiSatisfied(const int desiredMode, const int reportedMode)
        {
            return reportedMode == desiredMode || (desiredMode == AI_ON && reportedMode == AI_BACKUP_ON);
        }

        // Public logging tag for use by helper functions
        static constexpr auto TAG = "InterfaceSystemCommandHandler";

    private:
        bool handleAI(const RadioCommand &command, ISerialChannel &radioSerial, ISerialChannel &usbSerial,
                      RadioManager &radioManager) const;
        bool handlePS(const RadioCommand &cmd, ISerialChannel &radioSerial, ISerialChannel &usbSerial,
                      RadioManager &rm) const;

        static bool handleSR(const RadioCommand &cmd, ISerialChannel &radioSerial, ISerialChannel &usbSerial,
                             RadioManager &rm);
        bool handleLK(const RadioCommand &cmd, ISerialChannel &radioSerial, ISerialChannel &usbSerial,
                      RadioManager &rm) const;
        bool handleTC(const RadioCommand &cmd, ISerialChannel &radioSerial, ISerialChannel &usbSerial,
                      const RadioManager &rm) const;

        // Helper functions
        static bool isValidAIMode(int mode);

        static bool isValidPowerState(int state);

        static bool isValidLockState(int state);

        static bool isValidTerminalControlState(int state);

        static std::string formatAIResponse(int mode);

        static std::string formatPSResponse(int state);

        // AI coordination helper methods
        void updateClientAIMode(CommandSource source, int mode, ISerialChannel &radioSerial,
                                RadioManager &radioManager) const;

        static std::string formatLKResponse(int state);

        static std::string formatTCResponse(int state);

        // Constants - Per TS-590SG specification
        static constexpr int AI_OFF = 0; // AI off
        static constexpr int AI_ON = 2; // AI on (no backup)
        static constexpr int AI_BACKUP_ON = 4; // AI on (with backup)
        static constexpr int PS_OFF = 0; // Power off
        static constexpr int PS_ON = 1; // Power on
        static constexpr int LK_OFF = 0; // Panel unlocked
        static constexpr int LK_ON = 1; // Panel locked
        static constexpr int TC_OFF = 0; // Terminal control off
        static constexpr int TC_ON = 1; // Terminal control on
    };

} // namespace radio
