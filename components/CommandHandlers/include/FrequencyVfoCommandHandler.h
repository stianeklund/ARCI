#pragma once

#include "BaseCommandHandler.h"
#include "FrequencyFormatter.h"
#include <optional>
#include <string_view>

namespace radio {
/**
     * @brief Consolidated handler for frequency, VFO, and RIT/XIT commands
     *
     * Combines functionality from FrequencyCommandHandler, VfoCommandHandler, and RitXitCommandHandler
     * into a single comprehensive handler for all frequency and VFO control operations.
     *
     * Handles commands:
     * - FA: VFO A frequency
     * - FB: VFO B frequency
     * - DN: Frequency/Channel down
     * - UP: Frequency/Channel up
     * - FR: Select VFO/Memory (simplex)
     * - FT: Select VFO (split)
     * - FS: Fine Tuning function
     * - TS: TF-Set (transfer frequency to VFO) - NEW
     * - SP: Split operation frequency settings
     * - RC: RIT/XIT clear
     * - RT: RIT on/off
     * - XT: XIT on/off
     * - RD: RIT/XIT frequency down
     * - RU: RIT/XIT frequency up
     * - RO: RIT/XIT offset (direct control) - NEW
     * - VV: VFO copy (A=B) - NEW
     * - XO: Transverter frequency offset - NEW
     * - EM: Emergency communication frequency mode - NEW
     * - CH: MULTI/CH encoder single step - NEW
     */
class FrequencyVfoCommandHandler final : public BaseCommandHandler {
public:
    FrequencyVfoCommandHandler();

    // ICommandHandler interface
    bool handleCommand(const RadioCommand &cmd, ISerialChannel &radioSerial, ISerialChannel &usbSerial,
                       RadioManager &rm) override;

private:
    bool handleFA(const RadioCommand &cmd, ISerialChannel &radioSerial, ISerialChannel &usbSerial,
                  RadioManager &rm) const;
    bool handleFB(const RadioCommand &cmd, ISerialChannel &radioSerial, ISerialChannel &usbSerial,
                  RadioManager &rm) const;
    bool handleFR(const RadioCommand &cmd, ISerialChannel &radioSerial, ISerialChannel &usbSerial,
                  RadioManager &rm) const;
    bool handleFT(const RadioCommand &cmd, ISerialChannel &radioSerial, ISerialChannel &usbSerial,
                  RadioManager &rm) const;
    bool handleFS(const RadioCommand &cmd, ISerialChannel &radioSerial, ISerialChannel &usbSerial,
                  RadioManager &rm) const;
    bool handleSP(const RadioCommand &cmd, ISerialChannel &radioSerial, ISerialChannel &usbSerial,
                  RadioManager &rm) const;
    bool handleUP(const RadioCommand &cmd, ISerialChannel &radioSerial, RadioManager &rm) const;
    bool handleDN(const RadioCommand &cmd, ISerialChannel &radioSerial, RadioManager &rm) const;
    bool handleRT(const RadioCommand &cmd, ISerialChannel &radioSerial, ISerialChannel &usbSerial,
                  RadioManager &rm) const;
    bool handleXT(const RadioCommand &cmd, ISerialChannel &radioSerial, ISerialChannel &usbSerial,
                  RadioManager &rm) const;

    static bool handleRC(const RadioCommand &cmd, ISerialChannel &radioSerial, ISerialChannel &usbSerial,
                         RadioManager &rm);
    enum class StepDirection : uint8_t { Up, Down };
    // RU (Up) / RD (Down): RIT/XIT step change, or scan speed while scanning
    bool handleRitXitStep(const RadioCommand &cmd, ISerialChannel &radioSerial, RadioManager &rm,
                          StepDirection direction) const;
    bool handleRO(const RadioCommand &cmd, ISerialChannel &radioSerial, ISerialChannel &usbSerial,
                  RadioManager &rm) const;
    bool handleTS(const RadioCommand &cmd, ISerialChannel &radioSerial, ISerialChannel &usbSerial,
                  RadioManager &rm) const;

    static bool handleVV(const RadioCommand &cmd, ISerialChannel &radioSerial, ISerialChannel &usbSerial,
                         RadioManager &rm);
    bool handleXO(const RadioCommand &cmd, ISerialChannel &radioSerial, ISerialChannel &usbSerial,
                  RadioManager &rm) const;

    static bool handleEM(const RadioCommand &cmd, ISerialChannel &radioSerial, ISerialChannel &usbSerial,
                         const RadioManager &rm);
    bool handleCH(const RadioCommand &cmd, ISerialChannel &radioSerial, ISerialChannel &usbSerial,
                  RadioManager &rm) const;

    // Helper functions
    enum class Vfo : uint8_t { A, B };

    // FA/FB P1 from the raw frame: exactly 11 digits, else nullopt
    [[nodiscard]] static std::optional<uint64_t> parseFrequencyField(const RadioCommand &cmd);
    // A local FA/FB set stays pending until the radio echoes the same value
    static void markFrequencyPending(RadioState &state, Vfo vfo, uint64_t radioFrequency);
    [[nodiscard]] static bool isAwaitingRadioConfirmation(const RadioState &state, Vfo vfo);
    [[nodiscard]] static std::optional<int> parseRitXitStepHz(std::string_view params);
    [[nodiscard]] static std::string formatRitXitStepCommand(std::string_view prefix, int stepHz);
    [[nodiscard]] int parseVfoValue(const RadioCommand &cmd) const;
    [[nodiscard]] int parseOffsetValue(const RadioCommand &cmd) const;
    [[nodiscard]] static std::string formatOffsetResponse(int offset);
    [[nodiscard]] static uint32_t getStepSizeForMode(int mode);
    // UP/DN set step count 0-99 (bare "UP;"/"DN;" = 1), -1 when the spec rejects the frame
    [[nodiscard]] static int parseMicStepCount(const RadioCommand &cmd);
    // NOTE: Transverter offset helpers moved to RadioManager (baseToDisplayFrequency/displayToBaseFrequency)

    // Constants (frequency range: RadioState::isValidFrequency)
    // Frequency step sizes based on mode (Hz)
    static constexpr uint32_t STEP_SIZE_SSB = 2500; // 2.5 kHz
    static constexpr uint32_t STEP_SIZE_CW = 500;   // 500 Hz
    static constexpr uint32_t STEP_SIZE_AM = 5000;  // 5 kHz
    static constexpr uint32_t STEP_SIZE_FM = 5000;  // 5 kHz
    static constexpr uint32_t STEP_SIZE_DEFAULT = 2500;

    // RIT/XIT limits (Hz)
    static constexpr int MIN_RIT_XIT_OFFSET = -9999;
    static constexpr int MAX_RIT_XIT_OFFSET = 9999;
    static constexpr int RIT_XIT_STEP = 10;          // 10 Hz per step
    static constexpr size_t RIT_XIT_PARAM_WIDTH = 5; // RU/RD P1 width per spec

    static constexpr const char *TAG = "FrequencyVfoCommandHandler";
};
} // namespace radio
