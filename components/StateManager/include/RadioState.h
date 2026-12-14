#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <string>
#include <string_view>
#include "CatPortSessions.h"
#include "PanelActivity.h"
#include "PendingVfoSet.h"
#include "QueryBookkeeping.h"
#include "TransmitOwnership.h"

namespace radio {

/**
     * @brief Represents a single channel in the Auto Mode memory map
     */
struct AutoModeChannel {
    std::atomic<uint64_t> frequency{0};
    std::atomic<int8_t> mode{-1};
    std::atomic<bool> dataMode{false};
};

/**
     * @brief Single authoritative data model for all radio state
     *
     * Lives in internal SRAM, which the ESP32-S3 CPU reads without a data cache, so
     * member order carries no performance meaning: fields are grouped by topic only.
     **/

struct RadioState {
    // VFO frequencies in Hz (FA/FB/IF)
    std::atomic<uint64_t> vfoAFrequency{0};
    std::atomic<uint64_t> vfoBFrequency{0};

    // Mode, VFO selection and TX state (MD/DA/FR/FT/TX/RX/PS)
    std::atomic<int8_t> mode{-1};                   // Operating mode (LSB, USB, CW, etc.)
    std::atomic<int8_t> dataMode{0};                // Data mode setting
    std::atomic<uint8_t> currentRxVfo{0};           // Current receive VFO (FR command)
    std::atomic<uint8_t> currentTxVfo{0};           // Current transmit VFO (FT command)
    std::atomic<uint8_t> splitSetting{0};           // Split setting status (0=off, 1=in-progress)
    std::atomic<bool> split{false};                 // Split operation status
    std::atomic<bool> powerOn{false};               // Radio power state
    std::atomic<bool> powerStateEstablished{false}; // Has PS answer been received from radio?

    std::atomic<bool> radioConnected{false}; // Physical radio connection status

    // Local FA/FB sets awaiting radio confirmation
    PendingVfoSet pendingVfoA;
    PendingVfoSet pendingVfoB;

    PanelActivity panelActivity;

    // AI modes and RIT/XIT
    // Physical radio AI mode as last reported (0, 2 or 4). AI_MODE_UNKNOWN until the
    // radio answers AI; so the first collector enforcement is not a false mismatch.
    // Every consumer tests for 2/4 explicitly, so unknown behaves like AI off.
    static constexpr uint8_t AI_MODE_UNKNOWN = 0xFF;
    std::atomic<uint8_t> aiMode{AI_MODE_UNKNOWN};

    std::atomic<bool> ritOn{false};     // RIT enabled
    std::atomic<bool> xitOn{false};     // XIT enabled
    std::atomic<bool> keepAlive{false}; // Keep alive status

    // Power-off debounce: timestamp when PS0 was requested locally
    // Used to ignore PS1 responses during radio power-down sequence (~2s window)
    std::atomic<uint64_t> powerOffRequestTime{0};

    // AI coordination control
    std::atomic<uint64_t> lastAiCoordinationTime{0}; // Timestamp of last AI coordination (for debouncing)
    std::atomic<bool> macroInProgress{false};        // Flag indicating macro execution in progress

    // Transmitter owner, mode and timeout; the one source of "is the radio transmitting"
    TransmitOwnership transmitOwnership;

    // Offset values
    std::atomic<int> ifShiftValue{0};     // IF shift value
    std::atomic<int32_t> ritXitOffset{0}; // RIT/XIT offset in Hz

    // === SHARED STATE: Accessed from multiple tasks (Button/Encoder/Macro/Dispatch) ===
    // These fields are atomic to prevent data races and torn reads: command handlers
    // write them under the dispatch mutex, while ButtonHandler/EncoderHandler/
    // MultiEncoderHandler/RadioManager UI paths read and write them outside it.
    // All are <=4-byte scalars, so atomic access is lock-free and free on Xtensa.

    // Band and antenna state (accessed by ButtonHandler, EncoderHandler, MacroManager)
    std::atomic<int> bandNumber{0};       // Current band number (0-10); shared source of truth for band up/down buttons
    std::atomic<uint8_t> mainAntenna{0};  // Main antenna (0=ANT1, 1=ANT2)
    std::atomic<bool> transverter{false}; // Transverter mode
    std::atomic<bool> transverterOffsetEnabled{
        false}; // Controls whether to translate FA/FB/IF for display/USB using XO offset
    std::atomic<bool> transverterOffsetPlus{true}; // Transverter offset direction (true=plus, false=minus)
    std::atomic<uint64_t> transverterOffsetHz{0};  // Transverter offset frequency in Hz

    // Transverter-related menu settings (accessed by MacroManager for state comparison)
    std::atomic<int> drvConnectorMode{0};    // EX085: DRV connector output function (0=DRO, 1=ANT)
    std::atomic<int> hfLinearAmpControl{0};  // EX059: HF linear amplifier control (should be 3 for transverter)
    std::atomic<int> vhfLinearAmpControl{0}; // EX060: 50 MHz linear amplifier control (should be 3 for transverter)
    std::atomic<bool> rxAnt{false};          // RX antenna setting
    std::atomic<bool> drvOut{false};         // Drive output setting
    std::atomic<bool> attenuator{false};     // Attenuator on/off
    std::atomic<bool> rxAtIn{false};         // RX ATU in/thru
    std::atomic<bool> txAtIn{false};         // TX ATU in/thru
    std::atomic<bool> atTuning{false};       // ATU tuning active
    // ARCI extension: bands with an explicitly configured ATU state and the
    // corresponding IN bits. Bit positions follow bandNumber (0=1.8 MHz,
    // ... 9=50 MHz, 10=general coverage).
    std::atomic<uint16_t> tunerConfiguredBands{0};
    std::atomic<uint16_t> tunerEnabledBands{0};

    // Memory and channel (atomic for thread safety)
    std::atomic<uint16_t> memoryChannel{0}; // Current memory channel
    std::atomic<uint8_t> scanStatus{0};     // Scan status

    // Audio and RF settings (accessed during gain adjustments)
    std::atomic<int> afGain{0}; // AF gain level
    std::atomic<int> rfGain{0}; // RF gain level

    // Other audio/processing settings (shared: written under dispatch, read/written by UI paths)
    std::atomic<int> processor{0};               // Processor setting
    std::atomic<int> microphoneGain{0};          // Microphone gain
    std::atomic<int> txMonitorLevel{0};          // TX Monitor level
    std::atomic<int> speechProcessorInLevel{0};  // Speech Processor input level
    std::atomic<int> speechProcessorOutLevel{0}; // Speech Processor output level

    // Tone and squelch settings
    std::atomic<uint8_t> toneFrequency{0};    // Tone frequency
    std::atomic<int8_t> beatCancelMode{0};    // Beat Cancel mode (0=OFF, 1=BC1, 2=BC2)
    std::atomic<int> manualNotchFrequency{0}; // Manual notch frequency
    std::atomic<int> toneState{0};            // Tone state

    // Flags (atomic for cross-task access)
    std::atomic<bool> cwTune{false};             // CW Tune status
    std::atomic<bool> fineTune{false};           // Fine Tune status
    std::atomic<bool> panelLock{false};          // Panel lock status (accessed by ButtonHandler)
    std::atomic<bool> preAmplifier{false};       // Pre-amplifier
    std::atomic<bool> tfSet{false};              // TF-Set status
    std::atomic<bool> voxEnabled{false};         // VOX enabled status
    std::atomic<bool> quickMemoryEnabled{false}; // Quick memory enabled
    std::atomic<uint8_t> quickMemoryChannel{0};  // Quick memory channel 0-9

    // Various settings (atomic: written under dispatch, read/written by Button/Encoder/UI paths)
    std::atomic<int> carrierLevel{0}; // Carrier level
    std::atomic<int> voxDelay{0};     // VOX delay in ms (VD)
    std::atomic<int> ifFilter{0};     // IF Filter
    // Auto IF-filter follow on split+CW (UIFF). UI-synced with the display, session-only:
    // deliberately NOT NVS-persisted here (the display owns persistence), so it resets to
    // false on boot. Drives RadioManager::applyAutoFilterPolicy().
    std::atomic<bool> autoFilterBSplitCw{false};
    std::atomic<int> dspFilterBandwidth{0};   // DSP filter bandwidth (FW command for CW/FSK/FM)
    std::atomic<int> agcMode{0};              // AGC mode (0=OFF, 1=Slow, 2=Fast, 3=Restore)
    std::atomic<int> previousAgcMode{2};      // Previous non-OFF AGC mode for GC3 restore (default: Fast)
    std::atomic<int> agcTimeConstant{0};      // AGC time constant
    std::atomic<int> keyingSpeed{0};          // Keying speed
    std::atomic<int> vgs1Target{0};           // VGS-1 target
    std::atomic<int> vgs1Status{0};           // VGS-1 status
    std::atomic<int> noiseBlanker{0};         // Noise Blanker
    std::atomic<int> noiseBlankerLevel{0};    // Noise Blanker level
    std::atomic<int> noiseReductionMode{0};   // Noise Reduction mode (0=OFF, 1=NR1, 2=NR2)
    std::atomic<int> nr1Level{5};             // NR1 level (1-10, default 5)
    std::atomic<int> nr2Speed{5};             // NR2 SPAC speed (0-9, default 5 = 12ms)
    std::atomic<int> notchFilterMode{0};      // Notch Filter mode
    std::atomic<int> notchFilterBandwidth{0}; // Notch Filter bandwidth
    std::atomic<int> playbackChannel{0};      // Playback channel
    std::array<int, 3> playbackQueue{};       // Playback queue (dispatch-only; array, not thread-critical)
    std::atomic<int> transmitPower{5};        // Transmit power (default 5W, minimum legal value)
    std::atomic<int> meterFunction{1};        // Meter function (1=SWR, 2=COMP, 3=ALC)
    std::atomic<int> meterSmRaw{0};           // S-meter dots from the SM answer, 0-30
    std::atomic<int> meterSwr{0};             // SWR meter value
    std::atomic<int> meterComp{0};            // COMP meter value
    std::atomic<int> meterAlc{0};             // ALC meter value
    std::atomic<int> cwBreakInDelay{0};       // CW break-in delay
    std::atomic<int> receiveHighCut{0};       // Receive high-cut
    std::atomic<int> receiveLowCut{0};        // Receive low-cut
    std::atomic<int> txTunePower{0};          // TX Tune power
    std::atomic<int> menuBank{0};             // Menu bank (0=A, 1=B)
    std::atomic<int> modeKey{0};              // Mode key
    std::atomic<int> visualScanStatus{0};     // Visual Scan status (0=OFF, 1=ON, 2=Pause)

    // Auto Mode channels (AS)
    std::array<AutoModeChannel, 32> autoModeChannels;

    // When state for each command last arrived; see QueryBookkeeping.h
    mutable CommandTimestampTable commandCache;

    // When each query was last sent to the radio; see QueryBookkeeping.h
    mutable RadioQueryLog queryTracker;

    // Per CAT port AI mode and forwarding state. Mutable: ForwardingPolicy records
    // dedup and query state through a const RadioState.
    mutable CatPortSessions catPorts;

    // UI state for panel-display overlay interactions (power slider, etc.)

    // Radio-side (base) VFO frequency range of the TS-590SG: 30 kHz - 60 MHz.
    // The CAT spec carries frequencies as an 11-digit Hz field (FA/FB/IF/XI P1)
    // and gives no range; the radio rejects anything outside its tuning range.
    // Transverter display offsets are applied on top of this base range by
    // RadioManager and never reach the radio or this check.
    static constexpr uint64_t MIN_FREQUENCY_HZ = 30'000;
    static constexpr uint64_t MAX_FREQUENCY_HZ = 60'000'000;

    /**
         * @brief Check if a radio (base) frequency is inside the TS-590SG tuning range
         */
    static constexpr bool isValidFrequency(const uint64_t freq)
    {
        return freq >= MIN_FREQUENCY_HZ && freq <= MAX_FREQUENCY_HZ;
    }

    /**
         * @brief Check if mode value is valid
         */
    static bool isValidMode(const int8_t mode)
    {
        return mode >= 0 && mode <= 9; // Typical mode range for most radios
    }

    /**
         * @brief Check if radio is in split mode based on VFO selection
         * @return true if RX and TX VFOs are different (split mode)
         */
    bool isInSplitMode() const
    {
        return currentRxVfo.load(std::memory_order_relaxed) != currentTxVfo.load(std::memory_order_relaxed);
    }

    /**
         * @brief Get the frequency of the currently active receive VFO
         * @return Current RX frequency in Hz
         */
    uint64_t getCurrentRxFrequency() const
    {
        return currentRxVfo.load(std::memory_order_relaxed) == 0 ? vfoAFrequency.load(std::memory_order_relaxed)
                                                                 : vfoBFrequency.load(std::memory_order_relaxed);
    }
};

} // namespace radio
