#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include "ToneFunction.h"

namespace radio {

/**
     * @brief Represents a single channel in the Auto Mode memory map
     */
struct AutoModeChannel {
    std::atomic<uint64_t> frequency{0};
    std::atomic<int8_t> mode{-1};
    std::atomic<bool> dataMode{false};
};

// VFO frequencies, mode, VFO selection, split and RIT/XIT (FA/FB/MD/DA/FR/FT/SP/RT/XT/RU/FS/TS/BD)
struct VfoMirror {
    std::atomic<uint64_t> vfoAFrequency{0};
    std::atomic<uint64_t> vfoBFrequency{0};
    std::atomic<int8_t> mode{-1};         // Operating mode (LSB, USB, CW, etc.)
    std::atomic<int8_t> dataMode{0};      // Data mode setting
    std::atomic<uint8_t> currentRxVfo{0}; // Current receive VFO (FR command)
    std::atomic<uint8_t> currentTxVfo{0}; // Current transmit VFO (FT command)
    std::atomic<uint8_t> splitSetting{0}; // Split setting status (0=off, 1=in-progress)
    std::atomic<bool> split{false};       // Split operation status
    std::atomic<bool> ritOn{false};       // RIT enabled
    std::atomic<bool> xitOn{false};       // XIT enabled
    std::atomic<int32_t> ritXitOffset{0}; // RIT/XIT offset in Hz
    std::atomic<bool> fineTune{false};    // Fine Tune status
    std::atomic<bool> tfSet{false};       // TF-Set status
    std::atomic<int> bandNumber{0};       // Current band number (0-10); shared source of truth for band up/down buttons
};

// Receiver: antenna, front end, gains, filters, AGC, noise and notch processing
struct RxMirror {
    std::atomic<int> ifShiftValue{0};         // IF shift value
    std::atomic<uint8_t> mainAntenna{0};      // Main antenna (0=ANT1, 1=ANT2)
    std::atomic<bool> rxAnt{false};           // RX antenna setting
    std::atomic<bool> attenuator{false};      // Attenuator on/off
    std::atomic<bool> preAmplifier{false};    // Pre-amplifier
    std::atomic<bool> rxAtIn{false};          // RX ATU in/thru
    std::atomic<int> afGain{0};               // AF gain level
    std::atomic<int> rfGain{0};               // RF gain level
    std::atomic<int8_t> beatCancelMode{0};    // Beat Cancel mode (0=OFF, 1=BC1, 2=BC2)
    std::atomic<int> manualNotchFrequency{0}; // Manual notch frequency
    std::atomic<int> ifFilter{0};             // IF Filter
    std::atomic<int> dspFilterBandwidth{0};   // DSP filter bandwidth (FW command for CW/FSK/FM)
    std::atomic<int> agcMode{0};              // AGC mode (0=OFF, 1=Slow, 2=Fast, 3=Restore)
    std::atomic<int> previousAgcMode{2};      // Previous non-OFF AGC mode for GC3 restore (default: Fast)
    std::atomic<int> agcTimeConstant{0};      // AGC time constant
    std::atomic<int> noiseBlanker{0};         // Noise Blanker
    std::atomic<int> noiseBlankerLevel{0};    // Noise Blanker level
    std::atomic<int> noiseReductionMode{0};   // Noise Reduction mode (0=OFF, 1=NR1, 2=NR2)
    std::atomic<int> nr1Level{5};             // NR1 level (1-10, default 5)
    std::atomic<int> nr2Speed{5};             // NR2 SPAC speed (0-9, default 5 = 12ms)
    std::atomic<int> notchFilterMode{0};      // Notch Filter mode
    std::atomic<int> notchFilterBandwidth{0}; // Notch Filter bandwidth
    std::atomic<int> receiveHighCut{0};       // Receive high-cut
    std::atomic<int> receiveLowCut{0};        // Receive low-cut
};

// Transmitter: drive and ATU, power, speech processor, VOX and voice-message playback
struct TxMirror {
    std::atomic<bool> drvOut{false};             // Drive output setting
    std::atomic<bool> txAtIn{false};             // TX ATU in/thru
    std::atomic<bool> atTuning{false};           // ATU tuning active
    std::atomic<int> processor{0};               // Processor setting
    std::atomic<int> microphoneGain{0};          // Microphone gain
    std::atomic<int> txMonitorLevel{0};          // TX Monitor level
    std::atomic<int> speechProcessorInLevel{0};  // Speech Processor input level
    std::atomic<int> speechProcessorOutLevel{0}; // Speech Processor output level
    std::atomic<bool> voxEnabled{false};         // VOX enabled status
    std::atomic<int> voxDelay{0};                // VOX delay in ms (VD)
    std::atomic<int> transmitPower{5};           // Transmit power (default 5W, minimum legal value)
    std::atomic<int> txTunePower{0};             // TX Tune power
    std::atomic<int> carrierLevel{0};            // Carrier level
    std::atomic<int> playbackChannel{0};         // Playback channel
    std::array<int, 3> playbackQueue{};          // Playback queue (dispatch-only; array, not thread-critical)
};

// CW keyer
struct CwMirror {
    std::atomic<bool> cwTune{false};    // CW Tune status
    std::atomic<int> keyingSpeed{0};    // Keying speed
    std::atomic<int> cwBreakInDelay{0}; // CW break-in delay
};

// Tone and CTCSS (TO/CT/TN/CN and IF P13/P14)
struct ToneMirror {
    std::atomic<uint8_t> toneFrequency{0};                 // Tone frequency index (TN, 00-42)
    std::atomic<uint8_t> ctcssFrequency{0};                // CTCSS frequency index (CN, 00-42)
    std::atomic<ToneFunction> function{ToneFunction::Off}; // Tone / CTCSS / Cross Tone; see ToneFunction.h
};

// Meters (RM/SM)
struct MeterMirror {
    std::atomic<int> meterFunction{1}; // Meter function (1=SWR, 2=COMP, 3=ALC)
    std::atomic<int> meterSmRaw{0};    // S-meter dots from the SM answer, 0-30
    std::atomic<int> meterSwr{0};      // SWR meter value
    std::atomic<int> meterComp{0};     // COMP meter value
    std::atomic<int> meterAlc{0};      // ALC meter value
};

// Memory channels, quick memory, scan and Auto Mode (MC/QR/SC/VS/AS)
struct MemoryMirror {
    std::atomic<uint16_t> memoryChannel{0};      // Current memory channel
    std::atomic<bool> quickMemoryEnabled{false}; // Quick memory enabled
    std::atomic<uint8_t> quickMemoryChannel{0};  // Quick memory channel 0-9
    std::atomic<uint8_t> scanStatus{0};          // Scan status
    std::atomic<int> visualScanStatus{0};        // Visual Scan status (0=OFF, 1=ON, 2=Pause)
    std::array<AutoModeChannel, 32> autoModeChannels;
};

} // namespace radio
