#pragma once

#include <array>
#include <atomic>
#include <string>
#include <string_view>
#include "rtos_mutex.h"

// Forward declaration for CommandSource with matching underlying type
namespace radio
{
    enum class CommandSource : uint8_t;
}

namespace radio
{

    /**
     * @brief Represents a single channel in the Auto Mode memory map
     */
    struct AutoModeChannel
    {
        std::atomic<uint64_t> frequency{0};
        std::atomic<int8_t> mode{-1};
        std::atomic<bool> dataMode{false};
    };

    /**
     * @brief Compact timestamp tracker using open-addressed hash table
     *
     * 256-slot hash table with 16-bit verification tags for collision detection.
     * With ~170 max entries (72 commands + up to 100 EX menus), load factor is
     * ~66% giving average probe length of ~1.5 with linear probing.
     *
     * Memory: ~4 KB per instance vs ~18 KB for the old flat array.
     */
    class CommandTimestampTracker
    {
    private:
        // Tag and timestamp are fused into a single 64-bit word so a slot is always
        // published and observed atomically. This removes tag/timestamp cross-pairing
        // (reader matching a new tag but reading an old timestamp), two-writer
        // interleaving on an empty slot, and lost invalidates. High 16 bits = the
        // verification tag (0 = empty slot); low 48 bits = microsecond timestamp
        // (2^48 us ~= 8.9 years of uptime, far beyond any esp_timer runtime).
        static constexpr int kTagShift = 48;
        static constexpr uint64_t kTimestampMask = (static_cast<uint64_t>(1) << kTagShift) - 1;
        static_assert(kTagShift + 16 == 64, "tag(16 bits) + timestamp(48 bits) must fill the 64-bit word");
        static_assert(kTimestampMask == 0x0000FFFFFFFFFFFFULL, "48-bit timestamp mask");

        struct Slot
        {
            std::atomic<uint64_t> value{0}; // high 16 bits: tag (0 = empty), low 48 bits: timestamp us
        };

        static constexpr uint64_t packSlot(const uint16_t tag, const uint64_t timestamp)
        {
            return (static_cast<uint64_t>(tag) << kTagShift) | (timestamp & kTimestampMask);
        }
        static constexpr uint16_t slotTag(const uint64_t word) { return static_cast<uint16_t>(word >> kTagShift); }
        static constexpr uint64_t slotTimestamp(const uint64_t word) { return word & kTimestampMask; }

        static constexpr size_t TABLE_SIZE = 256;
        static constexpr size_t MAX_PROBES = 8;

        static size_t computeTableIndex(std::string_view command)
        {
            if (command.empty())
            {
                return 0;
            }
            size_t h = static_cast<unsigned char>(command[0]);
            if (command.size() > 1)
            {
                h = h * 48 + static_cast<unsigned char>(command[1]);
            }
            constexpr size_t MAX_HASH_CHARS = 5;
            const size_t hashLen = std::min(command.size(), MAX_HASH_CHARS);
            for (size_t i = 2; i < hashLen; ++i)
            {
                h = h * 31 + static_cast<unsigned char>(command[i]);
            }
            return h % TABLE_SIZE;
        }

        static uint16_t computeTag(std::string_view command)
        {
            // 16-bit verification tag using a different hash mix to reduce false matches
            if (command.empty()) return 1; // never 0 (0 = empty slot)
            uint32_t h = 0x811c9dc5u; // FNV-1a offset basis
            for (char c : command)
            {
                h ^= static_cast<unsigned char>(c);
                h *= 0x01000193u; // FNV-1a prime
            }
            uint16_t t = static_cast<uint16_t>(h ^ (h >> 16));
            return t == 0 ? 1 : t; // ensure non-zero
        }

        mutable std::array<Slot, TABLE_SIZE> slots_{};

    public:
        void record(std::string_view command, const uint64_t timestamp) const
        {
            const size_t base = computeTableIndex(command);
            const uint16_t t = computeTag(command);
            const uint64_t fused = packSlot(t, timestamp);

            for (size_t i = 0; i < MAX_PROBES; ++i)
            {
                auto &slot = slots_[(base + i) % TABLE_SIZE];
                const uint16_t existing = slotTag(slot.value.load(std::memory_order_acquire));
                if (existing == t || existing == 0)
                {
                    // Single atomic publish: tag and timestamp can never be torn apart.
                    slot.value.store(fused, std::memory_order_release);
                    return;
                }
            }
            // Table full in probe window — overwrite last probed slot
            slots_[(base + MAX_PROBES - 1) % TABLE_SIZE].value.store(fused, std::memory_order_release);
        }

        uint64_t get(std::string_view command) const
        {
            const size_t base = computeTableIndex(command);
            const uint16_t t = computeTag(command);

            for (size_t i = 0; i < MAX_PROBES; ++i)
            {
                // Single atomic load: tag and timestamp are inherently paired.
                const uint64_t word = slots_[(base + i) % TABLE_SIZE].value.load(std::memory_order_acquire);
                const uint16_t existing = slotTag(word);
                if (existing == t)
                {
                    return slotTimestamp(word);
                }
                if (existing == 0)
                {
                    return 0; // empty slot — not found
                }
            }
            return 0;
        }

        bool isFresh(std::string_view command, const uint64_t currentTime, const uint64_t ttlUs) const
        {
            const uint64_t lastUpdate = get(command);
            return lastUpdate > 0 && currentTime - lastUpdate < ttlUs;
        }

        void clear() const
        {
            for (auto &slot : slots_)
            {
                slot.value.store(0, std::memory_order_relaxed);
            }
        }

        void invalidate(std::string_view command) const
        {
            const size_t base = computeTableIndex(command);
            const uint16_t t = computeTag(command);

            for (size_t i = 0; i < MAX_PROBES; ++i)
            {
                auto &slot = slots_[(base + i) % TABLE_SIZE];
                const uint16_t existing = slotTag(slot.value.load(std::memory_order_acquire));
                if (existing == t)
                {
                    // Keep the tag (slot stays claimed for probing), clear the timestamp
                    // so get() returns 0 and isFresh() reports stale — same semantics as
                    // the previous separate timestamp.store(0), but as one atomic word.
                    slot.value.store(packSlot(t, 0), std::memory_order_release);
                    return;
                }
                if (existing == 0)
                {
                    return;
                }
            }
        }

        void update(std::string_view command, const uint64_t timestamp) const { record(command, timestamp); }
        void recordQuery(std::string_view command, const uint64_t timestamp) const { record(command, timestamp); }

        bool wasRecentlyQueried(std::string_view command, const uint64_t currentTime,
                                const uint64_t ttlUs = 5000000) const
        {
            return isFresh(command, currentTime, ttlUs);
        }
    };

    // Compatibility aliases for existing code
    using CommandTimestamps = CommandTimestampTracker;
    using SentQueryTracker = CommandTimestampTracker;

    /**
     * @brief UI control types for panel-display interaction
     * These define which parameter is being adjusted via the UI overlay
     */
    enum class UIControl : uint8_t
    {
        None = 0,      // No UI active
        Power = 1,     // PC - RF output power (5-100W)
        CarrierLevel = 2, // ML - TX Monitor/Carrier level (0-20)
        AfGain = 3,    // AG - AF gain (0-255)
        RfGain = 4,    // RG - RF gain (0-255)
        MicGain = 5,   // MG - Microphone gain (0-100)
        NrLevel = 6,   // RL - NR1 level (1-10)
        NbLevel = 7,   // NL - Noise Blanker level (1-10)
        Nr2Speed = 8,  // RL - NR2 SPAC speed (0-9, 2-20ms)
        ProcInputLevel = 9,  // PL - Speech processor input level (0-100)
        ProcOutputLevel = 10, // PL - Speech processor output level (0-100)
        NotchFrequency = 11, // BP - Manual notch frequency (0-127)
        IfShift = 12,  // IS - IF shift (0-9999 Hz, CW/CW-R only)
        RitXitOffset = 13, // RU/RD - RIT/XIT offset (-9999 to +9999 Hz)
        DataMode = 14, // DA - Data mode ON/OFF toggle (0=OFF, 1=ON)
        CwCarrierLevel = 15, // CG - CW carrier level (0-100%)
        KeyingSpeed = 16, // KS - CW keying speed (4-60 WPM)
    };

    /**
     * @brief UI state for panel-display overlay interactions
     * Tracks when a UI adjustment mode is active (e.g., power slider)
     *
     * Owner: radio::PanelUiController. Lock: the dispatch lock (RadioManager::lockDispatch).
     * Every write, and every read that feeds a dispatch, runs under it; UICommandHandler
     * writes it as a dispatch handler, which already holds the lock. The fields are atomic
     * only so isActive() can be read without the lock as a routing hint.
     */
    struct UIState
    {
        std::atomic<uint8_t> activeControl{0};  // UIControl enum value
        std::atomic<int16_t> currentValue{0};   // Current displayed value
        std::atomic<int16_t> minValue{0};       // Minimum allowed value
        std::atomic<int16_t> maxValue{100};     // Maximum allowed value
        std::atomic<int16_t> stepSize{1};       // Step size for encoder adjustments
        std::atomic<uint64_t> activationTime{0}; // When UI mode was entered
        std::atomic<uint64_t> lastUpdateTime{0}; // Last encoder/value update
        std::atomic<uint64_t> timeoutUs{UI_TIMEOUT_DEFAULT_US}; // Configurable timeout

        // UI timeout defaults
        static constexpr uint64_t UI_TIMEOUT_DEFAULT_US = 5000000; // 5 seconds (default)
        static constexpr uint64_t UI_TIMEOUT_SHORT_US = 2000000;   // 2 seconds (for transient displays like IF shift)

        bool isActive() const { return activeControl.load(std::memory_order_relaxed) != static_cast<uint8_t>(UIControl::None); }

        UIControl getActiveControl() const { return static_cast<UIControl>(activeControl.load(std::memory_order_relaxed)); }

        bool isTimedOut(uint64_t currentTime) const {
            if (!isActive()) return false;
            uint64_t lastUpdate = lastUpdateTime.load(std::memory_order_relaxed);
            uint64_t timeout = timeoutUs.load(std::memory_order_relaxed);
            return lastUpdate > 0 && (currentTime - lastUpdate) > timeout;
        }

        void clear() {
            activeControl.store(static_cast<uint8_t>(UIControl::None), std::memory_order_relaxed);
            currentValue.store(0, std::memory_order_relaxed);
            activationTime.store(0, std::memory_order_relaxed);
            lastUpdateTime.store(0, std::memory_order_relaxed);
            timeoutUs.store(UI_TIMEOUT_DEFAULT_US, std::memory_order_relaxed);
        }
    };

    /**
     * @brief Single authoritative data model for all radio state
     *
     * Optimized layout:
     * - Cache-line aligned for hot-path fields (frequencies, mode, TX state)
     * - Grouped by access pattern to minimize cache misses
     * - Packed to minimize padding (8-byte atomics first, then smaller types)
     * - Non-atomic for fields that don't require thread-safety
     **/

    struct alignas(64) RadioState // Align to cache line boundary (64 bytes on ESP32-S3)
    {
        // === HOT PATH: Cache Line 0 (frequently accessed during command processing) ===
        // Group most-accessed fields together for optimal cache utilization

        // VFO frequencies (in Hz) - accessed on every FA/FB/IF command (~40% of traffic)
        std::atomic<uint64_t> vfoAFrequency{0}; // Offset 0
        std::atomic<uint64_t> vfoBFrequency{0}; // Offset 8

        // Timestamps for TTL caching (accessed frequently)
        std::atomic<uint64_t> lastVfoAUpdate{0}; // Offset 16
        std::atomic<uint64_t> lastVfoBUpdate{0}; // Offset 24

        // Mode and TX state (accessed on every MD/TX/RX command)
        std::atomic<int8_t> mode{-1}; // Offset 32 - Operating mode (LSB, USB, CW, etc.)
        std::atomic<int8_t> dataMode{0}; // Offset 33 - Data mode setting
        std::atomic<uint8_t> currentRxVfo{0}; // Offset 34 - Current receive VFO (FR command)
        std::atomic<uint8_t> currentTxVfo{0}; // Offset 35 - Current transmit VFO (FT command)
        std::atomic<uint8_t> splitSetting{0}; // Offset 36 - Split setting status (0=off, 1=in-progress)
        std::atomic<bool> split{false}; // Offset 37 - Split operation status
        std::atomic<bool> isTx{false}; // Offset 38 - Transmit status
        std::atomic<bool> powerOn{false}; // Offset 39 - Radio power state
        std::atomic<bool> powerStateEstablished{false}; // Has PS answer been received from radio?

        // Pending state flags (accessed during command dispatch)
        std::atomic<bool> vfoAFrequencyPending{false}; // Offset 40
        std::atomic<bool> vfoBFrequencyPending{false}; // Offset 41
        std::atomic<bool> modePending{false}; // Offset 42
        std::atomic<bool> splitPending{false}; // Offset 43
        std::atomic<bool> txPending{false}; // Offset 44
        std::atomic<bool> isTuning{false}; // Offset 45 - Currently tuning flag
        std::atomic<bool> radioConnected{false}; // Offset 46 - Physical radio connection status
        uint8_t _padding0{0}; // Offset 47 - Explicit padding for alignment

        std::atomic<uint64_t> vfoAPendingTime{0}; // Offset 48
        std::atomic<uint64_t> vfoBPendingTime{0}; // Offset 56
        // End of Cache Line 0 (64 bytes)

        // === Cache Line 1: Continuation of hot-path state ===
        std::atomic<uint64_t> vfoAPendingValue{0}; // Offset 64
        std::atomic<uint64_t> vfoBPendingValue{0}; // Offset 72
        std::atomic<uint64_t> tuningStopTime{0}; // Offset 80 - When tuning ended (for grace period)
        std::atomic<uint64_t> lastButtonActivityTime{0}; // Offset 96
        std::atomic<uint64_t> lastEncoderActivityTime{0}; // Offset 104
        mutable std::atomic<uint64_t> lastUipsSendTime{0}; // UIPS1 debounce for display activity signaling
        std::atomic<bool> displayAwake{true}; // Display screensaver state (true = awake, false = asleep)
        std::atomic<bool> displayCommunicationEnabled{true}; // Display communication enable/disable (UIDE command)
        std::atomic<uint8_t> displayScreensaverTimeoutMin{15}; // Screensaver timeout in minutes (0 = disabled)
        std::atomic<uint64_t> lastModeUpdate{0}; // Offset 120
        std::atomic<uint64_t> lastSplitUpdate{0}; // Offset 120
        // End of Cache Line 1 (128 bytes)

        // === Cache Line 2: AI modes and RIT/XIT ===
        // Physical radio AI mode as last reported (0, 2 or 4). AI_MODE_UNKNOWN until the
        // radio answers AI; so the first collector enforcement is not a false mismatch.
        // Every consumer tests for 2/4 explicitly, so unknown behaves like AI off.
        static constexpr uint8_t AI_MODE_UNKNOWN = 0xFF;
        std::atomic<uint8_t> aiMode{AI_MODE_UNKNOWN}; // Offset 128

        // Per-CDC independent AI modes (grouped for cache efficiency)
        std::atomic<uint8_t> usbCdc0AiMode{0}; // Offset 129 - USB CDC0 AI mode (0,1,2,4 per Kenwood variants)
        std::atomic<uint8_t> usbCdc1AiMode{0}; // Offset 130 - USB CDC1 AI mode (0,1,2,4 per Kenwood variants)
        std::atomic<uint8_t> tcp0AiMode{0};    // Offset 131 - TCP port 0 AI mode (0,1,2,4 per Kenwood variants)
        std::atomic<uint8_t> tcp1AiMode{0};    // Offset 132 - TCP port 1 AI mode (0,1,2,4 per Kenwood variants)
        std::atomic<uint8_t> displayAiMode{2}; // Offset 133 - Display AI mode (default AI2 for rapid updates)
        std::atomic<bool> ritOn{false}; // Offset 134 - RIT enabled
        std::atomic<bool> xitOn{false}; // Offset 135 - XIT enabled
        std::atomic<bool> keepAlive{false}; // Offset 136 - Keep alive status
        uint8_t _padding1{0}; // Offset 137 - Padding to 8-byte boundary

        // Power-off debounce: timestamp when PS0 was requested locally
        // Used to ignore PS1 responses during radio power-down sequence (~2s window)
        std::atomic<uint64_t> powerOffRequestTime{0};

        // AI coordination control
        std::atomic<uint64_t> lastAiCoordinationTime{0}; // Timestamp of last AI coordination (for debouncing)
        std::atomic<bool> macroInProgress{false}; // Flag indicating macro execution in progress

        // TX control and offset values (continuation of Cache Line 2)
        std::atomic<int> txOwner{-1}; // Offset 136 - CommandSource that owns TX (-1 = none)
        std::atomic<int> ifShiftValue{0}; // IF shift value
        std::atomic<int32_t> ritXitOffset{0}; // RIT/XIT offset in Hz
        uint32_t _padding2{0}; // Padding
        std::atomic<uint64_t> txActivationTime{0}; // When TX was activated (microseconds)
        mutable RtosMutex txMutex; // Mutex for TX state changes
        std::atomic<int> controlLeaseOwner{-1}; // Control lease owner (-1 = none)
        std::atomic<uint64_t> controlLeaseExpiry{0}; // Control lease expiry time
        std::atomic<int> controlLeasePriority{-1}; // Priority of current lease owner
        mutable RtosMutex controlLeaseMutex; // Mutex for lease arbitration

        // === SHARED STATE: Accessed from multiple tasks (Button/Encoder/Macro/Dispatch) ===
        // These fields are atomic to prevent data races and torn reads: command handlers
        // write them under the dispatch mutex, while ButtonHandler/EncoderHandler/
        // MultiEncoderHandler/RadioManager UI paths read and write them outside it.
        // All are <=4-byte scalars, so atomic access is lock-free and free on Xtensa.

        // Band and antenna state (accessed by ButtonHandler, EncoderHandler, MacroManager)
        std::atomic<int> bandNumber{0}; // Current band number (0-10); shared source of truth for band up/down buttons
        std::atomic<uint8_t> mainAntenna{0}; // Main antenna (0=ANT1, 1=ANT2)
        std::atomic<bool> transverter{false}; // Transverter mode
        std::atomic<bool> transverterOffsetEnabled{false}; // Controls whether to translate FA/FB/IF for display/USB using XO offset
        std::atomic<bool> transverterOffsetPlus{true}; // Transverter offset direction (true=plus, false=minus)
        std::atomic<uint64_t> transverterOffsetHz{0}; // Transverter offset frequency in Hz

        // Transverter-related menu settings (accessed by MacroManager for state comparison)
        std::atomic<int> drvConnectorMode{0}; // EX085: DRV connector output function (0=DRO, 1=ANT)
        std::atomic<int> hfLinearAmpControl{0}; // EX059: HF linear amplifier control (should be 3 for transverter)
        std::atomic<int> vhfLinearAmpControl{0}; // EX060: 50 MHz linear amplifier control (should be 3 for transverter)
        std::atomic<bool> rxAnt{false}; // RX antenna setting
        std::atomic<bool> drvOut{false}; // Drive output setting
        std::atomic<bool> attenuator{false}; // Attenuator on/off
        std::atomic<bool> rxAtIn{false}; // RX ATU in/thru
        std::atomic<bool> txAtIn{false}; // TX ATU in/thru
        std::atomic<bool> atTuning{false}; // ATU tuning active
        // ARCI extension: bands with an explicitly configured ATU state and the
        // corresponding IN bits. Bit positions follow bandNumber (0=1.8 MHz,
        // ... 9=50 MHz, 10=general coverage).
        std::atomic<uint16_t> tunerConfiguredBands{0};
        std::atomic<uint16_t> tunerEnabledBands{0};

        // Memory and channel (atomic for thread safety)
        std::atomic<uint16_t> memoryChannel{0}; // Current memory channel
        std::atomic<uint8_t> scanStatus{0}; // Scan status

        // Audio and RF settings (accessed during gain adjustments)
        std::atomic<int> afGain{0}; // AF gain level
        std::atomic<int> rfGain{0}; // RF gain level
        std::atomic<bool> isAdjustingRfGain{false}; // Currently adjusting RF gain via potentiometer
        std::atomic<bool> isAdjustingAfGain{false}; // Currently adjusting AF gain via potentiometer
        std::atomic<uint64_t> rfGainAdjustTime{0}; // When RF gain adjustment started
        std::atomic<uint64_t> afGainAdjustTime{0}; // When AF gain adjustment started

        // Other audio/processing settings (shared: written under dispatch, read/written by UI paths)
        std::atomic<int> sideTone{0}; // Side tone setting
        std::atomic<int> processor{0}; // Processor setting
        std::atomic<int> dataFilter{0}; // Data filter setting
        std::atomic<int> microphoneGain{0}; // Microphone gain
        std::atomic<int> txMonitorLevel{0}; // TX Monitor level
        std::atomic<int> voxGain{0}; // VOX gain level
        std::atomic<int> speechProcessorInLevel{0}; // Speech Processor input level
        std::atomic<int> speechProcessorOutLevel{0}; // Speech Processor output level

        // Tone and squelch settings
        std::atomic<uint8_t> toneStatus{0}; // Tone status
        std::atomic<uint8_t> toneFrequency{0}; // Tone frequency
        std::atomic<int8_t> beatCancelMode{0}; // Beat Cancel mode (0=OFF, 1=BC1, 2=BC2)
        std::atomic<int> manualNotchFrequency{0}; // Manual notch frequency
        std::atomic<int> toneState{0}; // Tone state

        // Flags (atomic for cross-task access)
        std::atomic<bool> busy{false}; // Busy status
        std::atomic<bool> cwTune{false}; // CW Tune status
        std::atomic<bool> morseDecoder{false}; // Morse code decoder status
        std::atomic<bool> fineTune{false}; // Fine Tune status
        std::atomic<bool> filterCutSelectHighNotLow{true}; // Toggle for filter cut adjustment (true=high cut, false=low cut)
        std::atomic<bool> panelLock{false}; // Panel lock status (accessed by ButtonHandler)
        std::atomic<bool> preAmplifier{false}; // Pre-amplifier
        std::atomic<bool> tfSet{false}; // TF-Set status
        std::atomic<bool> voxEnabled{false}; // VOX enabled status
        std::atomic<bool> quickMemoryEnabled{false}; // Quick memory enabled
        std::atomic<uint8_t> quickMemoryChannel{0}; // Quick memory channel 0-9

        // Various settings (atomic: written under dispatch, read/written by Button/Encoder/UI paths)
        std::atomic<int> morseDecoderThreshold{0}; // Morse code decoder threshold
        std::atomic<int> carrierLevel{0}; // Carrier level
        std::atomic<int> voxDelay{0}; // VOX delay in ms (VD)
        std::atomic<int> ifFilter{0}; // IF Filter
        // Auto IF-filter follow on split+CW (UIFF). UI-synced with the display, session-only:
        // deliberately NOT NVS-persisted here (the display owns persistence), so it resets to
        // false on boot. Drives RadioManager::applyAutoFilterPolicy().
        std::atomic<bool> autoFilterBSplitCw{false};
        std::atomic<int> dspFilterBandwidth{0}; // DSP filter bandwidth (FW command for CW/FSK/FM)
        std::atomic<int> fmNarrowMode{0}; // FM narrow mode (0=Normal, 1=Narrow)
        std::atomic<int> agcMode{0}; // AGC mode (0=OFF, 1=Slow, 2=Fast, 3=Restore)
        std::atomic<int> previousAgcMode{2}; // Previous non-OFF AGC mode for GC3 restore (default: Fast)
        std::atomic<int> agcTimeConstant{0}; // AGC time constant
        std::atomic<int> keyingSpeed{0}; // Keying speed
        std::atomic<int> vgs1Target{0}; // VGS-1 target
        std::atomic<int> vgs1Status{0}; // VGS-1 status
        std::atomic<int> vgs1Time{0}; // VGS-1 time
        std::atomic<int> noiseBlanker{0}; // Noise Blanker
        std::atomic<int> noiseBlankerLevel{0}; // Noise Blanker level
        std::atomic<int> noiseReductionMode{0}; // Noise Reduction mode (0=OFF, 1=NR1, 2=NR2)
        std::atomic<int> nr1Level{5};           // NR1 level (1-10, default 5)
        std::atomic<int> nr2Speed{5};           // NR2 SPAC speed (0-9, default 5 = 12ms)
        std::atomic<int> notchFilterMode{0}; // Notch Filter mode
        std::atomic<int> notchFilterBandwidth{0}; // Notch Filter bandwidth
        std::atomic<int> playbackChannel{0}; // Playback channel
        std::array<int, 3> playbackQueue{}; // Playback queue (dispatch-only; array, not thread-critical)
        std::atomic<int> transmitPower{5}; // Transmit power (default 5W, minimum legal value)
        uint64_t autoModeFrequency{0}; // Auto mode frequency (dispatch-only scratch, not shared)
        std::atomic<int> meterFunction{1}; // Meter function (1=SWR, 2=COMP, 3=ALC)
        std::atomic<int> meterSmRaw{0}; // S-meter reading from SM command (0-30, or 0000-9999 raw format)
        std::atomic<int> meterSwr{0}; // SWR meter value
        std::atomic<int> meterComp{0}; // COMP meter value
        std::atomic<int> meterAlc{0}; // ALC meter value
        std::atomic<int> cwBreakInDelay{0}; // CW break-in delay
        std::atomic<int> receiveHighCut{0}; // Receive high-cut
        std::atomic<int> receiveLowCut{0}; // Receive low-cut
        std::atomic<int> txTunePower{0}; // TX Tune power
        std::atomic<int> menuBank{0}; // Menu bank (0=A, 1=B)
        std::atomic<int> modeKey{0}; // Mode key
        std::atomic<int> visualScanStatus{0}; // Visual Scan status (0=OFF, 1=ON, 2=Pause)

        std::array<char, 16> firmwareVersion{}; // Firmware version (fixed-size, e.g., "1.09")

        // Auto Mode channels (large array - keep at end)
        std::array<AutoModeChannel, 32> autoModeChannels;

        // Pending tracking for read-only commands (pack bools together)
        std::atomic<bool> meterPending{false}; // Meter pending
        std::atomic<bool> transmitInfoPending{false}; // Transmit info pending
        std::atomic<bool> idPending{false}; // ID command
        std::atomic<bool> fvPending{false}; // FV firmware version
        std::atomic<bool> ifPending{false}; // IF information function
        std::atomic<bool> mrPending{false}; // MR memory read
        std::atomic<bool> riPending{false}; // RI receive info
        std::atomic<bool> tyPending{false}; // TY radio type
        std::atomic<bool> tcPending{false}; // TC transceiver control
        std::atomic<bool> mePending{false}; // ME message status
        std::atomic<bool> aiPending{false}; // AI auto information mode
        std::atomic<bool> usbIdSent{false}; // Sent ID020; to USB after wakeup
        std::atomic<bool> needsImmediatePoll{false}; // Flag to trigger immediate polling

        // Generic command timestamp cache for TTL-based query optimization
        mutable CommandTimestamps commandCache;

        // USB query tracking for CAT protocol compliance
        mutable SentQueryTracker queryTracker;

        // Interface forwarding state (keep atomics for thread safety)
        struct InterfaceForwardState
        {
            std::atomic<uint64_t> lastFAMessage{0};
            std::atomic<uint64_t> lastFBMessage{0};
            std::atomic<uint64_t> lastIFMessage{0};
            std::atomic<int> lastSMValue{0};
            std::atomic<uint64_t> lastSMTime{0};
            std::atomic<uint64_t> lastForwardTime{0};
            std::atomic<bool> lastForwardedWasSM{false};
            // RM meter deduplication: track last value per meter type (1=SWR, 2=COMP, 3=ALC)
            std::atomic<int> lastRM1Value{-1}; // SWR
            std::atomic<int> lastRM2Value{-1}; // COMP/PWR
            std::atomic<int> lastRM3Value{-1}; // ALC

            // Lightweight per-interface query tracking for AI0 isolation.
            // Only queries from THIS interface are recorded here, so AI0 mode
            // can distinguish "I queried IF" from "the display queried IF".
            // Uses a compact 16-slot table (~160 bytes) instead of the full
            // CommandTimestampTracker (~18 KB) to stay within ESP32-S3 memory limits.
            // Slots are found by a linear scan over all SLOTS entries rather than
            // direct cmdHash(cmd) % SLOTS indexing: two prefixes can share the low
            // 4 bits of that hash (e.g. "VD" and "MD" both land on the same slot),
            // and direct indexing let one overwrite the other's pending query.
            // SLOTS is small (16), so the scan cost is trivial.
            struct LightQueryTracker {
                static constexpr size_t SLOTS = 16;
                static constexpr uint64_t TTL_US = 5000000; // 5 seconds
                struct Entry {
                    std::atomic<uint16_t> hash{0};
                    std::atomic<uint64_t> timestamp{0}; // 0 == empty/consumed
                };
                std::array<Entry, SLOTS> entries{};

                static uint16_t cmdHash(std::string_view cmd) {
                    if (cmd.size() < 2) return 0;
                    return (static_cast<uint16_t>(static_cast<unsigned char>(cmd[0])) << 8)
                         | static_cast<uint16_t>(static_cast<unsigned char>(cmd[1]));
                }

                // Refreshes an existing entry for this hash if one exists; else
                // claims the first empty or expired slot; else, if the table is
                // fully saturated with live entries, overwrites the globally
                // oldest one so a burst of distinct queries can't wedge the
                // tracker (bounded, no allocation, no logging dependency).
                void recordQuery(std::string_view cmd, uint64_t time) {
                    const uint16_t h = cmdHash(cmd);
                    int freeIdx = -1;
                    size_t oldestIdx = 0;
                    uint64_t oldestTime = 0;
                    for (size_t i = 0; i < SLOTS; ++i) {
                        auto &e = entries[i];
                        const uint16_t eh = e.hash.load(std::memory_order_relaxed);
                        const uint64_t et = e.timestamp.load(std::memory_order_relaxed);
                        if (eh == h && et > 0) {
                            e.timestamp.store(time, std::memory_order_relaxed);
                            return; // refreshed the existing entry for this prefix
                        }
                        if (freeIdx < 0 && (et == 0 || (time - et) >= TTL_US)) {
                            freeIdx = static_cast<int>(i);
                        }
                        if (i == 0 || et < oldestTime) {
                            oldestTime = et;
                            oldestIdx = i;
                        }
                    }
                    const size_t idx = freeIdx >= 0 ? static_cast<size_t>(freeIdx) : oldestIdx;
                    entries[idx].hash.store(h, std::memory_order_relaxed);
                    entries[idx].timestamp.store(time, std::memory_order_relaxed);
                }
                bool wasRecentlyQueried(std::string_view cmd, uint64_t now) const {
                    const uint16_t h = cmdHash(cmd);
                    for (const auto &e : entries) {
                        const uint16_t eh = e.hash.load(std::memory_order_relaxed);
                        const uint64_t et = e.timestamp.load(std::memory_order_relaxed);
                        if (eh == h && et > 0 && (now - et) < TTL_US) {
                            return true;
                        }
                    }
                    return false;
                }
                void invalidate(std::string_view cmd) {
                    const uint16_t h = cmdHash(cmd);
                    for (auto &e : entries) {
                        if (e.hash.load(std::memory_order_relaxed) == h) {
                            e.timestamp.store(0, std::memory_order_relaxed);
                        }
                    }
                }
            };
            mutable LightQueryTracker localQueryTracker;
        };

        mutable InterfaceForwardState usb0ForwardState;
        mutable InterfaceForwardState usb1ForwardState;
        mutable InterfaceForwardState tcp0ForwardState;
        mutable InterfaceForwardState tcp1ForwardState;
        mutable InterfaceForwardState displayForwardState;

        InterfaceForwardState &accessForwardState(CommandSource sink) const;

        // UI state for panel-display overlay interactions (power slider, etc.)
        mutable UIState uiState;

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
         * @brief Get a snapshot of current VFO A frequency with pending status
         */
        struct FrequencyState
        {
            uint64_t frequency;
            bool isPending;
            uint64_t lastUpdate;
        };

        FrequencyState getVfoAState() const
        {
            // Use relaxed ordering - these are independent reads for display purposes
            return {vfoAFrequency.load(std::memory_order_relaxed),
                    vfoAFrequencyPending.load(std::memory_order_relaxed),
                    lastVfoAUpdate.load(std::memory_order_relaxed)};
        }

        FrequencyState getVfoBState() const
        {
            // Use relaxed ordering - these are independent reads for display purposes
            return {vfoBFrequency.load(std::memory_order_relaxed),
                    vfoBFrequencyPending.load(std::memory_order_relaxed),
                    lastVfoBUpdate.load(std::memory_order_relaxed)};
        }

        /**
         * @brief Check if radio is in split mode based on VFO selection
         * @return true if RX and TX VFOs are different (split mode)
         */
        bool isInSplitMode() const {
            return currentRxVfo.load(std::memory_order_relaxed) != currentTxVfo.load(std::memory_order_relaxed);
        }

        /**
         * @brief Get the current active VFO for receive
         * @return 0 for VFO A, 1 for VFO B
         */
        uint8_t getCurrentRxVfo() const { return currentRxVfo.load(std::memory_order_relaxed); }

        /**
         * @brief Get the current active VFO for transmit
         * @return 0 for VFO A, 1 for VFO B
         */
        uint8_t getCurrentTxVfo() const { return currentTxVfo.load(std::memory_order_relaxed); }

        /**
         * @brief Get the frequency of the currently active receive VFO
         * @return Current RX frequency in Hz
         */
        uint64_t getCurrentRxFrequency() const
        {
            return getCurrentRxVfo() == 0 ? vfoAFrequency.load(std::memory_order_relaxed)
                                          : vfoBFrequency.load(std::memory_order_relaxed);
        }

        /**
         * @brief Get the frequency of the currently active transmit VFO
         * @return Current TX frequency in Hz
         */
        uint64_t getCurrentTxFrequency() const
        {
            return getCurrentTxVfo() == 0 ? vfoAFrequency.load(std::memory_order_relaxed)
                                          : vfoBFrequency.load(std::memory_order_relaxed);
        }

        /**
         * @brief Check if there was recent button activity within the specified time window
         * @param currentTime Current timestamp in microseconds
         * @param timeoutUs Timeout window in microseconds
         * @return true if button was pressed within the timeout window
         */
        bool hasRecentButtonActivity(const uint64_t currentTime, const uint64_t timeoutUs) const
        {
            const uint64_t lastActivity = lastButtonActivityTime.load(std::memory_order_relaxed);
            return lastActivity > 0 && (currentTime - lastActivity) < timeoutUs;
        }

        /**
         * @brief Check if there was recent encoder activity within the specified time window
         * @param currentTime Current timestamp in microseconds
         * @param timeoutUs Timeout window in microseconds
         * @return true if encoder was turned within the timeout window
         */
        bool hasRecentEncoderActivity(const uint64_t currentTime, const uint64_t timeoutUs) const
        {
            const uint64_t lastActivity = lastEncoderActivityTime.load(std::memory_order_relaxed);
            return lastActivity > 0 && (currentTime - lastActivity) < timeoutUs;
        }

        /**
         * @brief Check if there was any recent user activity (button or encoder)
         * @param currentTime Current timestamp in microseconds
         * @param timeoutUs Timeout window in microseconds
         * @return true if any user activity occurred within the timeout window
         */
        bool hasRecentUserActivity(const uint64_t currentTime, const uint64_t timeoutUs) const
        {
            return hasRecentButtonActivity(currentTime, timeoutUs) || hasRecentEncoderActivity(currentTime, timeoutUs);
        }

        /**
         * @brief TX ownership management methods for mutual exclusion
         */

        // TX timeout in microseconds (30 seconds)
        static constexpr uint64_t TX_TIMEOUT_US = 30 * 1000 * 1000;

        /**
         * @brief Try to acquire TX ownership
         * @param source CommandSource requesting TX
         * @param currentTime Current timestamp in microseconds
         * @return true if TX was acquired successfully
         */
        bool tryAcquireTx(CommandSource source, uint64_t currentTime);

        /**
         * @brief Release TX ownership
         * @param source CommandSource releasing TX
         * @param currentTime Current timestamp in microseconds
         * @return true if TX was released successfully
         */
        bool releaseTx(CommandSource source, uint64_t currentTime);

        /**
         * @brief Force release TX (for timeouts or disconnects)
         * @param currentTime Current timestamp in microseconds
         * @return true if TX was released
         */
        bool forceReleaseTx(uint64_t currentTime);

        /**
         * @brief Check if TX has timed out
         * @param currentTime Current timestamp in microseconds
         * @return true if TX should be released due to timeout
         */
        bool isTxTimedOut(uint64_t currentTime) const
        {
            if (!isTx.load(std::memory_order_relaxed))
                return false;
            uint64_t activationTime = txActivationTime.load(std::memory_order_relaxed);
            return activationTime > 0 && (currentTime - activationTime) > TX_TIMEOUT_US;
        }

        /**
         * @brief Get current TX owner
         * @return CommandSource that owns TX, or -1 if none
         */
        int getTxOwner() const { return txOwner.load(std::memory_order_relaxed); }

        // Control lease constants and helpers
        // Short lease: during an active encoder turn it is refreshed every ~15 ms (live update)
        // with the final update within 50 ms of the last edge, so 250 ms never expires mid-gesture.
        // Gesture-end now releases the lease explicitly (EncoderHandler); this is the safety-net
        // ceiling if a release is ever missed. Do not go below ~120 ms. Was 1.5 s.
        static constexpr uint64_t CONTROL_LEASE_DURATION_US = 250000ULL; // 250 ms default lease window

        bool tryAcquireControlLease(CommandSource source, int priority, uint64_t currentTime, uint64_t leaseDurationUs);
        bool refreshControlLease(CommandSource source, uint64_t currentTime, uint64_t leaseDurationUs);
        void releaseControlLease(CommandSource source);
        void forceReleaseControlLease();
        bool isControlLeaseActive(CommandSource source, uint64_t currentTime) const;
        int getControlLeaseOwner() const { return controlLeaseOwner.load(); }
    };

} // namespace radio
