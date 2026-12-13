#pragma once

#include <array>
#include <atomic>
#include <initializer_list>
#include <memory>
#include <optional>
#include <string_view>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "rtos_mutex.h"
#include "CATHandler.h"
#include "CommandDispatcher.h"
#include "RadioState.h"
#include "ISerialChannel.h"
#include "PacedRadioChannel.h"
#include "RadioTxScheduler.h"
#include "PowerSession.h"
#include "BandTunerPolicy.h"
#include "TxSafetyMonitor.h"
#include "QueryOriginRouter.h"

class NvsManager;

namespace tcp_cat_bridge
{
    class TcpCatBridge;
}

namespace radio
{

    // Forward declarations
    class CommandDispatcher;
    class RadioMacroManager;

    // Power state enum (moved from Cat)
    enum PowerState
    {
        Off = 0,
        On = 1
    };

    // Outcome of a CAT dispatch attempt. Distinguishes a genuine "handler declined"
    // (Unhandled) from a dropped command due to dispatch-lock contention (LockTimeout),
    // which callers previously could not tell apart via the bool dispatchMessage() API.
    enum class DispatchOutcome
    {
        Handled,     // A handler consumed the command
        Unhandled,   // Parsed but no handler claimed it (forwarding may apply)
        LockTimeout  // Could not acquire dispatchMutex_ within the timeout; not processed
    };

    // Targets for atomic button toggles (M3): the read-current-and-invert is
    // resolved under dispatchMutex_ so a concurrent CAT set cannot make the press
    // a no-op or flip the wrong direction.
    enum class ToggleTarget
    {
        Processor,   // PR
        Attenuator,  // RA
        Preamp,      // PA
        Rit,         // RT
        Xit,         // XT
        Vox,         // VX
        TxAtu,       // AC (TX-AT in/thru; RX-AT cannot be set)
    };

    // Targets for atomic multi-state button cycles (M3 follow-up): read-current-and-
    // advance is resolved under dispatchMutex_, same guarantee as ToggleTarget but for
    // settings that step through >2 states instead of flipping a boolean.
    enum class CycleTarget
    {
        NoiseReduction,      // NR: OFF -> NR1 -> NR2 -> OFF        (state_.noiseReductionMode)
        NoiseBlanker,        // NB: OFF -> NB1 -> NB2 -> NB3 -> OFF (state_.noiseBlanker)
        NoiseBlankerActive,  // NB: NB1 -> NB2 -> NB3 -> NB1 (skip OFF; used while the NB level popup is open)
    };

    /**
     * @brief Central manager for all radio state and command processing
     *
     * - Maintains the single authoritative RadioState
     * - Processes events from both local (USB) and remote (radio) sources
     * - Prevents feedback loops by tracking command sources
     * - Provides immediate responses to local queries from cached state
     * - Manages synchronization with the physical radio
     */
    class RadioManager
    {
    public:
        /**
         * @brief Constructor
         * @param radioSerial Reference to radio serial handler
         * @param usbSerial Reference to USB serial handler
         */
        RadioManager(ISerialChannel &radioSerial, ISerialChannel &usbSerial);
        ~RadioManager();

        // Non-copyable, non-movable for safety
        RadioManager(const RadioManager &) = delete;
        RadioManager &operator=(const RadioManager &) = delete;
        RadioManager(RadioManager &&) = delete;
        RadioManager &operator=(RadioManager &&) = delete;

        /**
         * @brief Get read-only access to the radio state
         */
        const RadioState &getState() const { return state_; }

        /**
         * @brief Get read-write access to the radio state
         */
        RadioState &getState() { return state_; }

        /**
         * @brief Clear the command cache timestamps
         * Used primarily for testing to ensure clean cache state
         */
        void clearCommandCache() const { state_.commandCache.clear(); }

        /**
         * @brief Check if radio appears to be connected and responding
         */
        bool isRadioConnected() const { return state_.radioConnected.load(); }

        /**
         * @brief Manually mark radio as connected/disconnected
         */
        void setRadioConnected(const bool connected) { state_.radioConnected.store(connected); }

        /**
         * @brief Get statistics about command processing
         */
        // Plain snapshot returned by value. Live counters are the atomics below;
        // read/set split is surfaced separately via the CAT parser statistics, and no
        // feedback-loop detector exists, so those fields were removed rather than left
        // reading permanent zeros.
        struct Statistics
        {
            uint32_t totalCommandsProcessed{0};
            uint32_t localCommandsProcessed{0};
            uint32_t remoteCommandsProcessed{0};
        };

        Statistics getStatistics() const
        {
            return Statistics{
                totalCommandsProcessed_.load(std::memory_order_relaxed),
                localCommandsProcessed_.load(std::memory_order_relaxed),
                remoteCommandsProcessed_.load(std::memory_order_relaxed)};
        }
        void resetStatistics()
        {
            totalCommandsProcessed_.store(0, std::memory_order_relaxed);
            localCommandsProcessed_.store(0, std::memory_order_relaxed);
            remoteCommandsProcessed_.store(0, std::memory_order_relaxed);
        }

        // Business logic methods moved from Cat facade

        /**
         * @brief Static initialization method (for compatibility)
         */
        static esp_err_t init();

        /**
         * @brief Start FreeRTOS tasks (TX timeout monitor, keepalive)
         *
         * MUST be called after constructor and FreeRTOS scheduler is running.
         * Separated from constructor to avoid init-order hazards.
         *
         * @return ESP_OK on success, ESP_FAIL if tasks cannot be created
         */
        esp_err_t startTasks();

        // === POWER SESSION (PowerSession) ===

        // Target of the boot-sync EX menu save and the deferred ATU band save.
        void setNvsManager(NvsManager *nvsManager)
        {
            powerSession_.setNvsManager(nvsManager);
            bandTuner_.setNvsManager(nvsManager);
        }

        // A local PS set, after updatePowerState. interfaceTurnedOn: it changed the
        // interface from off to on. Arms the boot sync for the radio's PS1 answer (R14).
        void onLocalPowerSet(const bool powerOn, const bool interfaceTurnedOn)
        {
            powerSession_.onLocalPowerSet(powerOn, interfaceTurnedOn);
        }

        // The radio answered PS1 (past the power-off debounce). Starts the boot sync when
        // the answer turned the interface on or confirms a local power-on. True then.
        bool onRadioPowerOn(const bool interfaceTurnedOn) { return powerSession_.onRadioPowerOn(interfaceTurnedOn); }

        // PowerSession::syncTransverterMenuSettings. Never call under the dispatch lock.
        bool syncTransverterMenuSettings() const { return powerSession_.syncTransverterMenuSettings(); }

        // PowerSession::sendPowerOffAsync: PS0; x3, paced, off the dispatch lock.
        void sendPowerOffToRadioAsync() const { powerSession_.sendPowerOffAsync(); }

        // === BAND AND ATU POLICY (BandTunerPolicy) ===

        void updateBandFromVfoA() { bandTuner_.updateBandFromVfoA(); }
        void decodeBandFromFreq(const uint64_t frequencyHz) { bandTuner_.decodeBandFromFreq(frequencyHz); }

        // Records the current receive band's ATU IN/THRU preference; the NVS save is
        // deferred to NvsManager's worker (never on the dispatch path).
        void setCurrentBandTunerEnabled(const bool enabled) { bandTuner_.setCurrentBandTunerEnabled(enabled); }

        // Applies the current receive band's ATU policy. No-op while powered off; the
        // boot sync applies it on power-on.
        void applyCurrentBandTunerSetting() { bandTuner_.applyCurrentBandTunerSetting(); }

        // === TRANSVERTER FREQUENCY CONVERSION (Centralized - THE authoritative implementation) ===

        /**
         * @brief Check if transverter offset is currently active
         * @return true if transverterOffsetEnabled && transverter && transverterOffsetHz > 0
         */
        bool isTransverterOffsetActive() const;

        /**
         * @brief Convert base (radio) frequency to display frequency
         * @param baseFreq Frequency in Hz as seen by the radio
         * @return Frequency in Hz for display/USB (with transverter offset applied if active)
         *
         * Uses atomic snapshot of transverter state to prevent race conditions.
         * Returns baseFreq unchanged if transverter offset is not active.
         */
        uint64_t baseToDisplayFrequency(uint64_t baseFreq) const;

        /**
         * @brief Convert display frequency to base (radio) frequency
         * @param displayFreq Frequency in Hz from display/USB
         * @return Frequency in Hz for the radio (with transverter offset removed if active)
         *
         * Uses atomic snapshot of transverter state to prevent race conditions.
         * Returns displayFreq unchanged if transverter offset is not active.
         * Handles underflow protection for offset-minus case.
         */
        uint64_t displayToBaseFrequency(uint64_t displayFreq) const;

        /**
         * @brief Refresh display with current VFO frequencies (applying transverter offset)
         *
         * Sends FA and FB commands to display with the appropriate frequency representation.
         * Call this when UIXD toggles to immediately update the display.
         */
        void refreshDisplayFrequencies() const;

        /**
         * @brief Check if a radio response should be forwarded to USB
         * @param response
         * @return true if response should be forwarded to USB
         */
        bool shouldForwardToUSB(const std::string_view &response) const;

        bool shouldForwardToDisplay(const std::string_view &response) const;

        /**
         * @brief Record button activity timestamp (used for tuning debounce)
         */
        void recordButtonActivity();

        /**
         * @brief Record encoder activity timestamp (used for tuning debounce)
         */
        void recordEncoderActivity();

        /**
         * @brief Signal user activity to wake display and verify state
         * Call this from input handler entry points when physical input detected.
         * If display is asleep, sends UIPS1 wake immediately. If awake, sends UIPS; query every 15s to verify state.
         */
        void signalUserActivity();

        /**
         * @brief Update display awake state (called when UIPS response received)
         * @param awake true if display is awake, false if screensaver active
         */
        void setDisplayAwake(bool awake);

        /**
         * @brief Update display screensaver timeout (called when UIPT response received)
         * @param minutes Screensaver timeout in minutes (0 = disabled)
         */
        void setDisplayScreensaverTimeout(uint8_t minutes);

        /**
         * @brief Set callback function to handle power state changes
         * @param callback Function to call when power state changes (powerOn, oldState)
         */
        void setPowerStateChangeCallback(void (*callback)(bool powerOn, bool oldState));

        /**
         * @brief Send direct response to USB (for error responses, etc.)
         * @param response The response string to send
         */
        void sendDirectResponse(std::string_view response) const;

        // Optional display serial for mirroring local SET commands
        void setDisplaySerial(ISerialChannel *display);
        ISerialChannel *getDisplaySerial() const;
        void sendToDisplay(std::string_view frames) const;

        /**
         * @brief Undo the display dedup commit for a frame that failed to reach the display
         *
         * sendToDisplay() calls this itself on a failed send. Exposed publicly so callers
         * that write to displaySerial_ directly (e.g. main.cpp's radio_task, which mirrors
         * radio Answers to the display outside of sendToDisplay) can report the same
         * failure and keep dedup state consistent with what was actually delivered.
         * @param frames The frame that failed to be delivered to the display
         */
        void onDisplayForwardFailed(std::string_view frames) const;

        // Optional TCP CAT bridges for network clients
        void setTcp0Bridge(tcp_cat_bridge::TcpCatBridge *bridge);
        void setTcp1Bridge(tcp_cat_bridge::TcpCatBridge *bridge);

        // Optional macro manager for user-defined macro execution
        void setMacroManager(RadioMacroManager *macroManager) { macroManager_ = macroManager; }
        RadioMacroManager *getMacroManager() const { return macroManager_; }

        // Send frames to a specific local interface (CDC0/CDC1/Display/Panel)
        void sendToSource(CommandSource src, std::string_view frames) const;

        /**
         * @brief Send a raw CAT command directly to the radio (outside dispatcher)
         *
         * This bypasses the CAT parser and should only be used for maintenance tasks
         * that need to align the physical radio with local policy.
         */
        void sendRawRadioCommand(std::string_view command) const;

        /**
         * @brief Request immediate frequency update from radio
         *
         * Invalidates the FA/FB cache entries and sends FA; and FB; queries
         * to the radio to get fresh frequency values. Use after band changes
         * or other operations that modify VFO frequencies.
         */
        void requestFrequencyUpdate();

        // Optional second USB CDC serial (CDC1) for targeted routing
        void setUsbCdc1Serial(ISerialChannel *cdc1) { usbCdc1Serial_ = cdc1; }

        // Frequency access methods for command handlers
        /**
     * @brief Get current VFO A frequency
     * @return Frequency in Hz
         * Hot path: Called frequently during CAT processing
         */
        uint64_t getVfoAFrequency() const __attribute__((hot))
        {
            return state_.vfoAFrequency.load(std::memory_order_relaxed);
        }

        /**
         * @brief Get current VFO B frequency
         * @return Frequency in Hz
         * Hot path: Called frequently during CAT processing
         */
        uint64_t getVfoBFrequency() const __attribute__((hot))
        {
            return state_.vfoBFrequency.load(std::memory_order_relaxed);
        }

        /**
         * @brief Update VFO A frequency
         * @param frequency New frequency in Hz
         * @return true if frequency was changed
         */
        bool updateVfoAFrequency(uint64_t frequency);

        /**
         * @brief Update VFO B frequency
         * @param frequency New frequency in Hz
         * @return true if frequency was changed
         */
        bool updateVfoBFrequency(uint64_t frequency);


        // Mode access methods for command handlers
        /**
         * @brief Get current operating mode
         * @return Mode value (1-9 for TS-590SG)
         */
        int getCurrentMode() const { return state_.mode.load(); }

        /**
         * @brief Get current data mode status
         * @return Data mode (0=off, 1=on)
         */
        int getDataMode() const { return state_.dataMode.load(); }

        /**
         * @brief Update operating mode
         * @param mode New mode value
         * @return true if mode was changed
         */
        bool updateMode(int mode);

        /**
         * @brief Update data mode
         * @param dataMode New data mode (0=off, 1=on)
         * @return true if data mode was changed
         */
        bool updateDataMode(int dataMode);

        // VFO selection methods for command handlers
        /**
         * @brief Get current RX VFO
         * @return RX VFO selection (0=VFO A, 1=VFO B, 2=Memory)
         */
        int getRxVfo() const { return state_.currentRxVfo.load(); }

        /**
         * @brief Get current TX VFO
         * @return TX VFO selection (0=VFO A, 1=VFO B, 2=Memory)
         */
        int getTxVfo() const { return state_.currentTxVfo.load(); }

        /**
         * @brief Update RX VFO selection
         * @param vfo New RX VFO selection (0=VFO A, 1=VFO B, 2=Memory)
         * @return true if VFO selection was changed
         */
        bool updateRxVfo(int vfo);

        /**
     * @brief Update TX VFO selection
     * @param vfo New TX VFO selection (0=VFO A, 1=VFO B, 2=Memory)

         * * @return true if VFO selection was changed
     */
        bool updateTxVfo(int vfo);

        // Primary control lease helpers for multi-client arbitration
        bool acquirePrimaryControl(CommandSource source);
        void releasePrimaryControl(CommandSource source);
        int currentPrimaryControlOwner() const;
        void forceReleasePrimaryControl();

        // Thread-safe CAT dispatch entry point used by all tasks/macros.
        // Retained for existing callers: returns true only when a handler consumed
        // the command (equivalent to dispatchMessageEx() == DispatchOutcome::Handled).
        bool dispatchMessage(CATHandler &handler, std::string_view message) const;

        // Richer dispatch entry point that distinguishes a lock timeout from an
        // unhandled command, so callers can surface a defined CAT error ("?;") or
        // retry instead of silently dropping the message.
        DispatchOutcome dispatchMessageEx(CATHandler &handler, std::string_view message) const;

        // Atomically toggle a boolean radio setting: reads the current cached value and
        // dispatches the inverted absolute command while holding dispatchMutex_, so the
        // read and dispatch are one critical section (fixes M3 TOCTOU). Returns the
        // dispatch outcome; LockTimeout if the lock could not be acquired in time.
        DispatchOutcome dispatchToggle(CATHandler &handler, ToggleTarget target) const;

        // Atomically advance a multi-state radio setting to its next value: reads the
        // current cached value and dispatches the advanced absolute command while holding
        // dispatchMutex_, so read+dispatch is one critical section (M3). Returns the
        // dispatch outcome; LockTimeout if the lock could not be acquired in time.
        DispatchOutcome dispatchCycleLocked(CATHandler &handler, CycleTarget target) const;

        /**
         * @brief Atomically advance the mutually-exclusive transmit processing mode.
         *
         * The cycle is OFF -> PROC -> DATA -> OFF.  PROC and DATA are never enabled
         * together; transitions that switch between them first disable the active mode.
         */
        DispatchOutcome cycleProcessorDataMode(CATHandler &handler) const;

        // Mode access methods for command handlers
        /**
     * @brief Get current operating mode
     * @return Mode value (1-9 for TS-590SG)
     */
        int getMode() const { return state_.mode.load(); }

        // Split control methods
        /**
         * @brief Check if split is enabled
         * @return true if split is enabled
         */
        bool isSplitEnabled() const { return state_.split.load(); }

        /**
         * @brief Update split enabled state
         * @param enabled New split enabled state
         * @return true if state was changed
         */
        bool updateSplitEnabled(bool enabled);

        /**
         * @brief Apply the auto IF-filter policy (UIFF)
         *
         * When enabled, split is active (RX VFO != TX VFO) and the mode is CW, the IF filter
         * follows the RX VFO: VFO A -> FL1;, VFO B -> FL2;. When any precondition is no longer
         * met the policy simply stops adjusting - it never reverts to a default filter.
         * Called after mode/split/RX-VFO transitions and when the option is switched on.
         */
        void applyAutoFilterPolicy() const;

        // RIT/XIT control methods
        /**
         * @brief Check if RIT is enabled
         * @return true if RIT is enabled
         */
        bool isRitEnabled() const { return state_.ritOn.load(); }

        /**
         * @brief Check if XIT is enabled
         * @return true if XIT is enabled
         */
        bool isXitEnabled() const { return state_.xitOn.load(); }

        /**
         * @brief Update RIT enabled state
         * @param enabled New RIT enabled state
         * @return true if state was changed
         */
        bool updateRitEnabled(bool enabled);

        /**
         * @brief Update XIT enabled state
         * @param enabled New XIT enabled state
         * @return true if state was changed
         */
        bool updateXitEnabled(bool enabled);

        /**
         * @brief Get current RIT offset
         * @return RIT offset in Hz
         */
        int getRitOffset() const { return state_.ritXitOffset.load(); }

        /**
         * @brief Update RIT offset
         * @param offset New RIT offset in Hz
         * @return true if offset was changed
         */
        bool updateRitOffset(int offset);

        /**
         * @brief Update XIT offset (same as RIT offset in TS-590SG)
         * @param offset New XIT offset in Hz
         * @return true if offset was changed
         */
        bool updateXitOffset(int offset);

        /**
         * @brief Update power state
         * @param powerOn New power state (true=on, false=off)
         * @return true if power state was changed
         */
        bool updatePowerState(bool powerOn);

        // Stuck-tuning watchdog decision (TxSafetyMonitor::shouldClearStuckTuning).
        static bool shouldClearStuckTuning(const RadioState &state, const uint64_t nowUs)
        {
            return TxSafetyMonitor::shouldClearStuckTuning(state, nowUs);
        }

        // === CAT HANDLER ACCESS ===

        /**
         * @brief Get access to the local CAT handler (for USB commands)
         */
        CATHandler &getLocalCATHandler() const { return *localHandler_; }

        /**
         * @brief Get access to the remote CAT handler (for radio responses)
         */
        CATHandler &getRemoteCATHandler() const { return *remoteHandler_; }

        /**
         * @brief Get access to the panel CAT handler (for on-device controls)
         */
        CATHandler &getPanelCATHandler() const { return *panelHandler_; }

        /**
         * @brief Get access to the macro CAT handler (for internal macros)
         */
        CATHandler &getMacroCATHandler() const { return *macroHandler_; }

        /**
         * @brief Get access to the command dispatcher
         */
        CommandDispatcher &getCommandDispatcher() { return *commandDispatcher_; }
        const CommandDispatcher &getCommandDispatcher() const { return *commandDispatcher_; }

        // === HIGH-LEVEL CONVENIENCE METHODS ===

        /**
         * @brief Send one or more local CAT frames through the handler
         */
        void sendLocal(const std::string_view frames) const { (void)dispatchMessage(*localHandler_, frames); }
        void sendLocal(std::initializer_list<std::string_view> frames) const;


        /**
         * @brief Enable split mode
         * @param copyVfoBeforeEnable Whether to copy VFO A to B before enabling
         */
        void enableSplit(bool copyVfoBeforeEnable = true) const;

        /**
         * @brief Disable split mode
         */
        void disableSplit() const;

        /**
         * @brief Toggle split mode
         * @param copyVfoBeforeEnable Whether to copy VFO A to B when enabling
         */
        void toggleSplit(bool copyVfoBeforeEnable = true) const;

        /**
         * @brief Set AF gain level
         */
        void setAfGain(int gain) const;

        /**
         * @brief Set RF gain level
         */
        void setRfGain(int gain) const;

        /**
         * @brief Adjust filter width (mode-aware: FW for CW/FSK/FM, SH/SL for SSB/AM)
         * @param delta Positive=wider, negative=narrower
         */
        void setFilterWidth(int delta) const;

        /**
         * @brief Set IF shift value (CW/CW-R only)
         * @param valueHz IF shift in Hz (0-9999)
         */
        void setIfShift(int valueHz);

        /**
         * @brief Reset IF shift to center (0 Hz)
         */
        void resetIfShift() const;

        /**
         * @brief Adjust high cut frequency (SH command)
         * @param delta Positive=increase, negative=decrease
         */
        void setHighCut(int delta) const;

        /**
         * @brief Adjust low cut frequency (SL command)
         * @param delta Positive=increase, negative=decrease
         */
        void setLowCut(int delta) const;

        /**
         * @brief Set data mode (dispatches DA through the local CAT handler; used by tests)
         */
        void setDataMode(int8_t mode) const;

        // === LEGACY ACCESSORS ===

        /**
         * @brief Get power state as on/off flag
         */
        uint8_t getOnOffState() const { return state_.powerOn.load() ? 1 : 0; }

        /**
         * @brief Get power state enum
         */
        PowerState getPowerState() const { return state_.powerOn.load() ? On : Off; }

        /**
         * @brief Get preamp state (used by tests)
         */
        bool getPreamp() const { return state_.preAmplifier; }

        // === UI MODE METHODS (Panel-Display Interaction) ===

        /**
         * @brief Enter UI adjustment mode for a specific control
         * @param control The UI control type to adjust (Power, CarrierLevel, etc.)
         * @param initialValue Starting value for the control
         * @param minValue Minimum allowed value
         * @param maxValue Maximum allowed value
         * @param stepSize Step size for encoder adjustments
         * @param timeoutUs Timeout in microseconds (0 = use default)
         */
        void enterUIMode(UIControl control, int initialValue, int minValue, int maxValue, int stepSize = 1,
                         uint64_t timeoutUs = 0);

        /**
         * @brief Exit UI mode and optionally apply the value
         * @param applyValue If true, send the actual CAT command to the radio
         */
        void exitUIMode(bool applyValue = true);

        /**
         * @brief Check if UI mode is currently active
         */
        bool isUIModeActive() const { return state_.uiState.isActive(); }

        /**
         * @brief Adjust UI value by delta (for encoder turns)
         * @param delta Amount to change (+/- based on encoder direction)
         * @return The new clamped value
         */
        int adjustUIValue(int delta);

        /**
         * @brief Send a UI command to the display (UIPC, UIML, UIMN, etc.)
         * @param command The formatted UI command string
         */
        void sendUICommand(std::string_view command) const;

        /**
         * @brief Check and auto-dismiss UI if timed out
         * Should be called periodically (e.g., from button/encoder poll task)
         */
        void checkUITimeout();

    private:
        // Core components
        RadioState state_;
        ISerialChannel &usbSerial_;
        // ISerialChannel adapter handed to the 4 CATHandlers below in place of the
        // radio serial, so that command handlers calling sendMessage() on "the radio"
        // (BaseCommandHandler::sendToRadio) go through the paced TX queue
        // (sendRadioCommand) instead of writing the UART inline. See PacedRadioChannel.h.
        PacedRadioChannel pacedRadioSerial_;
        // The only writer of the radio UART: paced queue, drainer, FA/FB coalescing, RX
        // barrier, power-off gate, wire attribution record. mutable: the send forwarders
        // are const (they run on the const dispatch path).
        mutable RadioTxScheduler radioTx_;
        // Collaborators (declared after radioTx_ and state_, which they reference).
        BandTunerPolicy bandTuner_;
        // mutable: the const forwarders (syncTransverterMenuSettings,
        // sendPowerOffToRadioAsync) reach it from const callers.
        mutable PowerSession powerSession_;
        TxSafetyMonitor txSafety_;
        // mutable: routeMatchedAnswerWithSource() is const (BaseCommandHandler calls it
        // through a const RadioManager&) but consumes a slot. The router is atomics only.
        mutable QueryOriginRouter queryOrigins_;
        ISerialChannel *displaySerial_ = nullptr; // Optional mirror sink for SET commands
        ISerialChannel *usbCdc1Serial_ = nullptr; // Optional second CDC output (CDC1)
        tcp_cat_bridge::TcpCatBridge *tcp0Bridge_ = nullptr; // Optional TCP port 0 bridge
        tcp_cat_bridge::TcpCatBridge *tcp1Bridge_ = nullptr; // Optional TCP port 1 bridge
        RadioMacroManager *macroManager_ = nullptr; // Optional macro manager for user macros

        // Command processing system (moved from Cat)
        std::unique_ptr<CommandDispatcher> commandDispatcher_;
        std::unique_ptr<CATHandler> localHandler_; // For USB commands
        std::unique_ptr<CATHandler> remoteHandler_; // For radio responses
        std::unique_ptr<CATHandler> panelHandler_; // For on-device panel/button commands (Panel source)
        std::unique_ptr<CATHandler> macroHandler_; // For internal macro commands (Macro source)
        mutable RtosRecursiveMutex dispatchMutex_; // Serializes CAT command dispatch (recursive allows nested macro execution)

        // Test hooks below are protected (not private) so unit tests can reach them via
        // TestRadioManager.
    protected:
        // RadioTxScheduler::sendBackground (see there). Never call under dispatchMutex_.
        bool sendBackgroundRadioCommand(std::string_view command) const { return radioTx_.sendBackground(command); }

        PowerSession &powerSession() { return powerSession_; }
        BandTunerPolicy &bandTunerPolicy() { return bandTuner_; }

    private:
        // Statistics and monitoring. mutable: incremented from the const dispatch path
        // (dispatchMessageEx), which runs on many tasks, so the counters are atomic.
        mutable std::atomic<uint32_t> totalCommandsProcessed_{0};
        mutable std::atomic<uint32_t> localCommandsProcessed_{0};
        mutable std::atomic<uint32_t> remoteCommandsProcessed_{0};

        // Power state change callback
        void (*powerStateChangeCallback_)(bool powerOn, bool oldState) = nullptr;

        // PacedRadioChannel::sendMessage() forwards into sendRadioCommand() so that
        // command handlers writing through it are paced like every other radio TX.
        friend class PacedRadioChannel;

        // RadioTxScheduler::send (see there): true when handed off or suppressed by the
        // power-off gate, false when rejected or dropped on a full queue.
        bool sendRadioCommand(std::string_view command) const { return radioTx_.send(command); }
        bool sendRadioCommand(const char *command) const;

        // Frames dropped on a full radio-TX queue since boot (PacedRadioChannel diagnostics).
        uint32_t radioTxDropCount() const { return radioTx_.dropCount(); }

        // Command system initialization (moved from Cat)
        void initializeCommandHandlers();

        // Utility methods
        static uint64_t getCurrentTimestamp();

        static constexpr const char *TAG = "RadioManager";

        // === Urgent sends, wire record, query→answer pairing ===
    public:
        // Urgent radio send for safety-critical commands (e.g. "RX;" forced by
        // TransmitterCommandHandler::handleRX or the TX watchdog): front of the paced
        // queue, direct write when it is full, and an RX cancels every TX queued before
        // it. True only on real delivery (queued, or written and accepted). See
        // RadioTxScheduler::sendUrgent.
        bool sendUrgentRadioCommand(std::string_view command) const { return radioTx_.sendUrgent(command); }

        // Last frame written to the radio UART and when (wire time, not dispatch time).
        // CommandDispatcher attributes the radio's ?; / E; / O; replies to it.
        LastRadioWrite lastRadioWrite() const { return radioTx_.lastWrite(); }

        // Records the origin of a READ for its 2-char prefix (QueryOriginRouter::note).
        // cacheServed: the client was answered from the cache, so the radio's answer
        // is claimed but not sent to it again (suppresses AI forwarding duplicates).
        void noteQueryOrigin(const std::string_view prefix, const CommandSource src, const uint64_t nowUs,
                             const bool cacheServed = false)
        {
            queryOrigins_.note(prefix, src, nowUs, cacheServed);
        }

        // Routes a radio Answer to the interface that sent the matching READ
        // (QueryOriginRouter::consume: one answer per pending query). Returns that
        // source, or std::nullopt when no fresh origin exists.
        std::optional<CommandSource> routeMatchedAnswerWithSource(std::string_view prefix, std::string_view response,
                                                                  uint64_t nowUs) const;
    };

} // namespace radio
