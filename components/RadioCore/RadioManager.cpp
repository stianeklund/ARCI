#include "include/RadioManager.h"
#include <algorithm>
#include <cinttypes>
#include <cstdint>
#include <memory>
#include <string>
#include "NvsManager.h"
#include "ExtendedCommandHandler.h"
#include "RadioCommand.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "include/ForwardingPolicy.h"
#include "FrequencyFormatter.h"
#include "TcpCatBridge.h"

#include "AntennaCommandHandler.h"
#include "AudioEqualizerCommandHandler.h"
#include "BaseCommandHandler.h"
#include "CwCommandHandler.h"
#include "FrequencyVfoCommandHandler.h"
#include "GainLevelCommandHandler.h"
#include "InterfaceSystemCommandHandler.h"
#include "MemoryCommandHandler.h"
#include "MenuConfigCommandHandler.h"
#include "ModeCommandHandler.h"
#include "MXCommandHandler.h"
#include "ReceiverProcessingCommandHandler.h"
#include "ScanCommandHandler.h"
#include "StatusInfoCommandHandler.h"
#include "ToneSquelchCommandHandler.h"
#include "TransmitterCommandHandler.h"
#include "UICommandHandler.h"
#include "VisualScanCommandHandler.h"
#include "VoiceMessageCommandHandler.h"
#include "include/CommandDispatcher.h"
#include "MacroStorage.h"

namespace radio
{
    namespace
    {
        constexpr uint64_t SLOW_COMMAND_WARN_THRESHOLD_US = 10000; // warn only when handler exceeds 10 ms (serial I/O latency)
        constexpr uint64_t MUTEX_CONTENTION_WARN_THRESHOLD_US = 5000; // log contention only when wait > 5 ms
        constexpr uint64_t MIN_FREQUENCY = 30000; // 30 kHz minimum valid frequency
    } // namespace

    namespace
    {
        constexpr int controlPriority(const CommandSource source)
        {
            switch (source)
            {
            case CommandSource::Remote:
                return 5;
            case CommandSource::Panel:
                return 4;
            case CommandSource::UsbCdc0:
            case CommandSource::Tcp0:
                return 3;
            case CommandSource::UsbCdc1:
            case CommandSource::Tcp1:
                return 2;
            case CommandSource::Display:
                return 1;
            case CommandSource::Macro:
                return 0;
            default:
                return 0;
            }
        }
    } // namespace

    RadioManager::RadioManager(ISerialChannel &radioSerial, ISerialChannel &usbSerial) :
        usbSerial_(usbSerial), pacedRadioSerial_(*this, radioSerial), radioTx_(radioSerial, state_),
        bandTuner_(state_, radioTx_), powerSession_(state_, radioTx_, bandTuner_), txSafety_(*this, radioTx_),
        displaySink_(state_), panelUi_(*this, state_, displaySink_)
    {
        commandDispatcher_ = std::make_unique<CommandDispatcher>();

        ESP_LOGD(RadioManager::TAG, "Initializing command handlers...");
        initializeCommandHandlers();

        // Handlers are given pacedRadioSerial_ (not radioSerial_ directly) so that any
        // handler calling sendToRadio()/sendMessage() on "the radio" is routed through
        // the paced TX queue (see PacedRadioChannel.h) instead of writing the UART inline.
        ESP_LOGV(RadioManager::TAG, "Creating local CATHandler...");
        localHandler_ = std::make_unique<CATHandler>(*commandDispatcher_, *this, pacedRadioSerial_, usbSerial_,
                                                      CommandSource::UsbCdc0);
        ESP_LOGV(RadioManager::TAG, "Creating remote CATHandler...");
        remoteHandler_ = std::make_unique<CATHandler>(*commandDispatcher_, *this, pacedRadioSerial_, usbSerial_,
                                                       CommandSource::Remote);
        ESP_LOGV(RadioManager::TAG, "Creating panel CATHandler (Panel source)...");
        panelHandler_ = std::make_unique<CATHandler>(*commandDispatcher_, *this, pacedRadioSerial_, usbSerial_,
                                                      CommandSource::Panel);
        ESP_LOGV(RadioManager::TAG, "Creating macro CATHandler (Macro source)...");
        macroHandler_ = std::make_unique<CATHandler>(*commandDispatcher_, *this, pacedRadioSerial_, usbSerial_,
                                                      CommandSource::Macro);

        // Unit tests have no radio link, so the radio-connected flag stays clear.
#ifndef CONFIG_RUN_UNIT_TESTS
        ESP_LOGI(RadioManager::TAG, "Setting radio connected...");
        setRadioConnected(true);
#else
        ESP_LOGI(RadioManager::TAG, "Unit tests: skipping radio connection flag");
#endif

        // Transverter display offset starts disabled; enable via UIXD1; command
        state_.transverterOffsetEnabled.store(false, std::memory_order_relaxed);

        ESP_LOGI(RadioManager::TAG, "RadioManager initialized with command system (tasks not started)");
    }

    esp_err_t RadioManager::startTasks()
    {
        // TX timeout monitor and the optional manual keepalive.
        if (txSafety_.start() != ESP_OK)
        {
            return ESP_FAIL;
        }

        // Radio-TX drainer: paces sends to the radio off every lock (unit-test builds
        // write inline instead, see RadioTxScheduler::start).
        if (radioTx_.start() != ESP_OK)
        {
            txSafety_.stop();
            return ESP_FAIL;
        }

        ESP_LOGI(RadioManager::TAG, "RadioManager tasks started successfully");
        return ESP_OK;
    }

    RadioManager::~RadioManager()
    {
        // Before any member is destroyed: tx_timeout dispatches through the handlers,
        // which are destroyed before txSafety_.
        txSafety_.stop();
    }

    void RadioManager::setTcp0Bridge(tcp_cat_bridge::TcpCatBridge *bridge)
    {
        tcp0Bridge_ = bridge;
        if (tcp0Bridge_)
        {
            ESP_LOGD(RadioManager::TAG, "TCP0 bridge registered for CAT command routing");
        }
        else
        {
            ESP_LOGW(RadioManager::TAG, "TCP0 bridge cleared");
        }
    }

    void RadioManager::setTcp1Bridge(tcp_cat_bridge::TcpCatBridge *bridge)
    {
        tcp1Bridge_ = bridge;
        if (tcp1Bridge_)
        {
            ESP_LOGD(RadioManager::TAG, "TCP1 bridge registered for CAT command routing");
        }
        else
        {
            ESP_LOGW(RadioManager::TAG, "TCP1 bridge cleared");
        }
    }

    void RadioManager::sendToSource(CommandSource src, std::string_view frames) const
    {
        if (frames.empty())
            return;
        switch (src)
        {
        case CommandSource::UsbCdc0:
            usbSerial_.sendMessage(frames);
            break;
        case CommandSource::UsbCdc1:
            if (usbCdc1Serial_)
            {
                usbCdc1Serial_->sendMessage(frames);
            }
            else
            {
                // Fallback to CDC0 if CDC1 not registered
                usbSerial_.sendMessage(frames);
            }
            break;
        case CommandSource::Tcp0:
            if (tcp0Bridge_)
            {
                tcp0Bridge_->sendToActiveClient(frames);
            }
            break;
        case CommandSource::Tcp1:
            if (tcp1Bridge_)
            {
                tcp1Bridge_->sendToActiveClient(frames);
            }
            break;
        case CommandSource::Display:
            sendToDisplay(frames);
            break;
        case CommandSource::Panel:
            // Panel-origin responses are forwarded to USB to keep host in sync
            usbSerial_.sendMessage(frames);
            break;
        case CommandSource::Macro:
            // Macro responses should not be forwarded (handled by AI policy)
            ESP_LOGV(RadioManager::TAG, "sendToSource called for Macro (no-op by design)");
            break;
        case CommandSource::Remote:
            // Should not happen for routing answers
            break;
        }
    }


    void RadioManager::sendRawRadioCommand(std::string_view command) const
    {
        sendRadioCommand(command);
    }

    void RadioManager::requestFrequencyUpdate()
    {
        ESP_LOGI(TAG, "Requesting frequency update: invalidating FA/FB/IF cache and querying radio");

        // Invalidate cache entries for frequency-related commands
        state_.commandCache.invalidate("FA");
        state_.commandCache.invalidate("FB");
        state_.commandCache.invalidate("IF");

        // Send queries to get fresh frequency values from radio
        // Using raw commands to bypass cache and go directly to radio
        sendRadioCommand("FA;");
        sendRadioCommand("FB;");
    }

    void RadioManager::sendDirectResponse(std::string_view response) const
    {
        ESP_LOGD(RadioManager::TAG, "Sending direct response to USB: %.*s", (int)response.size(), response.data());

        if (const esp_err_t result = usbSerial_.sendMessage(response); result != ESP_OK)
        {
            // Rate-limit backpressure errors to avoid log spam during USB buffer congestion
            static uint32_t backpressureErrorCount = 0;
            static uint64_t lastBackpressureLogUs = 0;
            constexpr uint64_t BACKPRESSURE_LOG_INTERVAL_US = 5000000; // Log once per 5 seconds max

            if (result == ESP_ERR_NO_MEM) {
                // Backpressure - CDC buffer full. Rate-limit logging.
                backpressureErrorCount++;
                const uint64_t nowUs = esp_timer_get_time();
                if (nowUs - lastBackpressureLogUs > BACKPRESSURE_LOG_INTERVAL_US) {
                    ESP_LOGW(RadioManager::TAG,
                             "USB backpressure (direct): dropped %lu responses in last %.1f seconds (buffer full)",
                             backpressureErrorCount, (nowUs - lastBackpressureLogUs) / 1000000.0);
                    backpressureErrorCount = 0;
                    lastBackpressureLogUs = nowUs;
                }
            } else {
                // Other errors are unexpected and should always be logged
                ESP_LOGE(RadioManager::TAG, "Failed to send direct response to USB: %s", esp_err_to_name(result));
            }
        }
    }

    bool RadioManager::updateVfoAFrequency(const uint64_t frequency)
    {
        if (!RadioState::isValidFrequency(frequency))
        {
            ESP_LOGW(RadioManager::TAG, "Invalid VFO A frequency: %llu", frequency);
            return false;
        }

        const uint64_t currentTime = getCurrentTimestamp();
        const uint64_t oldFreq = state_.vfoAFrequency.exchange(frequency);
        state_.lastVfoAUpdate.store(currentTime);
        state_.commandCache.update("FA", currentTime);

        if (oldFreq != frequency)
        {
            ESP_LOGD(RadioManager::TAG, "VFO A frequency updated: %llu -> %llu", oldFreq, frequency);
            if (state_.currentRxVfo.load(std::memory_order_relaxed) == 0)
            {
                applyCurrentBandTunerSetting();
            }
            return true;
        }
        return false;
    }

    bool RadioManager::updateVfoBFrequency(const uint64_t frequency)
    {
        if (!RadioState::isValidFrequency(frequency))
        {
            ESP_LOGW(RadioManager::TAG, "Invalid VFO B frequency: %llu", frequency);
            return false;
        }

        const uint64_t currentTime = getCurrentTimestamp();
        const uint64_t oldFreq = state_.vfoBFrequency.exchange(frequency);
        state_.lastVfoBUpdate.store(currentTime);
        state_.commandCache.update("FB", currentTime);

        if (oldFreq != frequency)
        {
            ESP_LOGD(RadioManager::TAG, "VFO B frequency updated: %llu -> %llu", oldFreq, frequency);
            if (state_.currentRxVfo.load(std::memory_order_relaxed) == 1)
            {
                applyCurrentBandTunerSetting();
            }
            return true;
        }
        return false;
    }

    // === TRANSVERTER FREQUENCY CONVERSION (Centralized implementation) ===

    bool RadioManager::isTransverterOffsetActive() const
    {
        return state_.transverterOffsetEnabled.load(std::memory_order_relaxed) &&
               state_.transverter.load(std::memory_order_relaxed) &&
               state_.transverterOffsetHz.load(std::memory_order_relaxed) > 0;
    }

    uint64_t RadioManager::baseToDisplayFrequency(const uint64_t baseFreq) const
    {
        // Atomic snapshot of transverter state to prevent race conditions
        const bool displayOffsetEnabled = state_.transverterOffsetEnabled.load(std::memory_order_relaxed);
        const bool transverterEnabled = state_.transverter.load(std::memory_order_relaxed);
        const uint64_t offset = state_.transverterOffsetHz.load(std::memory_order_relaxed);
        const bool offsetPlus = state_.transverterOffsetPlus.load(std::memory_order_relaxed);

        // Check all conditions using the snapshot
        if (!(displayOffsetEnabled && transverterEnabled && offset > 0))
        {
            return baseFreq;
        }

        if (offsetPlus)
        {
            return baseFreq + offset;
        }
        // Offset minus: protect against underflow
        return (baseFreq > offset) ? (baseFreq - offset) : 0ULL;
    }

    uint64_t RadioManager::displayToBaseFrequency(const uint64_t displayFreq) const
    {
        // Atomic snapshot of transverter state to prevent race conditions
        const bool displayOffsetEnabled = state_.transverterOffsetEnabled.load(std::memory_order_relaxed);
        const bool transverterEnabled = state_.transverter.load(std::memory_order_relaxed);
        const uint64_t offset = state_.transverterOffsetHz.load(std::memory_order_relaxed);
        const bool offsetPlus = state_.transverterOffsetPlus.load(std::memory_order_relaxed);

        // Check all conditions using the snapshot
        if (!(displayOffsetEnabled && transverterEnabled && offset > 0))
        {
            return displayFreq;
        }

        if (offsetPlus)
        {
            // Display = Base + Offset => Base = Display - Offset
            if (displayFreq > offset)
            {
                const uint64_t baseFreq = displayFreq - offset;
                // Clamp to valid radio frequency range
                return (baseFreq < MIN_FREQUENCY) ? MIN_FREQUENCY : baseFreq;
            }
            // Safety net: value appears to already be in base-space
            ESP_LOGD(TAG, "Display<offset: treating %llu as base-space (offset=%llu)", displayFreq, offset);
            return (displayFreq < MIN_FREQUENCY) ? MIN_FREQUENCY : displayFreq;
        }

        // Display = Base - Offset => Base = Display + Offset
        const uint64_t baseFreq = displayFreq + offset;
        return (baseFreq < MIN_FREQUENCY) ? MIN_FREQUENCY : baseFreq;
    }

    void RadioManager::refreshDisplayFrequencies() const
    {
        if (!displaySink_.isAttached())
        {
            return;
        }

        const uint64_t baseFreqA = state_.vfoAFrequency.load();
        const uint64_t baseFreqB = state_.vfoBFrequency.load();

        const uint64_t displayFreqA = baseToDisplayFrequency(baseFreqA);
        const uint64_t displayFreqB = baseToDisplayFrequency(baseFreqB);

        // Format and send FA/FB commands using shared formatter
        static thread_local FrequencyFormatter formatter;
        sendToDisplay(formatter.formatFA(displayFreqA));
        sendToDisplay(formatter.formatFB(displayFreqB));

        ESP_LOGD(TAG, "Refreshed display: FA=%llu FB=%llu (base: %llu/%llu)",
                 displayFreqA, displayFreqB, baseFreqA, baseFreqB);
    }

    bool RadioManager::updateMode(const int mode)
    {
        if (!RadioState::isValidMode(static_cast<int8_t>(mode)))
        {
            ESP_LOGW(RadioManager::TAG, "Invalid mode: %d", mode);
            return false;
        }

        const int8_t oldMode = state_.mode.exchange(static_cast<int8_t>(mode));
        const uint64_t currentTime = getCurrentTimestamp();
        state_.lastModeUpdate.store(currentTime);
        state_.commandCache.update("MD", currentTime);

        if (oldMode != mode)
        {
            ESP_LOGD(RadioManager::TAG, "Mode updated: %d -> %d", oldMode, mode);
            applyAutoFilterPolicy();
            return true;
        }
        return false;
    }

    bool RadioManager::updateDataMode(const int dataMode)
    {
        if (dataMode < 0 || dataMode > 1)
        {
            ESP_LOGW(RadioManager::TAG, "Invalid data mode: %d", dataMode);
            return false;
        }

        const int8_t oldDataMode = state_.dataMode.exchange(static_cast<int8_t>(dataMode));
        // Update cache timestamp for DA to enable immediate cached replies
        const uint64_t currentTime = getCurrentTimestamp();
        state_.commandCache.update("DA", currentTime);

        if (oldDataMode != dataMode)
        {
            ESP_LOGD(RadioManager::TAG, "Data mode updated: %d -> %d", oldDataMode, dataMode);
            return true;
        }
        return false;
    }

    bool RadioManager::updateRxVfo(const int vfo)
    {
        if (vfo < 0 || vfo > 2)
        {
            ESP_LOGW(RadioManager::TAG, "Invalid RX VFO: %d", vfo);
            return false;
        }

        if (const uint8_t oldVfo = state_.currentRxVfo.exchange(static_cast<uint8_t>(vfo)); oldVfo != vfo)
        {
            ESP_LOGD(RadioManager::TAG, "RX VFO updated: %d -> %d", oldVfo, vfo);

            // Do not automatically synchronize split flag from VFO state
            // Split mode should only be set explicitly via updateSplitEnabled() or SP commands
            // Automatic detection causes incorrect split mode during simple VFO toggles

            applyAutoFilterPolicy();
            applyCurrentBandTunerSetting();
            return true;
        }
        return false;
    }

    bool RadioManager::updateTxVfo(const int vfo)
    {
        if (vfo < 0 || vfo > 2)
        {
            ESP_LOGW(RadioManager::TAG, "Invalid TX VFO: %d", vfo);
            return false;
        }

        if (const uint8_t oldVfo = state_.currentTxVfo.exchange(static_cast<uint8_t>(vfo)); oldVfo != vfo)
        {
            ESP_LOGD(RadioManager::TAG, "TX VFO updated: %d -> %d", oldVfo, vfo);

            // Do not automatically synchronize split flag from VFO state
            // Split mode should only be set explicitly via updateSplitEnabled() or SP commands
            // Automatic detection causes incorrect split mode during simple VFO toggles

            return true;
        }
        return false;
    }

    bool RadioManager::updatePowerState(const bool powerOn)
    {
        const bool oldPower = state_.powerOn.exchange(powerOn);
        if (oldPower != powerOn)
        {
            ESP_LOGI(TAG, "Power state changed: %s -> %s", oldPower ? "ON" : "OFF", powerOn ? "ON" : "OFF");

            // Display backlight follows the power state.
            ESP_LOGD(TAG, "Display backlight %s", powerOn ? "UIBL255" : "UIBL000");
            sendToDisplay(powerOn ? "UIBL255;" : "UIBL000;");

            // Call registered power state change callback
            if (powerStateChangeCallback_)
            {
                powerStateChangeCallback_(powerOn, oldPower);
            }
        }
        const uint64_t currentTime = getCurrentTimestamp();
        state_.commandCache.update("PS", currentTime);
        return oldPower != powerOn;
    }

    bool RadioManager::acquirePrimaryControl(const CommandSource source)
    {
        const uint64_t currentTime = getCurrentTimestamp();
        return state_.tryAcquireControlLease(source, controlPriority(source), currentTime,
                                             RadioState::CONTROL_LEASE_DURATION_US);
    }

    void RadioManager::releasePrimaryControl(const CommandSource source) { state_.releaseControlLease(source); }

    int RadioManager::currentPrimaryControlOwner() const { return state_.getControlLeaseOwner(); }

    void RadioManager::forceReleasePrimaryControl() { state_.forceReleaseControlLease(); }

    bool RadioManager::dispatchMessage(CATHandler &handler, std::string_view message) const
    {
        return dispatchMessageEx(handler, message) == DispatchOutcome::Handled;
    }

    DispatchOutcome RadioManager::dispatchMessageEx(CATHandler &handler, std::string_view message) const
    {
        // Performance instrumentation: separate mutex wait from command processing
        const uint64_t startUs = esp_timer_get_time();

        // Add timeout to prevent watchdog triggers during nested macro execution
        if (!dispatchMutex_.try_lock_for(pdMS_TO_TICKS(2000))) {
            ESP_LOGE(TAG, "dispatchMessage timeout - mutex held for >2s (cmd: %.*s)",
                     static_cast<int>(std::min(message.size(), size_t(16))), message.data());
            return DispatchOutcome::LockTimeout;
        }
        RtosUniqueLock<RtosRecursiveMutex> lock(dispatchMutex_, std::adopt_lock);

        const uint64_t lockAcquiredUs = esp_timer_get_time();
        const uint64_t mutexWaitUs = lockAcquiredUs - startUs;

        const bool result = handler.parseMessage(message);

        const uint64_t endUs = esp_timer_get_time();
        const uint64_t processingUs = endUs - lockAcquiredUs;
        const uint64_t totalUs = endUs - startUs;

        // Warn on excessive mutex contention (only if it exceeds relaxed threshold)
        if (mutexWaitUs > MUTEX_CONTENTION_WARN_THRESHOLD_US)
        {
            if (mutexWaitUs >= 1000)
            {
                ESP_LOGW(RadioManager::TAG, "Mutex contention: %.1f ms wait for: %.*s",
                         mutexWaitUs / 1000.0, static_cast<int>(std::min(message.size(), size_t(16))), message.data());
            }
            else
            {
                ESP_LOGW(RadioManager::TAG, "Mutex contention: %llu us wait for: %.*s",
                         mutexWaitUs, static_cast<int>(std::min(message.size(), size_t(16))), message.data());
            }
        }

        // Warn on slow command processing (only if it exceeds relaxed threshold)
        if (processingUs > SLOW_COMMAND_WARN_THRESHOLD_US)
        {
            if (processingUs >= 1000)
            {
                ESP_LOGW(RadioManager::TAG, "Slow command: %.1f ms processing: %.*s",
                         processingUs / 1000.0, static_cast<int>(std::min(message.size(), size_t(16))), message.data());
            }
            else
            {
                ESP_LOGW(RadioManager::TAG, "Slow command: %llu us processing: %.*s",
                         processingUs, static_cast<int>(std::min(message.size(), size_t(16))), message.data());
            }
        }

        // Detailed performance logging at VERBOSE level
        if (totalUs >= 1000)
        {
            ESP_LOGV(RadioManager::TAG, "Dispatch: mutex=%.1f ms, processing=%.1f ms, total=%.1f ms",
                     mutexWaitUs / 1000.0, processingUs / 1000.0, totalUs / 1000.0);
        }
        else
        {
            ESP_LOGV(RadioManager::TAG, "Dispatch: mutex=%llu us, processing=%llu us, total=%llu us",
                     mutexWaitUs, processingUs, totalUs);
        }

        // Statistics: dispatchMessageEx is the single choke point for all CAT dispatch,
        // so count accepted messages here (atomic — reached from many tasks). Local vs
        // remote is derived from the handler's source (Remote == from radio hardware).
        if (result)
        {
            totalCommandsProcessed_.fetch_add(1, std::memory_order_relaxed);
            if (RadioCommand::isLocalSource(handler.getSource()))
            {
                localCommandsProcessed_.fetch_add(1, std::memory_order_relaxed);
            }
            else
            {
                remoteCommandsProcessed_.fetch_add(1, std::memory_order_relaxed);
            }
        }

        return result ? DispatchOutcome::Handled : DispatchOutcome::Unhandled;
    }

    RtosUniqueLock<RtosRecursiveMutex> RadioManager::lockDispatch() const
    {
        RtosUniqueLock<RtosRecursiveMutex> lock(dispatchMutex_, std::defer_lock);
        if (!lock.try_lock_for(pdMS_TO_TICKS(2000)))
        {
            ESP_LOGE(TAG, "lockDispatch timeout - dispatch lock held >2s");
        }
        return lock;
    }

    DispatchOutcome RadioManager::dispatchToggle(CATHandler &handler, ToggleTarget target,
                                                 const TogglePermission permission) const
    {
        // Hold the dispatch lock across the state read AND the dispatch so no
        // concurrent CAT set can interleave (M3). Recursive mutex: dispatchMessageEx
        // below re-acquires it (count 2).
        if (!dispatchMutex_.try_lock_for(pdMS_TO_TICKS(2000)))
        {
            ESP_LOGE(TAG, "dispatchToggle timeout - dispatch lock held >2s (target %d)",
                     static_cast<int>(target));
            return DispatchOutcome::LockTimeout;
        }
        RtosUniqueLock<RtosRecursiveMutex> lock(dispatchMutex_, std::adopt_lock);

        char cmd[12];
        switch (target)
        {
        case ToggleTarget::Processor:
            std::snprintf(cmd, sizeof(cmd), "PR%d;", state_.processor.load() ? 0 : 1);
            break;
        case ToggleTarget::Attenuator:
            // RA format is RA<P1><P1>; -> RA00; / RA01;
            std::snprintf(cmd, sizeof(cmd), "RA0%d;", state_.attenuator.load() ? 0 : 1);
            break;
        case ToggleTarget::Preamp:
            std::snprintf(cmd, sizeof(cmd), "PA%d;", state_.preAmplifier.load() ? 0 : 1);
            break;
        case ToggleTarget::Rit:
            std::snprintf(cmd, sizeof(cmd), "RT%d;", state_.ritOn.load() ? 0 : 1);
            break;
        case ToggleTarget::Xit:
            std::snprintf(cmd, sizeof(cmd), "XT%d;", state_.xitOn.load() ? 0 : 1);
            break;
        case ToggleTarget::Vox:
            std::snprintf(cmd, sizeof(cmd), "VX%d;", state_.voxEnabled.load() ? 0 : 1);
            break;
        case ToggleTarget::TxAtu:
        {
            // AC<P1><TX>0; P1 is reported RX-AT state and cannot be set.
            const int v = state_.txAtIn.load() ? 0 : 1;
            std::snprintf(cmd, sizeof(cmd), "AC0%d0;", v);
            break;
        }
        case ToggleTarget::Transmit:
        {
            // R15: TX state and owner read in the same critical section as the dispatch.
            const bool transmitting = state_.isTx.load();
            const bool sourceOwnsTx = state_.getTxOwner() == static_cast<int>(handler.getSource());
            const char *frame = transmitToggleFrame(transmitting, sourceOwnsTx, permission);
            if (frame == nullptr)
            {
                ESP_LOGI(TAG, "Transmit toggle: no action (%s, TX owner %d, may only end own TX)",
                         transmitting ? "transmitting" : "receiving", state_.getTxOwner());
                return DispatchOutcome::Unhandled;
            }
            ESP_LOGI(TAG, "Transmit toggle: %s", frame);
            std::snprintf(cmd, sizeof(cmd), "%s", frame);
            break;
        }
        }

        return dispatchMessageEx(handler, cmd);
    }

    DispatchOutcome RadioManager::dispatchCycleLocked(CATHandler &handler, CycleTarget target) const
    {
        // Hold the dispatch lock across the state read AND the dispatch so no
        // concurrent CAT set can interleave (M3). Recursive mutex: dispatchMessageEx
        // below re-acquires it (count 2).
        if (!dispatchMutex_.try_lock_for(pdMS_TO_TICKS(2000)))
        {
            ESP_LOGE(TAG, "dispatchCycleLocked timeout - dispatch lock held >2s (target %d)",
                     static_cast<int>(target));
            return DispatchOutcome::LockTimeout;
        }
        RtosUniqueLock<RtosRecursiveMutex> lock(dispatchMutex_, std::adopt_lock);

        char cmd[8];
        switch (target)
        {
        case CycleTarget::NoiseReduction:
        {
            // OFF(0) -> NR1(1) -> NR2(2) -> OFF(0)
            const int next = (state_.noiseReductionMode.load() + 1) % 3;
            std::snprintf(cmd, sizeof(cmd), "NR%d;", next);
            break;
        }
        case CycleTarget::NoiseBlanker:
        {
            // OFF(0) -> NB1(1) -> NB2(2) -> NB3(3) -> OFF(0); clamp corrupt state to OFF first.
            int cur = state_.noiseBlanker.load();
            if (cur < 0 || cur > 3)
            {
                ESP_LOGW(TAG, "dispatchCycleLocked: invalid NB state %d, treating as OFF", cur);
                cur = 0;
            }
            const int next = (cur + 1) % 4;
            std::snprintf(cmd, sizeof(cmd), "NB%d;", next);
            break;
        }
        case CycleTarget::NoiseBlankerActive:
        {
            // NB1(1) -> NB2(2) -> NB3(3) -> NB1(1); never lands on OFF (popup-open cycle).
            const int next = (state_.noiseBlanker.load() % 3) + 1;
            std::snprintf(cmd, sizeof(cmd), "NB%d;", next);
            break;
        }
        }

        return dispatchMessageEx(handler, cmd);
    }

    DispatchOutcome RadioManager::cycleProcessorDataMode(CATHandler &handler) const
    {
        // Resolve and perform the complete mode change while holding the dispatch lock.
        // This prevents a concurrent CAT command from briefly re-enabling the other mode.
        if (!dispatchMutex_.try_lock_for(pdMS_TO_TICKS(2000)))
        {
            ESP_LOGE(TAG, "cycleProcessorDataMode timeout - dispatch lock held >2s");
            return DispatchOutcome::LockTimeout;
        }
        RtosUniqueLock<RtosRecursiveMutex> lock(dispatchMutex_, std::adopt_lock);

        const bool processorEnabled = state_.processor.load();
        const bool dataEnabled = state_.dataMode.load() != 0;

        if (processorEnabled && dataEnabled)
        {
            // Recover a corrupted/external state safely before allowing the next cycle.
            (void)dispatchMessageEx(handler, "PR0;");
            return dispatchMessageEx(handler, "DA0;");
        }

        if (!processorEnabled && !dataEnabled)
        {
            return dispatchMessageEx(handler, "PR1;");
        }

        if (processorEnabled)
        {
            // PROC -> DATA: never send DA1 until PROC is confirmed off locally.
            (void)dispatchMessageEx(handler, "PR0;");
            return dispatchMessageEx(handler, "DA1;");
        }

        // DATA -> OFF.
        return dispatchMessageEx(handler, "DA0;");
    }


    bool RadioManager::sendRadioCommand(const char *command) const
    {
        if (command == nullptr)
        {
            ESP_LOGE(RadioManager::TAG, "BLOCKED null command pointer");
            return false;
        }
        return sendRadioCommand(std::string_view{command});
    }

    uint64_t RadioManager::getCurrentTimestamp() { return esp_timer_get_time(); }

    bool RadioManager::shouldForwardToUSB(const std::string_view &response) const
    {
        const uint64_t currentTime = esp_timer_get_time();
        return ForwardingPolicy::shouldForwardToUSB(response, state_, currentTime);
    }

    bool RadioManager::shouldForwardToDisplay(const std::string_view &response) const
    {
        const uint64_t currentTime = esp_timer_get_time();
        return ForwardingPolicy::shouldForwardToDisplay(response, state_, currentTime);
    }

    void RadioManager::recordButtonActivity()
    {
        state_.lastButtonActivityTime.store(esp_timer_get_time(), std::memory_order_relaxed);
    }

    void RadioManager::recordEncoderActivity()
    {
        state_.lastEncoderActivityTime.store(esp_timer_get_time(), std::memory_order_relaxed);
    }

    void RadioManager::setPowerStateChangeCallback(void (*callback)(bool powerOn, bool oldState))
    {
        powerStateChangeCallback_ = callback;
        ESP_LOGD(RadioManager::TAG, "Power state change callback %s", callback ? "registered" : "cleared");
    }

    bool RadioManager::updateSplitEnabled(const bool enabled)
    {
        if (const bool oldSplit = state_.split.exchange(enabled); oldSplit != enabled)
        {
            ESP_LOGI(RadioManager::TAG, "SPLIT: Split mode updated: %s -> %s", oldSplit ? "ON" : "OFF",
                     enabled ? "ON" : "OFF");
            applyAutoFilterPolicy();
            return true;
        }
        return false;
    }

    void RadioManager::applyAutoFilterPolicy() const
    {
        // UIFF: in split CW the IF filter follows the RX VFO (A -> FL1, B -> FL2).
        // Leaving split/CW or disabling the option just stops adjusting - never reverts.
        constexpr int MODE_CW = 3;     // TS-590SG MD value for CW
        constexpr int MODE_CW_REV = 7; // TS-590SG MD value for CW-REV

        if (!state_.autoFilterBSplitCw.load(std::memory_order_relaxed))
        {
            return;
        }
        if (!state_.isInSplitMode())
        {
            return;
        }
        const int mode = state_.mode.load();
        if (mode != MODE_CW && mode != MODE_CW_REV)
        {
            return;
        }

        const uint8_t rxVfo = state_.currentRxVfo.load(std::memory_order_relaxed);
        int targetFilter = 0;
        if (rxVfo == 0)
        {
            targetFilter = 1; // RX on VFO A -> IF filter A
        }
        else if (rxVfo == 1)
        {
            targetFilter = 2; // RX on VFO B -> IF filter B
        }
        else
        {
            return; // Memory channel: no VFO to follow
        }

        if (state_.ifFilter.load() == targetFilter)
        {
            return;
        }

        ESP_LOGI(RadioManager::TAG, "Auto filter: split+CW RX VFO %s -> IF filter %s",
                 rxVfo == 0 ? "A" : "B", targetFilter == 1 ? "A" : "B");
        sendLocal(targetFilter == 1 ? "FL1;" : "FL2;");
    }

    bool RadioManager::updateRitEnabled(const bool enabled)
    {
        if (const bool oldRit = state_.ritOn.exchange(enabled); oldRit != enabled)
        {
            ESP_LOGD(RadioManager::TAG, "RIT enabled updated: %s -> %s", oldRit ? "ON" : "OFF", enabled ? "ON" : "OFF");
            return true;
        }
        return false;
    }

    bool RadioManager::updateXitEnabled(const bool enabled)
    {
        if (const bool oldXit = state_.xitOn.exchange(enabled); oldXit != enabled)
        {
            ESP_LOGD(RadioManager::TAG, "XIT enabled updated: %s -> %s", oldXit ? "ON" : "OFF", enabled ? "ON" : "OFF");
            return true;
        }
        return false;
    }

    bool RadioManager::updateRitOffset(const int offset)
    {
        // Validate offset range (typical RIT range is ±9999 Hz)
        if (offset < -9999 || offset > 9999)
        {
            ESP_LOGW(RadioManager::TAG, "Invalid RIT offset: %d", offset);
            return false;
        }

        if (const int32_t oldOffset = state_.ritXitOffset.exchange(offset); oldOffset != offset)
        {
            ESP_LOGD(RadioManager::TAG, "RIT offset updated: %" PRId32 " -> %d Hz", oldOffset, offset);
            return true;
        }
        return false;
    }

    bool RadioManager::updateXitOffset(const int offset)
    {
        // XIT uses the same offset as RIT in TS-590SG
        return updateRitOffset(offset);
    }

    // === METHODS MOVED FROM CAT CLASS ===

    esp_err_t RadioManager::init()
    {
        // Initialize macro storage (user-defined macros)
        // This must be called after nvs_flash_init() - cannot be done in constructor
        // since RadioManager is a file-scope static and NVS isn't ready at static init time
        ESP_LOGD(RadioManager::TAG, "Initializing macro storage");
        if (esp_err_t err = storage::MacroStorage::instance().init(); err != ESP_OK) {
            ESP_LOGE(RadioManager::TAG, "Failed to initialize MacroStorage: %s", esp_err_to_name(err));
            return err;
        }
        return ESP_OK;
    }

    void RadioManager::sendLocal(const std::initializer_list<std::string_view> frames) const
    {
        // Aggregate small frames into one buffer to minimize parser calls
        size_t total = 0;
        for (auto f : frames)
            total += f.size();
        std::string combined;
        combined.reserve(total);
        for (auto f : frames)
            combined.append(f);
        (void)dispatchMessage(*localHandler_, combined);
    }

    // getPanelCATHandler() accessor implemented in header; no additional methods needed here

    void RadioManager::enableSplit(const bool copyVfoBeforeEnable) const
    {
        // Enable split by selecting different TX/RX VFOs (FT/FR).
        // SP is not used here; on TS-590 it is for split frequency/setting, not enable.
        const int currentRx = getRxVfo();
        if (currentRx == 0)
        {
            // RX on A -> TX must be opposite (B)
            sendLocal({"FR0;", "FT1;"});
        }
        else if (currentRx == 1)
        {
            // RX on B -> TX must be opposite (A)
            sendLocal({"FR1;", "FT0;"});
        }

        if (copyVfoBeforeEnable)
        {
            sendLocal({"VV;"});
        }
        // Explicitly set split flag for consistency with VFO A/B button logic
        const_cast<RadioManager *>(this)->updateSplitEnabled(true);

        // Query current FR/FT states directly from radio to confirm split activation
        sendRadioCommand("FR;");
        sendRadioCommand("FT;");
    }

    void RadioManager::disableSplit() const
    {
        // Disable split by making TX same as RX (simplex): FT<current RX>
        // Do not force RX to A; preserve the user's active RX VFO.
        const int rx = getRxVfo();
        if (rx == 0)
        {
            sendLocal("FT0;");
        }
        else if (rx == 1)
        {
            sendLocal("FT1;");
        }

        // Explicitly clear split flag for consistency with VFO A/B button logic
        const_cast<RadioManager *>(this)->updateSplitEnabled(false);

        // Query current FR/FT states directly from radio to confirm split deactivation
        sendRadioCommand("FR;");
        sendRadioCommand("FT;");
    }

    void RadioManager::toggleSplit(const bool copyVfoBeforeEnable) const
    {
        // Hold the dispatch lock across the split-mode read and the enable/disable
        // sequence so a concurrent FR/FT set cannot flip us mid-decision (M3).
        if (!dispatchMutex_.try_lock_for(pdMS_TO_TICKS(2000)))
        {
            ESP_LOGE(TAG, "toggleSplit timeout - dispatch lock held >2s");
            return;
        }
        RtosUniqueLock<RtosRecursiveMutex> lock(dispatchMutex_, std::adopt_lock);

        if (state_.isInSplitMode())
        {
            disableSplit();
        }
        else
        {
            enableSplit(copyVfoBeforeEnable);
        }
    }

    void RadioManager::setDataMode(const int8_t mode) const
    {
        const std::string daCommand = "DA" + std::to_string(mode) + ";";
        (void)dispatchMessage(*localHandler_, daCommand);
    }

    void RadioManager::initializeCommandHandlers()
    {
        ESP_LOGD(RadioManager::TAG, "Initializing command handlers");

        // Register command handlers
        if (auto frequencyVfoHandler = std::make_unique<FrequencyVfoCommandHandler>();
            !commandDispatcher_->registerHandler(std::move(frequencyVfoHandler)))
        {
            ESP_LOGE(RadioManager::TAG, "Failed to register FrequencyVfoCommandHandler");
        }

        if (auto modeHandler = std::make_unique<ModeCommandHandler>();
            !commandDispatcher_->registerHandler(std::move(modeHandler)))
        {
            ESP_LOGE(RadioManager::TAG, "Failed to register ModeCommandHandler");
        }

        if (auto gainLevelHandler = std::make_unique<GainLevelCommandHandler>();
            !commandDispatcher_->registerHandler(std::move(gainLevelHandler)))
        {
            ESP_LOGE(RadioManager::TAG, "Failed to register GainLevelCommandHandler");
        }

        if (auto receiverProcessingHandler = std::make_unique<ReceiverProcessingCommandHandler>();
            !commandDispatcher_->registerHandler(std::move(receiverProcessingHandler)))
        {
            ESP_LOGE(RadioManager::TAG, "Failed to register ReceiverProcessingCommandHandler");
        }

        if (auto transmitterHandler = std::make_unique<TransmitterCommandHandler>();
            !commandDispatcher_->registerHandler(std::move(transmitterHandler)))
        {
            ESP_LOGE(RadioManager::TAG, "Failed to register TransmitterCommandHandler");
        }

        if (auto antennaHandler = std::make_unique<AntennaCommandHandler>();
            !commandDispatcher_->registerHandler(std::move(antennaHandler)))
        {
            ESP_LOGE(RadioManager::TAG, "Failed to register AntennaCommandHandler");
        }

        if (auto cwHandler = std::make_unique<CwCommandHandler>();
            !commandDispatcher_->registerHandler(std::move(cwHandler)))
        {
            ESP_LOGE(RadioManager::TAG, "Failed to register CwCommandHandler");
        }

        if (auto memoryHandler = std::make_unique<MemoryCommandHandler>();
            !commandDispatcher_->registerHandler(std::move(memoryHandler)))
        {
            ESP_LOGE(RadioManager::TAG, "Failed to register MemoryCommandHandler");
        }

        if (auto scanHandler = std::make_unique<ScanCommandHandler>();
            !commandDispatcher_->registerHandler(std::move(scanHandler)))
        {
            ESP_LOGE(RadioManager::TAG, "Failed to register ScanCommandHandler");
        }

        if (auto toneSquelchHandler = std::make_unique<ToneSquelchCommandHandler>();
            !commandDispatcher_->registerHandler(std::move(toneSquelchHandler)))
        {
            ESP_LOGE(RadioManager::TAG, "Failed to register ToneSquelchCommandHandler");
        }

        if (auto audioEqualizerHandler = std::make_unique<AudioEqualizerCommandHandler>();
            !commandDispatcher_->registerHandler(std::move(audioEqualizerHandler)))
        {
            ESP_LOGE(RadioManager::TAG, "Failed to register AudioEqualizerCommandHandler");
        }

        if (auto visualScanHandler = std::make_unique<VisualScanCommandHandler>();
            !commandDispatcher_->registerHandler(std::move(visualScanHandler)))
        {
            ESP_LOGE(RadioManager::TAG, "Failed to register VisualScanCommandHandler");
        }

        if (auto menuConfigHandler = std::make_unique<MenuConfigCommandHandler>();
            !commandDispatcher_->registerHandler(std::move(menuConfigHandler)))
        {
            ESP_LOGE(RadioManager::TAG, "Failed to register MenuConfigCommandHandler");
        }

        if (auto statusInfoHandler = std::make_unique<StatusInfoCommandHandler>();
            !commandDispatcher_->registerHandler(std::move(statusInfoHandler)))
        {
            ESP_LOGE(RadioManager::TAG, "Failed to register StatusInfoCommandHandler");
        }

        if (auto interfaceSystemHandler = std::make_unique<InterfaceSystemCommandHandler>();
            !commandDispatcher_->registerHandler(std::move(interfaceSystemHandler)))
        {
            ESP_LOGE(RadioManager::TAG, "Failed to register InterfaceSystemCommandHandler");
        }

        if (auto voiceMessageHandler = std::make_unique<VoiceMessageCommandHandler>();
            !commandDispatcher_->registerHandler(std::move(voiceMessageHandler)))
        {
            ESP_LOGE(RadioManager::TAG, "Failed to register VoiceMessageCommandHandler");
        }

        if (auto uiHandler = std::make_unique<UICommandHandler>();
            !commandDispatcher_->registerHandler(std::move(uiHandler)))
        {
            ESP_LOGE(RadioManager::TAG, "Failed to register UICommandHandler");
        }

        if (auto mxHandler = std::make_unique<MXCommandHandler>();
            !commandDispatcher_->registerHandler(std::move(mxHandler)))
        {
            ESP_LOGE(RadioManager::TAG, "Failed to register MXCommandHandler");
        }

        ESP_LOGD(RadioManager::TAG, "Command dispatcher initialized with %zu handlers",
                 commandDispatcher_->getRegisteredHandlers().size());
        // Note: MacroStorage is initialized in RadioManager::init() after NVS is ready
        // Note: RadioMacroManager is created separately and set via setMacroManager()
    }

    std::optional<CommandSource> RadioManager::routeMatchedAnswerWithSource(std::string_view prefix,
                                                                            std::string_view response,
                                                                            const uint64_t nowUs) const
    {
        const auto match = queryOrigins_.consume(prefix, nowUs);
        if (!match)
        {
            return std::nullopt;
        }
        if (match->cacheServed)
        {
            // Client already received a cached response for this query.
            // Return the source (so AI forwarding is suppressed) but don't send again.
            ESP_LOGD(RadioManager::TAG, "Matched answer %c%c to origin=%d (cache-served, suppressing duplicate)",
                     prefix[0], prefix[1], static_cast<int>(match->source));
            return match->source;
        }
        ESP_LOGD(RadioManager::TAG, "Routing matched answer %c%c to origin=%d", prefix[0], prefix[1],
                 static_cast<int>(match->source));
        sendToSource(match->source, response);
        return match->source;
    }

} // namespace radio

// ── EX menu NVS helpers (bridge between NvsManager and ExtendedMenuState) ──
// These free functions are called by NvsManager via extern declarations.
// They live here because RadioCore has both CommandHandlers and NvsManager as deps.

esp_err_t packAndSaveExMenu(NvsManager& nvs) {
    static_assert(sizeof(NvsManager::ExNvsData::values) == sizeof(radio::ExtendedMenuState::SnapshotValues),
                  "EX NVS blob layout must match the menu snapshot layout");

    auto& menuState = radio::ExtendedCommandHandler::getExtendedMenuState();

    NvsManager::ExNvsData data{};
    data.version = 1;

    // Snapshot copies the values under ExtendedMenuState's lock; the flash write below
    // runs after the lock is released, so it never blocks the dispatch task.
    const size_t populated = menuState.snapshot(data.values);

    esp_err_t err = nvs.saveExMenuBlob(data);
    if (err == ESP_OK) {
        ESP_LOGD("NvsManager", "EX menu saved to NVS (%zu populated values)", populated);
    }
    return err;
}

esp_err_t loadAndUnpackExMenu(NvsManager& nvs) {
    NvsManager::ExNvsData data{};
    esp_err_t err = nvs.loadExMenuBlob(data);
    if (err == ESP_ERR_NOT_FOUND) {
        ESP_LOGI("NvsManager", "No EX menu in NVS (first boot) - using defaults");
        return ESP_OK;
    }
    if (err != ESP_OK) {
        return err;
    }

    if (data.version != 1) {
        ESP_LOGW("NvsManager", "Unknown EX menu NVS version %u - ignoring", data.version);
        return ESP_OK;
    }

    auto& menuState = radio::ExtendedCommandHandler::getExtendedMenuState();
    size_t loaded = 0;
    for (size_t i = 0; i < 100; i++) {
        data.values[i][7] = '\0'; // ensure null-termination
        if (data.values[i][0] != '\0') {
            char key[4];
            snprintf(key, sizeof(key), "%03u", static_cast<unsigned>(i));
            menuState.setValue(key, data.values[i]);
            loaded++;
        }
    }

    ESP_LOGI("NvsManager", "Loaded %zu EX menu values from NVS", loaded);
    return ESP_OK;
}
