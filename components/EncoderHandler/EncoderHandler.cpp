#include "EncoderHandler.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits.h>
#include <limits>
#include "esp_check.h"
#include "esp_ipc.h"
#include "esp_log.h"
#include <cinttypes>

#include "DisplayLatencyProfiler.h"
#include "ForwardingPolicy.h"
#include "FrequencyFormatter.h"
#include "esp_timer.h"
#include "sdkconfig.h"

static const char *TAG = "EncoderHandler";

// Verbose logging macro - compiles out in production builds
#if CONFIG_ENCODER_VERBOSE_LOGS
#define ENCODER_LOGV(format, ...) ESP_LOGV(TAG, format, ##__VA_ARGS__)
#define ENCODER_LOGD(format, ...) ESP_LOGD(TAG, format, ##__VA_ARGS__)
#else
#define ENCODER_LOGV(format, ...)                                                                                      \
    do                                                                                                                 \
    {                                                                                                                  \
    }                                                                                                                  \
    while (0)
#define ENCODER_LOGD(format, ...)                                                                                      \
    do                                                                                                                 \
    {                                                                                                                  \
    }                                                                                                                  \
    while (0)
#endif

// Base radio frequency limits (TS-590SG baseband)
static constexpr uint64_t BASE_MIN_FREQUENCY_HZ = 30000; // 30 kHz minimum
static constexpr uint64_t BASE_MAX_FREQUENCY_HZ = 60000000; // 60 MHz maximum

// Time to wait after the knob stops turning before sending the final frequency (configurable via Kconfig).
static constexpr int64_t FINAL_UPDATE_DELAY_US =
    CONFIG_ENCODER_FINAL_UPDATE_DELAY_MS * 1000; // Convert ms to microseconds
// Minimum interval between frequency updates while the knob is actively turning (configurable via Kconfig).
static constexpr int64_t LIVE_UPDATE_INTERVAL_US =
    CONFIG_ENCODER_LIVE_UPDATE_INTERVAL_MS * 1000; // Convert ms to microseconds

EncoderHandler::EncoderHandler(const gpio_num_t pinA, const gpio_num_t pinB, radio::RadioManager *radioManager) :
    m_pinA(pinA), m_pinB(pinB), m_radioManager(radioManager), m_taskHandle(nullptr),
    m_movementSemaphore(xSemaphoreCreateBinaryStatic(&m_movementSemaphoreBuffer)), m_lastMovementTime(0),
    m_lastUpdateTime(0), m_isTuning(false), m_cachedTuneVfo(-1), m_edgeRemainder(0), m_accelBand(0),
    m_lastSampleTimeUs(0)
{
}

EncoderHandler::~EncoderHandler()
{
    // ISRs first so nothing wakes the task or touches m_radioManager during shutdown;
    // PCNT after stop() because the task reads the counter.
    removeWakeIsrs();
    stop();
    releasePcnt();
    vSemaphoreDelete(m_movementSemaphore);
}

esp_err_t EncoderHandler::setup()
{
    ESP_RETURN_ON_FALSE(m_radioManager != nullptr, ESP_ERR_INVALID_ARG, TAG, "setup: no RadioManager");
    ESP_RETURN_ON_FALSE(m_pcntUnit == nullptr, ESP_ERR_INVALID_STATE, TAG, "setup: already set up");

    const esp_err_t err = configureHardware();
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Encoder setup failed, knob disabled: %s", esp_err_to_name(err));
        removeWakeIsrs();
        releasePcnt();
        return err;
    }

    m_pcntReady = true;
    ESP_LOGD(TAG, "Encoder setup complete - PCNT mode");
    return ESP_OK;
}

esp_err_t EncoderHandler::configureHardware()
{
    // Configure GPIOs for PCNT input with pull-ups - NO interrupts for PCNT mode
    gpio_config_t io_conf = {};
    io_conf.intr_type = GPIO_INTR_DISABLE; // NO interrupts when using PCNT
    io_conf.mode = GPIO_MODE_INPUT;
    io_conf.pin_bit_mask = (1ULL << m_pinA) | (1ULL << m_pinB);
    io_conf.pull_up_en = GPIO_PULLUP_ENABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    ESP_RETURN_ON_ERROR(gpio_config(&io_conf), TAG, "GPIO config failed");

    pcnt_unit_config_t unit_cfg = {};
    unit_cfg.high_limit = INT16_MAX;
    unit_cfg.low_limit = INT16_MIN;
    ESP_RETURN_ON_ERROR(pcnt_new_unit(&unit_cfg, &m_pcntUnit), TAG, "PCNT unit creation failed");

    // Glitch filter: ignore pulses shorter than 10 us. Counting still works without it.
    pcnt_glitch_filter_config_t filt = {};
    filt.max_glitch_ns = 10000U;
    const esp_err_t filt_err = pcnt_unit_set_glitch_filter(m_pcntUnit, &filt);
    if (filt_err != ESP_OK)
    {
        ESP_LOGW(TAG, "PCNT glitch filter setup failed: %s", esp_err_to_name(filt_err));
    }

    // Full x4 quadrature decoding with two channels for 1000 edges/rev.
    // Channel A: A edges controlled by B level - CW rotation increments
    // When B=0: A rising decrements, A falling increments
    // When B=1: A rising increments, A falling decrements
    pcnt_chan_config_t chA_cfg = {};
    chA_cfg.edge_gpio_num = m_pinA;
    chA_cfg.level_gpio_num = m_pinB;
    ESP_RETURN_ON_ERROR(pcnt_new_channel(m_pcntUnit, &chA_cfg, &m_pcntChannelA), TAG,
                        "PCNT channel A creation failed");
    ESP_RETURN_ON_ERROR(pcnt_channel_set_edge_action(m_pcntChannelA, PCNT_CHANNEL_EDGE_ACTION_DECREASE,
                                                     PCNT_CHANNEL_EDGE_ACTION_INCREASE),
                        TAG, "PCNT channel A edge action failed");
    ESP_RETURN_ON_ERROR(pcnt_channel_set_level_action(m_pcntChannelA, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                      PCNT_CHANNEL_LEVEL_ACTION_INVERSE),
                        TAG, "PCNT channel A level action failed");

    // Channel B: B edges controlled by A level - matches channel A for proper quadrature
    // When A=0: B rising increments, B falling decrements
    // When A=1: B rising decrements, B falling increments
    pcnt_chan_config_t chB_cfg = {};
    chB_cfg.edge_gpio_num = m_pinB;
    chB_cfg.level_gpio_num = m_pinA;
    ESP_RETURN_ON_ERROR(pcnt_new_channel(m_pcntUnit, &chB_cfg, &m_pcntChannelB), TAG,
                        "PCNT channel B creation failed");
    ESP_RETURN_ON_ERROR(pcnt_channel_set_edge_action(m_pcntChannelB, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                                     PCNT_CHANNEL_EDGE_ACTION_DECREASE),
                        TAG, "PCNT channel B edge action failed");
    ESP_RETURN_ON_ERROR(pcnt_channel_set_level_action(m_pcntChannelB, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                      PCNT_CHANNEL_LEVEL_ACTION_INVERSE),
                        TAG, "PCNT channel B level action failed");

    ESP_RETURN_ON_ERROR(pcnt_unit_enable(m_pcntUnit), TAG, "PCNT unit enable failed");
    m_pcntEnabled = true;
    ESP_RETURN_ON_ERROR(pcnt_unit_clear_count(m_pcntUnit), TAG, "PCNT clear failed");
    ESP_RETURN_ON_ERROR(pcnt_unit_start(m_pcntUnit), TAG, "PCNT unit start failed");

    int initial_count = 0;
    ESP_RETURN_ON_ERROR(pcnt_unit_get_count(m_pcntUnit, &initial_count), TAG, "PCNT initial count read failed");
    m_lastPcntCount = initial_count;

    // Wake ISRs trigger task processing when the encoder moves. PCNT counts the
    // edges in hardware; these GPIO interrupts exist only to wake the task on the
    // first edge of a gesture (sub-tick latency) instead of waiting for the 50 ms
    // semaphore timeout. The GPIO input signal feeds both the PCNT peripheral and
    // the GPIO interrupt path, so both run on the same pins simultaneously.
    // gpio_config() left the pins at GPIO_INTR_DISABLE, so the type is armed here;
    // gpio_isr_handler_add() enables the interrupt itself.
    ESP_RETURN_ON_ERROR(gpio_set_intr_type(m_pinA, GPIO_INTR_ANYEDGE), TAG, "pin A interrupt type failed");
    ESP_RETURN_ON_ERROR(gpio_set_intr_type(m_pinB, GPIO_INTR_ANYEDGE), TAG, "pin B interrupt type failed");
    ESP_RETURN_ON_ERROR(gpio_isr_handler_add(m_pinA, wakeIsrHandler, this), TAG, "pin A wake ISR failed");
    m_wakeIsrAddedA = true;
    ESP_RETURN_ON_ERROR(gpio_isr_handler_add(m_pinB, wakeIsrHandler, this), TAG, "pin B wake ISR failed");
    m_wakeIsrAddedB = true;
    return ESP_OK;
}

void EncoderHandler::removeWakeIsrs()
{
    if (!m_wakeIsrAddedA && !m_wakeIsrAddedB)
    {
        return;
    }
    if (m_wakeIsrAddedA)
    {
        gpio_isr_handler_remove(m_pinA);
        m_wakeIsrAddedA = false;
    }
    if (m_wakeIsrAddedB)
    {
        gpio_isr_handler_remove(m_pinB);
        m_wakeIsrAddedB = false;
    }

    // gpio_isr_handler_remove() clears the handler under a spinlock, but the GPIO
    // ISR service reads fn/args without it: on the core it runs on, an ISR that
    // already loaded `this` can still be inside wakeIsrHandler(). An IPC call only
    // runs once no ISR is active on its core, so a no-op on every core is a barrier
    // after which nothing can still reach this object.
    for (uint32_t core = 0; core < portNUM_PROCESSORS; ++core)
    {
        const esp_err_t err = esp_ipc_call_blocking(core, [](void *) {}, nullptr);
        if (err != ESP_OK)
        {
            ESP_LOGE(TAG, "Wake ISR barrier on core %" PRIu32 " failed: %s", core, esp_err_to_name(err));
        }
    }
}

void EncoderHandler::releasePcnt()
{
    m_pcntReady = false;
    if (m_pcntUnit == nullptr)
    {
        return;
    }
    // Driver order: stop/disable (ENABLE -> INIT), delete channels, then the unit.
    if (m_pcntEnabled)
    {
        pcnt_unit_stop(m_pcntUnit); // Harmless if it was enabled but never started
        if (const esp_err_t err = pcnt_unit_disable(m_pcntUnit); err != ESP_OK)
        {
            ESP_LOGE(TAG, "PCNT disable failed: %s", esp_err_to_name(err));
        }
        m_pcntEnabled = false;
    }
    for (pcnt_channel_handle_t *channel : {&m_pcntChannelB, &m_pcntChannelA})
    {
        if (*channel != nullptr)
        {
            if (const esp_err_t err = pcnt_del_channel(*channel); err != ESP_OK)
            {
                ESP_LOGE(TAG, "PCNT channel delete failed: %s", esp_err_to_name(err));
            }
            *channel = nullptr;
        }
    }
    if (const esp_err_t err = pcnt_del_unit(m_pcntUnit); err != ESP_OK)
    {
        ESP_LOGE(TAG, "PCNT unit delete failed: %s", esp_err_to_name(err));
    }
    m_pcntUnit = nullptr;
}

void EncoderHandler::start()
{
    if (!m_pcntReady)
    {
        ESP_LOGW(TAG, "Encoder not set up; task not started");
        return;
    }
    if (m_taskHandle != nullptr)
    {
        ESP_LOGW(TAG, "EncoderHandler task already running");
        return;
    }

    m_running.store(true, std::memory_order_release);
    // High priority for tuning responsiveness. Fail fast like main.cpp createTaskOrAbort.
    if (xTaskCreate(encoderTask, "EncoderTask", 4096, this, 12, &m_taskHandle) != pdPASS)
    {
        ESP_LOGE(TAG, "Boot failure: task 'EncoderTask' creation failed (out of heap) - aborting");
        abort();
    }
}

void EncoderHandler::stop()
{
    if (m_taskHandle == nullptr)
    {
        return;
    }

    // The task waits at most 50 ms on the semaphore; the give wakes it at once.
    // No timeout and no forced delete: killing it mid-iteration could leave a
    // RadioManager mutex held forever.
    m_running.store(false, std::memory_order_release);
    xSemaphoreGive(m_movementSemaphore);
    m_taskJoin.join(m_taskHandle);
    m_taskHandle = nullptr;
    ESP_LOGI(TAG, "EncoderHandler task stopped");
}

void EncoderHandler::encoderTask(void *arg)
{
    const auto handler = static_cast<EncoderHandler *>(arg);

    while (handler->m_running.load(std::memory_order_acquire))
    {
        // Wait for encoder movement signal (or timeout for periodic cleanup)
        const bool movementDetected = xSemaphoreTake(handler->m_movementSemaphore, pdMS_TO_TICKS(50)) == pdTRUE;
        handler->task(movementDetected);
    }

    handler->m_taskJoin.park();
}

void EncoderHandler::task(const bool movementDetected)
{
    if (!m_radioManager)
        return;

    // Check panel lock state - block encoder input when locked
    if (m_radioManager->getState().panelLock.load(std::memory_order_relaxed))
    {
        // Panel is locked - ignore all encoder input
        // Clear any pending movement to reset state properly
        if (m_isTuning)
        {
            m_isTuning = false;
            m_radioManager->getState().isTuning.store(false);
            m_cachedTuneVfo = -1;
            // Gesture aborted (panel locked): free the control lease immediately so
            // remote CAT is not locked out. Owner-scoped: no-op unless Panel owns it.
            m_radioManager->releasePrimaryControl(radio::CommandSource::Panel);
        }

        // Resync baseline to the current physical position so rotation that
        // happens while locked is discarded instead of jumping the frequency
        // by the whole backlog the instant the panel is unlocked.
        if (m_pcntReady)
        {
            int cnt = 0;
            if (pcnt_unit_get_count(m_pcntUnit, &cnt) == ESP_OK)
            {
                m_lastPcntCount = cnt;
            }
        }
        m_edgeRemainder = 0;

        return;
    }

    // Obtain raw edge delta since last call. Without a working PCNT unit (setup
    // failed) there are no edges and the knob stays inert.
    int32_t edgeDelta = 0;
    int64_t lastMovementTime = m_lastMovementTime.load();
    if (m_pcntReady)
    {
        int cnt = 0;
        const esp_err_t rc = pcnt_unit_get_count(m_pcntUnit, &cnt);
        if (rc != ESP_OK)
        {
            ESP_LOGE(TAG, "PCNT read failed: %s", esp_err_to_name(rc));
        }
        else
        {
            edgeDelta = cnt - m_lastPcntCount; // Delta since last read
            m_lastPcntCount = cnt;

            if (edgeDelta != 0)
            {
                lastMovementTime = esp_timer_get_time();
#if CONFIG_ENCODER_VERBOSE_LOGS
                m_edgeCountForValidation += std::abs(edgeDelta);
                if (m_lastValidationResetTime == 0)
                {
                    m_lastValidationResetTime = lastMovementTime;
                }
                else if ((lastMovementTime - m_lastValidationResetTime) > 5000000)
                { // Every 5 seconds
                    const uint32_t totalEdges = m_edgeCountForValidation;
                    const float timeSeconds = (lastMovementTime - m_lastValidationResetTime) / 1000000.0f;
                    const float edgesPerSec = totalEdges / timeSeconds;
                    ESP_LOGV(TAG, "PCNT validation: %u edges in %.1fs (%.0f edges/sec)", totalEdges, timeSeconds,
                             edgesPerSec);
                    m_edgeCountForValidation = 0;
                    m_lastValidationResetTime = lastMovementTime;
                }
#endif
            }
            else if (movementDetected)
            {
                // Wake triggered but no delta yet; preserve ISR timestamp
                lastMovementTime = esp_timer_get_time();
            }

            // Clear PCNT when it gets close to limits to prevent overflow
            if (std::abs(cnt) > 10000)
            {
                pcnt_unit_clear_count(m_pcntUnit);
                m_lastPcntCount = 0;
            }
        }
    }
    // Convert raw x4 edges to logical pulses (TS-590SG Menu 13 setting of 250 pulses/rev):
    // 1000 raw edges -> 250 pulses, so 4 edges per pulse.
    constexpr int edgeDiv = RAW_EDGES_PER_REV / PULSES_PER_REV;

    // Accumulate raw edges across calls. Integer division truncates toward zero,
    // matching the previous consume-in-place loop, but crucially it does NOT remove
    // the whole pulses from m_edgeRemainder here. Pulses are only consumed at the
    // point they are actually applied to a frequency update (see the commit below).
    // This prevents detents from being silently dropped when a wake does not produce
    // a send - e.g. the per-edge wakes (now that the wake ISR is armed) that get
    // rejected by the live-update gate between sends.
    m_edgeRemainder += edgeDelta;
    const int32_t delta = m_edgeRemainder / edgeDiv;


    const int64_t currentTime = esp_timer_get_time();

    // Gesture-end backstop: only a genuine idle window (no new edges for
    // IDLE_TIMEOUT_US) ends the gesture. A bare delta==0 on a single wake must
    // NOT end it - now that the wake ISR fires per edge (H8), delta==0 wakes are
    // common between detents, and treating them as gesture-end churned isTuning
    // and the control lease once per detent. The final-update path (fires at
    // FINAL_UPDATE_DELAY_US, before this backstop) still ends the gesture and
    // flushes the pending pulse when the knob stops with a whole pulse pending.
    static constexpr int64_t IDLE_TIMEOUT_US = 100000; // 100ms
    if ((currentTime - lastMovementTime) > IDLE_TIMEOUT_US)
    {
        // Genuine idle: end the gesture and clear the local tuning flag.
        if (m_isTuning)
        {
            m_isTuning = false;
            m_radioManager->getState().isTuning.store(false);
            // Record the stop time the same way the knob-stopped final-update path
            // does, so post-tuning display suppression is computed from a fresh
            // timestamp instead of a stale one.
            m_radioManager->getState().tuningStopTime.store(currentTime);
            m_cachedTuneVfo = -1;
            // Gesture ended (idle backstop): free the control lease immediately.
            // Owner-scoped release: no-op unless Panel currently owns it.
            m_radioManager->releasePrimaryControl(radio::CommandSource::Panel);
            ESP_LOGD(TAG, "Local tuning stopped (idle)");
        }
        return;
    }

    // Woken without a completed logical pulse (e.g. a per-edge wake between
    // detents, or an empty semaphore-timeout wake). Nothing to send: keep the
    // gesture alive and leave m_edgeRemainder untouched (peek-then-commit, H8)
    // so accumulated edges are preserved for the next update.
    if (delta == 0)
    {
        return;
    }

    // Require minimum encoder steps before sending frequency update (configurable)
    if (std::abs(delta) < CONFIG_ENCODER_MIN_STEPS_THRESHOLD)
    {
        ESP_LOGV(TAG, "Encoder delta too small (%ld < %d), waiting for more steps", delta,
                 CONFIG_ENCODER_MIN_STEPS_THRESHOLD);
        return;
    }

    ESP_LOGD(TAG, "Encoder delta: %ld (PASSED threshold)", (long)delta);

    // Signal user activity to wake display (debounced UIPS1)
    m_radioManager->signalUserActivity();

    const int64_t timeSinceLastMove = currentTime - lastMovementTime;
    const int64_t timeSinceLastUpdate = currentTime - m_lastUpdateTime;

    bool shouldUpdate = false;
    constexpr int64_t liveGateUs = LIVE_UPDATE_INTERVAL_US;

    // Live updates on a steady cadence while turning
    ENCODER_LOGV("Timing check: timeSinceLastUpdate=%lld, liveGateUs=%lld", timeSinceLastUpdate, liveGateUs);
    if (timeSinceLastUpdate >= liveGateUs)
    {
        shouldUpdate = true;
        ENCODER_LOGV("shouldUpdate=true (live gate)");
        auto &state = m_radioManager->getState();
        // Re-assert the shared flag on every live update, not only at gesture start:
        // the IF/RX answer paths and the stuck-tuning watchdog may clear it while this
        // gesture is still running, and it must stay set until the gesture ends here.
        state.isTuning.store(true);
        if (!m_isTuning)
        {
            m_isTuning = true; // Set local tuning flag
            // Latch active VFO at start of turn; remain constant during this turn
            // Active VFO = TX VFO when transmitting, RX VFO when receiving
            const bool isTxActive = state.isTx.load();
            m_cachedTuneVfo = isTxActive ? (int8_t)state.currentTxVfo.load() : (int8_t)state.currentRxVfo.load();
            ENCODER_LOGD("Local tuning started (VFO %c, %s mode)", m_cachedTuneVfo == 1 ? 'B' : 'A',
                         isTxActive ? "TX" : "RX");
        }
    }
    // Condition 2: Send a final update if the knob has stopped turning.
    const int64_t finalDelayUs = FINAL_UPDATE_DELAY_US;
    ENCODER_LOGV("Final timing check: timeSinceLastMove=%lld, finalDelayUs=%lld", timeSinceLastMove, finalDelayUs);
    if (timeSinceLastMove > finalDelayUs)
    {
        shouldUpdate = true;
        ENCODER_LOGV("shouldUpdate=true (final delay)");
        if (m_isTuning)
        {
            m_isTuning = false; // Clear local tuning flag - final update
            // Notify RadioManager that local tuning has stopped
            m_radioManager->getState().isTuning.store(false);
            m_radioManager->getState().tuningStopTime.store(currentTime);
            m_cachedTuneVfo = -1;
            // Knob stopped: free the control lease now instead of waiting for the
            // lease to expire, so remote CAT (N1MM etc.) regains control within one
            // encoder tick. Owner-scoped release: no-op unless Panel currently owns it.
            m_radioManager->releasePrimaryControl(radio::CommandSource::Panel);
            ENCODER_LOGD("Local tuning stopped");
        }
    }

    if (shouldUpdate)
    {
        if (!m_radioManager)
        {
            ESP_LOGE(TAG, "ERROR: m_radioManager is null! ABORTING update");
            return;
        }
        const auto &state = m_radioManager->getState();

        // Snapshot frequently-read radio state once to reduce redundant atomic loads
        const bool isTxActive = state.isTx.load();
        const uint8_t currentRxVfo = state.currentRxVfo.load();
        const uint8_t currentTxVfo = state.currentTxVfo.load();
        const uint64_t vfoAFreq = state.vfoAFrequency.load();
        const uint64_t vfoBFreq = state.vfoBFrequency.load();

        // Determine which VFO is currently active for tuning
        // Active VFO = TX VFO when transmitting, RX VFO when receiving
        const uint8_t fallbackVfo = isTxActive ? currentTxVfo : currentRxVfo;
        const uint8_t latchedVfo =
            (m_cachedTuneVfo >= 0 && m_cachedTuneVfo <= 1) ? static_cast<uint8_t>(m_cachedTuneVfo) : fallbackVfo;
        const bool tuneVfoB = (latchedVfo == 1);
        ENCODER_LOGV(
            "VFO selection: cachedTuneVfo=%d, currentRxVfo=%d, currentTxVfo=%d, isTx=%s, latchedVfo=%d, tuneVfoB=%s",
            static_cast<int>(m_cachedTuneVfo), static_cast<int>(currentRxVfo), static_cast<int>(currentTxVfo),
            isTxActive ? "true" : "false", static_cast<int>(latchedVfo), tuneVfoB ? "true" : "false");

        // If we don't have valid VFO state, skip this tick (no query here)
        if (latchedVfo > 1)
        {
            ESP_LOGE(TAG, "Invalid VFO state: latchedVfo=%d, SKIPPING update", (int)latchedVfo);
            m_lastUpdateTime = currentTime;
            return;
        }
        ENCODER_LOGV("VFO state valid, continuing...");

        const uint64_t currentFrequency = tuneVfoB ? vfoBFreq : vfoAFreq;
        ENCODER_LOGV("Current frequency: %llu Hz (VFO %s)", currentFrequency, tuneVfoB ? "B" : "A");

        [[maybe_unused]] const bool splitActive = (currentRxVfo != currentTxVfo);
        ENCODER_LOGD("Split: %s, RX VFO: %s, TX VFO: %s, Active: %s, Tuning VFO: %s", splitActive ? "ON" : "OFF",
                     currentRxVfo == 0 ? "A" : "B", currentTxVfo == 0 ? "A" : "B", isTxActive ? "TX" : "RX",
                     tuneVfoB ? "B" : "A");

        ENCODER_LOGV("Current base frequency: %llu", currentFrequency);

        // If frequency looks invalid, do not query here; skip this tick
        if (currentFrequency == 0 || currentFrequency < BASE_MIN_FREQUENCY_HZ)
        {
            ESP_LOGE(TAG, "Invalid frequency: %llu Hz (min=%llu), SKIPPING update", currentFrequency,
                     BASE_MIN_FREQUENCY_HZ);
            m_lastUpdateTime = currentTime;
            return;
        }
        ENCODER_LOGV("Frequency valid, continuing...");

        // Convert to display frequency if transverter mode is enabled
        const uint64_t workingFrequency = m_radioManager->baseToDisplayFrequency(currentFrequency);

        ENCODER_LOGV("Working frequency: %llu", workingFrequency);

        // TS-590: fixed step by mode + [FINE], with optional discrete acceleration bands
        const bool fine = state.fineTune;
        const Mode mode = static_cast<Mode>(state.mode.load());
        const int32_t radioStepHz = pickKenwoodStepHz(fine, mode); // hardware step size (no acceleration)
        int32_t cappedStepSize = radioStepHz; // default TS-590
        ENCODER_LOGV("Step calculation: fine=%s, mode=%d, baseStepSize=%ld Hz", fine ? "true" : "false",
                     static_cast<int>(mode), (long)cappedStepSize);
#if CONFIG_ENCODER_ACCEL_ENABLE
        // Calculate windowed speed to choose band
        if (m_lastSampleTimeUs == 0)
            m_lastSampleTimeUs = currentTime - liveGateUs;
        const int64_t dt = currentTime - m_lastSampleTimeUs;
        const float logicalPerSec = (dt > 0) ? (std::abs(delta) * (1000000.0f / (float)dt)) : 0.0f;
        const float rps = logicalPerSec / static_cast<float>(PULSES_PER_REV);
        updateAccelBandDiscrete(rps, currentTime);
        cappedStepSize = selectStepDiscrete(fine, mode);
        m_lastSampleTimeUs = currentTime;
#else
        (void)timeSinceLastMove;
#endif

        const int64_t wholeHz = static_cast<int64_t>(delta) * cappedStepSize;
        ENCODER_LOGV("Frequency change calc: delta=%ld * stepSize=%ld = wholeHz=%lld", static_cast<long>(delta),
                     static_cast<long>(cappedStepSize), wholeHz);

        const int64_t frequencyChange = wholeHz;

        // Prevent underflow when subtracting from frequency
        uint64_t requestedFrequency;
        if (frequencyChange < 0 && static_cast<uint64_t>(-frequencyChange) > workingFrequency)
        {
            // Would underflow - clamp to minimum frequency
            requestedFrequency = BASE_MIN_FREQUENCY_HZ;
            ESP_LOGW(TAG, "Frequency underflow prevented: %llu + %lld clamped to %llu", workingFrequency,
                     frequencyChange, requestedFrequency);
        }
        else
        {
            requestedFrequency = workingFrequency + frequencyChange;
        }

        // Snap to current step grid for clean digit behavior
        uint64_t newFrequency = snapToStepGrid(requestedFrequency, cappedStepSize);

        ENCODER_LOGV("Frequency calculation: working=%llu + change=%lld = requested=%llu, final=%llu", workingFrequency,
                     frequencyChange, requestedFrequency, newFrequency);

        // If using transverter display, bound the display frequency so that the mapped base stays within limits
        const bool transverterEnabled = state.transverter.load(std::memory_order_relaxed);
        const uint64_t transverterOffset = state.transverterOffsetHz.load(std::memory_order_relaxed);
        if (transverterEnabled && transverterOffset > 0)
        {
            const uint64_t off = transverterOffset;
            const bool plus = state.transverterOffsetPlus.load(std::memory_order_relaxed);
            if (off > 0)
            {
                uint64_t minDisp = 0;
                uint64_t maxDisp = UINT64_MAX;
                if (plus)
                {
                    // base = display - off => display >= off + BASE_MIN, <= off + BASE_MAX
                    minDisp = off + BASE_MIN_FREQUENCY_HZ;
                    maxDisp = off + BASE_MAX_FREQUENCY_HZ;
                }
                else
                {
                    // base = display + off => display >= max(BASE_MIN - off, 0), <= BASE_MAX - off (if off <= BASE_MAX)
                    minDisp = (BASE_MIN_FREQUENCY_HZ > off) ? (BASE_MIN_FREQUENCY_HZ - off) : 0ULL;
                    maxDisp = (BASE_MAX_FREQUENCY_HZ > off) ? (BASE_MAX_FREQUENCY_HZ - off) : 0ULL;
                }

                if (newFrequency < minDisp)
                {
                    ENCODER_LOGV("Encoder: clamping display freq up %llu -> %llu (XO mapping)", newFrequency, minDisp);
                    newFrequency = minDisp;
                }
                else if (maxDisp != 0ULL && newFrequency > maxDisp)
                {
                    ENCODER_LOGV("Encoder: clamping display freq down %llu -> %llu (XO mapping)", newFrequency,
                                 maxDisp);
                    newFrequency = maxDisp;
                }
            }
        }

        // Validate and clamp frequency to safe (display) limits
        if (!isValidFrequency(newFrequency, currentFrequency))
        {
            const uint64_t oldFreq = newFrequency;
            newFrequency = clampToValidFrequency(newFrequency, currentFrequency);
            ESP_LOGW(TAG, "Encoder: Clamped frequency %llu -> %llu Hz", oldFreq, newFrequency);
        }

        ENCODER_LOGD("TS-590: delta=%ld, step=%ld Hz, freq=%llu Hz", (long)delta, (long)cappedStepSize, newFrequency);

        ENCODER_LOGV("New frequency: %llu", newFrequency);

        // For non-transverter mode, validate base frequency range
        uint64_t frequencyToSend = newFrequency;
        if (!(transverterEnabled && transverterOffset > 0))
        {
            // Only validate base frequency limits when not using transverter
            if (frequencyToSend < BASE_MIN_FREQUENCY_HZ || frequencyToSend > BASE_MAX_FREQUENCY_HZ)
            {
                ESP_LOGW(TAG, "Encoder: base frequency out of range (%llu). Skipping update.", frequencyToSend);
                m_lastUpdateTime = currentTime;
                return;
            }
        }

        // Commit point: past every early-return validation gate, so this update is
        // now guaranteed to be applied. Consume exactly the whole logical pulses we
        // are applying, leaving any sub-pulse fraction in m_edgeRemainder for the
        // next update. Every early-exit path above leaves m_edgeRemainder intact, so
        // detents accumulated between sends are preserved rather than dropped.
        m_edgeRemainder -= delta * edgeDiv;

        // Send CAT command to set frequency on the appropriate VFO
        if (m_radioManager)
        {
            // Always send base-space frequency to radio - convert from display if needed
            uint64_t freqToSend = m_radioManager->displayToBaseFrequency(frequencyToSend);

#if CONFIG_ENCODER_RADIO_USE_RELATIVE_CMDS
            const uint64_t previousBaseFreq = tuneVfoB ? vfoBFreq : vfoAFreq;
            const bool allowRelative = (!tuneVfoB) && !state.transverter;
            bool usedRelativeCommand = false;
            int64_t totalStepsSent = 0; // Track signed steps sent for cache update
            const int64_t freqDiffHz = static_cast<int64_t>(freqToSend) - static_cast<int64_t>(previousBaseFreq);
            if (allowRelative && delta != 0)
            {
                if (radioStepHz > 0)
                {
                    const int64_t stepsNeeded = freqDiffHz / radioStepHz;
                    const int64_t remainderHz = freqDiffHz % radioStepHz;
                    if (stepsNeeded != 0 && remainderHz == 0)
                    {
                        int64_t stepsRemaining = std::llabs(stepsNeeded);
                        const int64_t stepSign = (stepsNeeded > 0) ? 1 : -1;
                        const char *prefix = (stepsNeeded > 0) ? "UP" : "DN";
                        while (stepsRemaining > 0)
                        {
                            const int32_t chunk = static_cast<int32_t>(std::min<int64_t>(stepsRemaining, 99));
                            char stepCmd[8];
                            snprintf(stepCmd, sizeof(stepCmd), "%s%02d;", prefix, chunk);
                            ENCODER_LOGD("Encoder: sending incremental CAT command %s", stepCmd);
                            m_radioManager->dispatchMessage(m_radioManager->getPanelCATHandler(), stepCmd);
                            stepsRemaining -= chunk;
                            totalStepsSent += stepSign * static_cast<int64_t>(chunk);
                        }
                        if (totalStepsSent != 0)
                        {
                            usedRelativeCommand = true;
                            ENCODER_LOGD("Encoder: used relative commands for %lld radio steps (step=%ld Hz)",
                                         static_cast<long long>(std::llabs(totalStepsSent)),
                                         static_cast<long>(radioStepHz));
                        }
                    }
                    else if (stepsNeeded == 0)
                    {
                        ENCODER_LOGD("Encoder: skipping relative update, computed step count is zero");
                    }
                    else
                    {
                        ENCODER_LOGD("Encoder: relative delta %lld Hz not aligned to %ld Hz step, using absolute",
                                     static_cast<long long>(freqDiffHz), static_cast<long>(radioStepHz));
                    }
                }
                else
                {
                    ENCODER_LOGD("Encoder: invalid radio step (%ld), falling back to absolute",
                                 static_cast<long>(radioStepHz));
                }
            }
            else if (allowRelative && delta == 0)
            {
                ENCODER_LOGD("Encoder: skipping update, delta is zero");
            }

            if (!usedRelativeCommand)
            {
                static thread_local FrequencyFormatter formatter;
                const char* cmd = tuneVfoB ? formatter.formatFB(freqToSend) : formatter.formatFA(freqToSend);
                ENCODER_LOGD("Encoder: sending CAT command %s (freq=%llu Hz)", cmd, freqToSend);
                m_radioManager->dispatchMessage(m_radioManager->getPanelCATHandler(), cmd);
            }
#else
            static thread_local FrequencyFormatter formatter;
            const char* cmd = tuneVfoB ? formatter.formatFB(freqToSend) : formatter.formatFA(freqToSend);
            ENCODER_LOGD("Encoder: sending CAT command %s (freq=%llu Hz)", cmd, freqToSend);
            m_radioManager->dispatchMessage(m_radioManager->getPanelCATHandler(), cmd);
#endif

            // Update local state immediately
            // For relative commands: send UP/DN to radio (efficient) but update cache/display
            // with calculated absolute frequency (accurate). The grace period prevents
            // stale FA answers from overwriting our calculated value.
            // For absolute commands: use the exact frequency we commanded
            uint64_t actualFreqToUpdate = freqToSend;
#if CONFIG_ENCODER_RADIO_USE_RELATIVE_CMDS
            if (usedRelativeCommand)
            {
                const int64_t appliedHz = totalStepsSent * static_cast<int64_t>(radioStepHz);
                actualFreqToUpdate = static_cast<uint64_t>(static_cast<int64_t>(previousBaseFreq) + appliedHz);
                ENCODER_LOGD("Encoder: relative cmd applied %lld Hz (step=%ld), cache freq=%llu",
                             static_cast<long long>(appliedHz), static_cast<long>(radioStepHz), actualFreqToUpdate);
            }
#endif
            if (tuneVfoB)
            {
                m_radioManager->updateVfoBFrequency(actualFreqToUpdate);
            }
            else
            {
                m_radioManager->updateVfoAFrequency(actualFreqToUpdate);
            }

            // Route frequency updates to AI-enabled interfaces (TS-590SG AI behavior)
            // If transverter display mix is enabled, report mixed (display) to USB; else report base
            uint64_t ifaceFreq =
                actualFreqToUpdate; // Use actual frequency (steps-based for relative, exact for absolute)
            // Apply transverter offset for display/USB if enabled via UIXD1
            if (m_radioManager->isTransverterOffsetActive())
            {
                ifaceFreq = m_radioManager->baseToDisplayFrequency(actualFreqToUpdate); // Convert base to display
            }

            // Format frequency command using shared formatter (declared earlier in the function)
            const char* ifaceCmd = tuneVfoB ? formatter.formatFB(ifaceFreq) : formatter.formatFA(ifaceFreq);

            // Always send to display
            m_radioManager->sendToDisplay(ifaceCmd);
            radio::DisplayLatencyProfiler::instance().markEncoderDirectSend();
            // Route to AI-enabled USB interfaces using ForwardingPolicy
            const std::string_view response(ifaceCmd);

            // Check and route to USB CDC0 if AI mode is enabled
            if (radio::ForwardingPolicy::shouldForwardToUsbCdc0(response, state, static_cast<uint64_t>(currentTime)))
            {
                ENCODER_LOGD("Encoder: routing frequency update to USB0: %s", ifaceCmd);
                m_radioManager->sendToSource(radio::CommandSource::UsbCdc0, response);
            }

            // Check and route to USB CDC1 if AI mode is enabled
            if (radio::ForwardingPolicy::shouldForwardToUsbCdc1(response, state, static_cast<uint64_t>(currentTime)))
            {
                ENCODER_LOGD("Encoder: routing frequency update to USB1: %s", ifaceCmd);
                m_radioManager->sendToSource(radio::CommandSource::UsbCdc1, response);
            }
        }

        m_lastUpdateTime = currentTime;
    }
}


bool EncoderHandler::isValidFrequency(const uint64_t frequency, uint64_t currentVfoBaseFreq) const
{
    // Determine display-space valid range considering transverter offset and Kconfig
    uint64_t minHz = BASE_MIN_FREQUENCY_HZ;
    uint64_t maxHz = BASE_MAX_FREQUENCY_HZ;

#ifdef CONFIG_RADIOCORE_EMULATE_TS2000
    // TS-2000 typical 2m band limits for tuning range when emulating
    minHz = 30000;
    maxHz = 440000000ULL;
#endif

    const auto &state = m_radioManager->getState();
    if (state.transverter.load(std::memory_order_relaxed))
    {
        const uint64_t off = state.transverterOffsetHz.load(std::memory_order_relaxed);
        const bool plus = state.transverterOffsetPlus.load(std::memory_order_relaxed);
        if (off > 0)
        {
            // Auto-derive range from current display frequency using the active VFO
            uint64_t currentBase = currentVfoBaseFreq;
            if (currentBase > 0)
            {
                uint64_t currentDisplayFreq =
                    plus ? (currentBase + off) : (currentBase > off ? currentBase - off : 0ULL);
                if (currentDisplayFreq > 0)
                {
                    // Use current display frequency as center, with ±2 MHz range
                    const uint64_t rangeHz = 2000000; // 2 MHz
                    minHz = (currentDisplayFreq > rangeHz) ? (currentDisplayFreq - rangeHz) : 1000000;
                    maxHz = currentDisplayFreq + rangeHz;
                }
            }
        }
    }
    return frequency >= minHz && frequency <= maxHz;
}

uint64_t EncoderHandler::clampToValidFrequency(const uint64_t frequency, uint64_t currentVfoBaseFreq) const
{
    uint64_t minHz = BASE_MIN_FREQUENCY_HZ;
    uint64_t maxHz = BASE_MAX_FREQUENCY_HZ;

#ifdef CONFIG_RADIOCORE_EMULATE_TS2000
    minHz = 30000;
    maxHz = 440000000ULL;
#endif

    const auto &state = m_radioManager->getState();
    if (state.transverter.load(std::memory_order_relaxed))
    {
        const uint64_t off = state.transverterOffsetHz.load(std::memory_order_relaxed);
        const bool plus = state.transverterOffsetPlus.load(std::memory_order_relaxed);
        if (off > 0)
        {
            // Auto-derive range from current display frequency using the active VFO
            uint64_t currentBase = currentVfoBaseFreq;
            if (currentBase > 0)
            {
                uint64_t currentDisplayFreq =
                    plus ? (currentBase + off) : (currentBase > off ? currentBase - off : 0ULL);
                if (currentDisplayFreq > 0)
                {
                    // Use current display frequency as center, with ±2 MHz range
                    const uint64_t rangeHz = 2000000; // 2 MHz
                    minHz = (currentDisplayFreq > rangeHz) ? (currentDisplayFreq - rangeHz) : 1000000;
                    maxHz = currentDisplayFreq + rangeHz;
                }
            }
        }
    }

    if (frequency < minHz)
        return minHz;
    if (frequency > maxHz)
        return maxHz;
    return frequency;
}

int EncoderHandler::pickKenwoodStepHz(bool fine, Mode mode) const
{
    // TS-590SG authentic step sizes per manual:
    // SSB/CW/FSK: 10 Hz normal, 1 Hz with [FINE]
    // AM/FM: 100 Hz normal, 10 Hz with [FINE]
    const bool isAM = (mode == Mode::AM);
    const bool isFM = (mode == Mode::FM);
    if (fine)
    {
        return (isAM || isFM) ? 10 : 1; // [FINE] mode: AM/FM=10Hz, others=1Hz
    }
    else
    {
        return (isAM || isFM) ? 100 : 10; // Normal mode: AM/FM=100Hz, others=10Hz
    }
}

int EncoderHandler::updateAccelBandDiscrete(float rps, int64_t /*nowUs*/)
{
    // Five-band thresholds: 0.3, 0.8, 1.5, 2.5 RPS
    static const float thresholds[4] = {0.30f, 0.80f, 1.50f, 2.50f};
    const float hyst = CONFIG_ENCODER_BAND_HYSTERESIS_PERCENT / 100.0f;

    uint8_t newBand = 0;
    // Determine new band based on speed
    for (int i = 3; i >= 0; --i)
    {
        if (rps >= thresholds[i])
        {
            newBand = i + 1;
            break;
        }
    }

    // Apply hysteresis for downshift to prevent oscillation
    if (newBand < m_accelBand)
    {
        const float downThreshold = thresholds[m_accelBand - 1] * (1.0f - hyst);
        if (rps > downThreshold)
        {
            newBand = m_accelBand; // Stay in current band
        }
    }

    m_accelBand = newBand;
    return m_accelBand;
}

int32_t EncoderHandler::selectStepDiscrete(bool fine, Mode mode) const
{
    const bool isAM = (mode == Mode::AM);
    const bool isFM = (mode == Mode::FM);
    if (fine)
        return (isAM || isFM) ? 10 : 1;

    if (isAM || isFM)
    {
        static const int amfmStep[5] = {100, 250, 500, 1000, 2500};
        return amfmStep[std::min<int>(m_accelBand, 4)];
    }
    else
    {
        static const int ssbStep[5] = {10, 25, 50, 100, 250};
        return ssbStep[std::min<int>(m_accelBand, 4)];
    }
}

uint64_t EncoderHandler::snapToStepGrid(uint64_t frequency, int32_t stepSize) const
{
    if (stepSize <= 1)
        return frequency;
    const uint64_t s = (uint64_t)stepSize;
    const uint64_t rem = frequency % s;
    const uint64_t half = s / 2;
    return (rem >= half) ? (frequency + (s - rem)) : (frequency - rem);
}

void IRAM_ATTR EncoderHandler::wakeIsrHandler(void *arg)
{
    auto *encoder = static_cast<EncoderHandler *>(arg);
    const int64_t currentTime = esp_timer_get_time();
    // Just record last movement time and wake task; PCNT counts are read in task()
    encoder->m_lastMovementTime.store(currentTime);

    // Record encoder activity for panel->display wake signaling (UIPS)
    encoder->m_radioManager->recordEncoderActivity();

    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xSemaphoreGiveFromISR(encoder->m_movementSemaphore, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}
