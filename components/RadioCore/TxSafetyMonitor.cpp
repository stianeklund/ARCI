#include "TxSafetyMonitor.h"

#include <cstdint>
#include "RadioManager.h"
#include "RadioTxScheduler.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "sdkconfig.h"

namespace radio
{

    TxSafetyMonitor::TxSafetyMonitor(RadioManager &rm, RadioTxScheduler &radioTx) : rm_(rm), radioTx_(radioTx) {}

    TxSafetyMonitor::~TxSafetyMonitor() { stop(); }

    esp_err_t TxSafetyMonitor::start()
    {
        // ESP-IDF's xTaskCreate takes the stack depth in bytes (not StackType_t words).
        constexpr uint32_t TX_TIMEOUT_STACK_BYTES = 4096;
        ESP_LOGD(TAG, "Starting TX timeout monitoring task (stack=%lu bytes)",
                 static_cast<unsigned long>(TX_TIMEOUT_STACK_BYTES));
        if (xTaskCreate(txTimeoutTask, "tx_timeout", TX_TIMEOUT_STACK_BYTES, this, 5, &txTimeoutTaskHandle_) != pdPASS)
        {
            ESP_LOGE(TAG, "Failed to create TX timeout task");
            txTimeoutTaskHandle_ = nullptr;
            return ESP_FAIL;
        }

#ifdef CONFIG_RADIOCORE_MANUAL_KEEPALIVE
        ESP_LOGI(TAG, "Starting manual keepalive task (interval: %dms)", CONFIG_RADIOCORE_MANUAL_KEEPALIVE_TIME);
        if (xTaskCreate(keepaliveTask, "keepalive", 4096, this, 4, &keepaliveTaskHandle_) != pdPASS)
        {
            ESP_LOGE(TAG, "Failed to create keepalive task");
            keepaliveTaskHandle_ = nullptr;
            stop();
            return ESP_FAIL;
        }
#endif
        return ESP_OK;
    }

    void TxSafetyMonitor::stop()
    {
        if (txTimeoutTaskHandle_ != nullptr)
        {
            ESP_LOGI(TAG, "Terminating TX timeout monitoring task");
            vTaskDelete(txTimeoutTaskHandle_);
            txTimeoutTaskHandle_ = nullptr;
        }
        if (keepaliveTaskHandle_ != nullptr)
        {
            ESP_LOGI(TAG, "Terminating manual keepalive task");
            vTaskDelete(keepaliveTaskHandle_);
            keepaliveTaskHandle_ = nullptr;
        }
    }

    bool TxSafetyMonitor::shouldClearStuckTuning(const RadioState &state, const uint64_t nowUs)
    {
        if (!state.isTuning.load(std::memory_order_relaxed))
        {
            return false;
        }
        if (state.isTx.load(std::memory_order_relaxed))
        {
            return false; // Actively transmitting (e.g. TX_MODE_TUNE): not stuck
        }
        const uint64_t lastActivity = state.lastEncoderActivityTime.load(std::memory_order_relaxed);
        // The encoder ISR can stamp activity after the caller sampled nowUs; that is
        // fresh activity, and the unsigned subtraction below would wrap and clear a live tune.
        if (lastActivity >= nowUs)
        {
            return false;
        }
        return (nowUs - lastActivity) > STUCK_TUNING_TIMEOUT_US;
    }

    void TxSafetyMonitor::recoverTxTimeout(const uint64_t nowUs, const char *who)
    {
        RadioState &state = rm_.getState();
        if (!state.isTxTimedOut(nowUs))
        {
            return;
        }
        ESP_LOGW(TAG, "TX timeout detected by %s (owner: %d), force releasing TX", who, state.getTxOwner());
        if (!state.forceReleaseTx(nowUs))
        {
            return;
        }
        ESP_LOGW(TAG, "TX timeout recovery (%s): issuing emergency RX command", who);
        // dispatchMessage runs this through handleRX, which sends "RX;" via the urgent
        // path (front of queue, direct write when the paced queue is full), so a full
        // queue cannot swallow this emergency RX. The fallback below only covers dispatch
        // itself failing (lock timeout, or the handler rejecting the command). It uses the
        // same urgent path, so the RX barrier also cancels queued TX.
        if (!rm_.dispatchMessage(rm_.getPanelCATHandler(), "RX;"))
        {
            ESP_LOGW(TAG, "Emergency RX fallback (%s): urgent send", who);
            radioTx_.sendUrgent("RX;");
            rm_.sendToSource(CommandSource::UsbCdc0, "RX;");
            rm_.sendToSource(CommandSource::UsbCdc1, "RX;");
            rm_.sendToSource(CommandSource::Display, "RX;");
        }
        rm_.forceReleasePrimaryControl();
    }

    void TxSafetyMonitor::txTimeoutTask(void *pvParameters)
    {
        static_cast<TxSafetyMonitor *>(pvParameters)->txTimeoutLoop();
    }

    void TxSafetyMonitor::txTimeoutLoop()
    {
        ESP_LOGD(TAG, "TX timeout monitoring task started (check interval: 1s)");

        const TickType_t interval = pdMS_TO_TICKS(1000); // Check every 1 second for faster recovery
        RadioState &state = rm_.getState();

        // Warn only when free stack drops below this floor; new minima above it are diagnostics.
        constexpr uint32_t TX_TIMEOUT_STACK_WARN_FLOOR_BYTES = 512;
        uint32_t minWatermark = UINT32_MAX;
        uint64_t lastTxPollTime = 0;
        while (true)
        {
            vTaskDelay(interval);

            const uint64_t currentTime = esp_timer_get_time();

#if (INCLUDE_uxTaskGetStackHighWaterMark == 1)
            if (const uint32_t watermark = uxTaskGetStackHighWaterMark(nullptr); watermark < minWatermark)
            {
                minWatermark = watermark;
                // ESP-IDF's uxTaskGetStackHighWaterMark reports bytes, not StackType_t words.
                if (watermark < TX_TIMEOUT_STACK_WARN_FLOOR_BYTES)
                {
                    ESP_LOGW(TAG, "tx_timeout stack low: %lu bytes free (floor %lu)",
                             static_cast<unsigned long>(watermark),
                             static_cast<unsigned long>(TX_TIMEOUT_STACK_WARN_FLOOR_BYTES));
                }
                else
                {
                    ESP_LOGD(TAG, "tx_timeout stack watermark: %lu bytes", static_cast<unsigned long>(watermark));
                }
            }
#endif

            recoverTxTimeout(currentTime, "tx_timeout");

            // Stuck-tuning watchdog (backstop for the RX/TX0/TX1 Answer paths and the IF
            // P8=RX branch, which normally clear isTuning). Self-limiting: clearing
            // isTuning makes shouldClearStuckTuning() false on the next iteration, so the
            // warning needs no separate rate limit.
            // Fresh timestamp: currentTime was sampled before the TX-timeout handling above.
            if (shouldClearStuckTuning(state, esp_timer_get_time()))
            {
                ESP_LOGW(TAG, "Stuck isTuning flag cleared (no encoder activity for >1s, not transmitting)");
                state.isTuning.store(false);
                state.tuningStopTime.store(0);
            }

            // Poll IF status frequently while TX is active to detect RX transition promptly
            // Display expects RX confirmation within ~2s, so poll every 500ms
            if (state.isTx.load())
            {
                constexpr uint64_t pollIntervalUs = 500000ULL; // 500ms between polls
                if (currentTime - lastTxPollTime > pollIntervalUs)
                {
                    const bool freshIf = state.commandCache.isFresh("IF", currentTime, 400000ULL);
                    if (!freshIf)
                    {
                        ESP_LOGD(TAG, "TX active: polling radio status for RX transition");
                        // Send straight to the paced radio-TX path, not through dispatch:
                        // handleLocalQueryStandard's TX-mode optimization would just return
                        // cached state without querying the radio, so we'd never detect the
                        // RX transition. The paced path keeps the min gap, the power-off gate
                        // and wire-time error attribution.
                        state.queryTracker.recordQuery("IF", currentTime);
                        radioTx_.send("IF;");
                    }
                    lastTxPollTime = currentTime;
                }
            }
            else
            {
                lastTxPollTime = 0;
            }
        }
    }

#ifdef CONFIG_RADIOCORE_MANUAL_KEEPALIVE
    void TxSafetyMonitor::keepaliveTask(void *pvParameters)
    {
        static_cast<TxSafetyMonitor *>(pvParameters)->keepaliveLoop();
    }

    void TxSafetyMonitor::keepaliveLoop()
    {
        ESP_LOGI(TAG, "Manual keepalive task started (interval: %dms)", CONFIG_RADIOCORE_MANUAL_KEEPALIVE_TIME);

        const TickType_t interval = pdMS_TO_TICKS(CONFIG_RADIOCORE_MANUAL_KEEPALIVE_TIME);
        const RadioState &state = rm_.getState();

        uint64_t lastPsKeepalive = 0;
        while (true)
        {
            vTaskDelay(interval);

            const uint64_t currentTime = esp_timer_get_time();

            // Redundant TX timeout check for safety
            recoverTxTimeout(currentTime, "keepalive");

            // Only send PS1; if interface is powered on and radio not actively transmitting
            if (!state.isTx.load() && state.powerOn.load())
            {
                if (currentTime - lastPsKeepalive >= 5000000ULL)
                { // 5s spacing
                    ESP_LOGV(TAG, "Sending manual keepalive PS1; to radio");
                    radioTx_.send("PS1;");
                    lastPsKeepalive = currentTime;
                }
            }
            else
            {
                lastPsKeepalive = currentTime;
            }
        }
    }
#endif

} // namespace radio
