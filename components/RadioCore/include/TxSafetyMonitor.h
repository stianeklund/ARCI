#pragma once

#include <cstdint>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "RadioState.h"

namespace radio
{
    class RadioManager;
    class RadioTxScheduler;

    /**
     * @brief TX watchdogs: TX timeout recovery, stuck-tuning backstop, IF polling while
     *        transmitting, and the optional manual PS1 keepalive.
     *
     * tx_timeout (1 s tick): a TX held past its timeout is force-released and the radio
     * is sent RX through the panel handler (urgent path), with a direct urgent RX as the
     * fallback. A stale isTuning flag is cleared (shouldClearStuckTuning). While
     * transmitting, IF; is polled every 500 ms unless a fresh IF answer exists, so the
     * RX transition is seen.
     *
     * keepalive (CONFIG_RADIOCORE_MANUAL_KEEPALIVE): repeats the TX timeout check and
     * sends PS1; every 5 s while powered on and not transmitting.
     *
     * RadioManager owns it by value; startTasks() starts it.
     */
    class TxSafetyMonitor
    {
    public:
        // Stuck-tuning threshold. Checked on the 1 s tick, so this is also the worst-case
        // detection latency.
        static constexpr uint64_t STUCK_TUNING_TIMEOUT_US = 1'000'000;

        /**
         * isTuning is normally cleared by the RX/TX0/TX1 Answer paths or the IF P8=RX
         * branch, but a missed or raced Answer can leave it set forever, and then
         * ForwardingPolicy's tuning suppression blocks IF/FA/FB updates to the display.
         * True when isTuning is set, the radio is not transmitting, and no encoder
         * activity was seen for over STUCK_TUNING_TIMEOUT_US. Pure.
         */
        static bool shouldClearStuckTuning(const RadioState &state, uint64_t nowUs);

        // rm: state, emergency RX dispatch, routing and the control lease.
        // radioTx: the paced IF; poll, keepalive PS1; and the urgent RX fallback.
        TxSafetyMonitor(RadioManager &rm, RadioTxScheduler &radioTx);
        ~TxSafetyMonitor();

        TxSafetyMonitor(const TxSafetyMonitor &) = delete;
        TxSafetyMonitor &operator=(const TxSafetyMonitor &) = delete;
        TxSafetyMonitor(TxSafetyMonitor &&) = delete;
        TxSafetyMonitor &operator=(TxSafetyMonitor &&) = delete;

        // Starts the tasks. ESP_FAIL when one cannot be created; nothing is left running.
        esp_err_t start();
        // Deletes the tasks that are running.
        void stop();

    private:
        static void txTimeoutTask(void *pvParameters);
        [[noreturn]] void txTimeoutLoop();
        static void keepaliveTask(void *pvParameters);
        [[noreturn]] void keepaliveLoop();

        // Force-releases a timed-out TX and returns the radio to RX. who names the
        // calling task in the log.
        void recoverTxTimeout(uint64_t nowUs, const char *who);

        RadioManager &rm_;
        RadioTxScheduler &radioTx_;
        TaskHandle_t txTimeoutTaskHandle_ = nullptr;
        TaskHandle_t keepaliveTaskHandle_ = nullptr;

        static constexpr const char *TAG = "TxSafety";
    };

} // namespace radio
