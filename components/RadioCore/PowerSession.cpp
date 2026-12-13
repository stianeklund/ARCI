#include "PowerSession.h"

#include <cstdio>
#include <string_view>
#include "BandTunerPolicy.h"
#include "NvsManager.h"
#include "RadioTxScheduler.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

namespace radio
{

    PowerSession::PowerSession(const RadioState &state, RadioTxScheduler &radioTx, BandTunerPolicy &bandTuner) :
        state_(state), radioTx_(radioTx), bandTuner_(bandTuner)
    {
    }

    bool PowerSession::onRadioPowerOn(const bool interfaceTurnedOn)
    {
        if (!powerOnLatch_.onRadioPowerOn(interfaceTurnedOn))
        {
            return false;
        }
        requestBootSync();
        return true;
    }

    void PowerSession::requestBootSync()
    {
        if (!state_.powerOn.load())
        {
            return;
        }
        bootSyncRequests_.fetch_add(1, std::memory_order_relaxed);
#ifndef CONFIG_RUN_UNIT_TESTS
        if (!bootSyncGate_.requestRun())
        {
            const uint64_t nowUs = esp_timer_get_time();
            if (nowUs - lastRerunLogUs_ > 1'000'000) // at most once per second
            {
                lastRerunLogUs_ = nowUs;
                ESP_LOGI(TAG, "Boot sequence in progress: re-run requested");
            }
            return;
        }

        // Background task for non-blocking paced command sending
        const BaseType_t result = xTaskCreate(bootSequenceTask, "boot_seq",
                                              4096, // sendBackground + logging + NVS save
                                              this,
                                              5, // lower priority: the sync can happen in the background
                                              nullptr);
        if (result != pdPASS)
        {
            ESP_LOGW(TAG, "Failed to create boot sequence task");
            bootSyncGate_.abandon();
        }
#endif
    }

    void PowerSession::bootSequenceTask(void *pvParameters)
    {
        auto *self = static_cast<PowerSession *>(pvParameters);
        do
        {
            self->bootSyncGate_.beginRun();
            self->runBootSync();
        } while (self->bootSyncGate_.finishRun());
        vTaskDelete(nullptr); // Self-delete when done
    }

    void PowerSession::runBootSync()
    {
        // Pacing: the radio-TX drainer is the rate limiter. It spaces wire writes by
        // RadioTxScheduler::MIN_GAP_US so the TS-590SG never sees commands faster than it
        // can process them (otherwise it answers ?;). This task enqueues ~137 commands, far
        // more than RadioTxScheduler::QUEUE_DEPTH, so every send goes through
        // sendBackground: it waits for queue headroom and always leaves
        // RadioTxScheduler::INTERACTIVE_RESERVE slots free, so the burst follows the drain
        // rate instead of filling the queue, and CAT client / panel traffic is not dropped
        // while the sync is in flight.
        //
        // Returns false once the interface has powered off mid-sequence. A drop while
        // still powered (validation, or a queue filled by a racing producer) does not
        // abort the sequence.
        const auto sendWhilePowered = [this](const std::string_view command) {
            return radioTx_.sendBackground(command) || state_.powerOn.load();
        };
        bool poweredOn = true;

        const uint64_t bootStartUs = esp_timer_get_time();
        ESP_LOGI(TAG, "Boot sync started (%zu core + %zu common + %zu EX queries)", BOOT_SEQUENCE_SIZE,
                 BOOT_PHASE2_CMD_COUNT, EX_MENU_COUNT);

        // Transverter state first: TX/RX frequency handling depends on it, so it must be
        // known before the bulk queries below. Its EX menus are skipped in phase 2 when
        // this sync ran, so each is queried once per power-on.
        const bool transverterSynced = syncTransverterMenuSettings();

        // Apply the saved per-band ATU policy now that the radio is on (it is skipped
        // while powered off, so the policy reaches the radio on every power-on).
        bandTuner_.applyCurrentBandTunerSetting();

        // Phase 1: core state queries
        for (size_t i = 0; poweredOn && i < BOOT_SEQUENCE_SIZE; i++)
        {
            if (*bootSequence_[i] == '\0')
                break;
            poweredOn = sendWhilePowered(bootSequence_[i]);
        }

        // Phase 2: common programmer commands + all 100 EX menu queries
        for (size_t i = 0; poweredOn && i < BOOT_PHASE2_CMD_COUNT; i++)
        {
            poweredOn = sendWhilePowered(bootPhase2Commands_[i]);
        }

        char exCmd[12]; // "EXnnn0000;" + null
        for (size_t i = 0; poweredOn && i < EX_MENU_COUNT; i++)
        {
            if (transverterSynced && isTransverterSyncExMenu(i))
                continue; // Already queried by syncTransverterMenuSettings above
            snprintf(exCmd, sizeof(exCmd), "EX%03u0000;", static_cast<unsigned>(i));
            poweredOn = sendWhilePowered(exCmd);
        }

        if (poweredOn)
        {
            // Wait for final responses to be processed before saving
            vTaskDelay(pdMS_TO_TICKS(500));

            // Save verified EX menu state to NVS
            esp_err_t saveErr = ESP_ERR_INVALID_STATE; // no NvsManager wired
            if (nvs_ != nullptr)
            {
                saveErr = nvs_->saveExtendedMenu();
            }

            const auto elapsedMs = static_cast<unsigned long long>((esp_timer_get_time() - bootStartUs) / 1000);
            if (saveErr == ESP_OK)
            {
                ESP_LOGI(TAG, "Boot sync done in %llu ms; EX menu saved", elapsedMs);
            }
            else
            {
                ESP_LOGW(TAG, "Boot sync done in %llu ms; EX menu not saved: %s", elapsedMs,
                         esp_err_to_name(saveErr));
            }
        }
        else
        {
            // Stop feeding the RRC-1258 (traffic after a user power-off wakes it back up)
            // and skip the save: the EX menu was not fully re-read from the radio.
            ESP_LOGI(TAG, "Boot sequence aborted: interface powered off, skipping EX menu NVS save");
        }
    }

    bool PowerSession::syncTransverterMenuSettings() const
    {
        // Only sync when powered on, keepAlive set, and radio connected
        const bool connected = state_.radioConnected.load();
        if (!state_.powerOn.load() || !state_.keepAlive.load() || !connected)
        {
            ESP_LOGD(TAG, "Skip transverter menu sync: powerOn=%d keepAlive=%d connected=%d",
                     (int)state_.powerOn.load(), (int)state_.keepAlive.load(), (int)connected);
            return false;
        }
        ESP_LOGD(TAG, "Synchronizing transverter-related menu settings with radio");

        // Query critical transverter-related menu settings (EX056 transverter enable,
        // EX059/EX060 HF/VHF linear amplifier control, EX085 DRV connector function).
        // The radio-TX drainer paces the wire rate; sendBackground keeps this burst out
        // of the interactive reserve and stops sending if the interface powers off.
        char exCmd[12]; // "EXnnn0000;" + null
        for (const uint8_t menu : TRANSVERTER_SYNC_EX_MENUS)
        {
            snprintf(exCmd, sizeof(exCmd), "EX%03u0000;", static_cast<unsigned>(menu));
            radioTx_.sendBackground(exCmd);
        }
        radioTx_.sendBackground("XO;"); // XO: Transverter offset frequency and direction
        radioTx_.sendBackground("AN;"); // AN: Antenna configuration

        ESP_LOGD(TAG, "Transverter menu synchronization commands sent");
        return true;
    }

    void PowerSession::powerOffTask(void *pvParameters)
    {
        auto *radioTx = static_cast<RadioTxScheduler *>(pvParameters);
        // Send PS0 three times with pacing to ensure the radio actually powers off.
        // The TS-590SG may drop commands during busy periods.
        //
        // These sends go through RadioTxScheduler (the paced path to the radio UART)
        // rather than a command handler's serial parameter. In production both reach
        // the same UART, but a test harness that injects a mock ISerialChannel into the
        // handler will NOT observe these PS0; frames.
        for (int i = 0; i < POWER_OFF_REPEATS; ++i)
        {
            radioTx->send("PS0;");
            if (i < POWER_OFF_REPEATS - 1)
            {
                vTaskDelay(pdMS_TO_TICKS(50));
            }
        }
        vTaskDelete(nullptr);
    }

    void PowerSession::sendPowerOffAsync() const
    {
#ifndef CONFIG_RUN_UNIT_TESTS
        const BaseType_t result = xTaskCreate(powerOffTask, "ps_off", 3072, &radioTx_,
                                              6, // slightly above boot pacing so power-off completes promptly
                                              nullptr);
        if (result == pdPASS)
        {
            return;
        }
        // Never lose the power-off: queue the repeats inline. send() only enqueues (no
        // sleep under the dispatch lock); the drainer still paces them.
        ESP_LOGE(TAG, "Failed to create power-off task; queueing PS0 inline");
#endif
        // Unit tests send inline without inter-command delays.
        for (int i = 0; i < POWER_OFF_REPEATS; ++i)
        {
            radioTx_.send("PS0;");
        }
    }

} // namespace radio
