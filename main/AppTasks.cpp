#include "App.h"

#include "../components/CommandHandlers/include/BaseCommandHandler.h"
#include "../components/CommandHandlers/include/InterfaceSystemCommandHandler.h"
#include "DisplayLatencyProfiler.h"
#include "UsbCdc.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"

#include <cstdio>
#include <string>

namespace {
constexpr const char *TAG = "ARCI";
constexpr uint32_t INGRESS_DRAIN_BATCH =
    32; // frames per pass before yielding so idle (and its watchdog) gets CPU under a flood
} // namespace

void App::usbTask()
{
    ESP_LOGD(TAG, "USB task started");
    uint32_t messageCount = 0;
    constexpr uint32_t STACK_CHECK_INTERVAL = 1000;               // Check every 1000 messages
    constexpr UBaseType_t STACK_LOW_THRESHOLD = 1024;             // Warn if < 1KB free
    constexpr TickType_t WDT_TIMEOUT_TICKS = pdMS_TO_TICKS(4000); // 4s < 5s WDT timeout

    // Register with task watchdog
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));

    while (true) {
        // Reset watchdog at start of each iteration
        esp_task_wdt_reset();

        // Wait for a message from USB with timeout for WDT
        if (xSemaphoreTake(usbMessageReadySem_, WDT_TIMEOUT_TICKS) == pdTRUE) {
            // Event-driven: callback fired, drain all available data
            bool moreData = true;
            while (moreData) {
                // The batch cap plus one-tick yield below is what keeps the idle
                // task (also monitored by the TWDT) scheduled under sustained ingress.
                uint32_t processed = 0;
                while (processed < INGRESS_DRAIN_BATCH) {
                    // Feed per frame: one dispatch can wait up to 2 s on the dispatch lock.
                    esp_task_wdt_reset();
                    const auto messageResult = usbSerial_.getMessageView();
                    if (messageResult.first != ESP_OK || messageResult.second.empty()) {
                        moreData = false; // no more data in CDC ring
                        break;
                    }
                    ++processed;
                    ESP_LOGV(TAG, "USB message received: %.*s", static_cast<int>(messageResult.second.length()),
                             messageResult.second.data());
                    // dispatchMessage internally uses dispatchMutex_ for serialization - no global mutex needed.
                    // On lock timeout, reply "?;" so the host sees a defined CAT error instead of silence.
                    if (radioManager_.dispatchMessageEx(radioManager_.getLocalCATHandler(), messageResult.second) ==
                        radio::DispatchOutcome::LockTimeout) {
                        usbSerial_.sendMessage("?;");
                    }

                    // Periodic stack watermark monitoring
                    if (++messageCount % STACK_CHECK_INTERVAL == 0) {
                        const UBaseType_t watermark = uxTaskGetStackHighWaterMark(NULL);
                        if (watermark < STACK_LOW_THRESHOLD) {
                            ESP_LOGW(TAG, "usb_task stack low: %u bytes free (consider increasing stack size)",
                                     watermark);
                        }
                        ESP_LOGD(TAG, "usb_task stack watermark: %u bytes free", watermark);
                    }
                }
                if (moreData) {
                    vTaskDelay(1); // give idle/lower-priority tasks a tick before the next batch
                }
            }
        }
    }
}

void App::usb2Task()
{
    ESP_LOGD(TAG, "USB2 task started");
    uint32_t messageCount = 0;
    constexpr uint32_t STACK_CHECK_INTERVAL = 1000;               // Check every 1000 messages
    constexpr UBaseType_t STACK_LOW_THRESHOLD = 1024;             // Warn if < 1KB free
    constexpr TickType_t WDT_TIMEOUT_TICKS = pdMS_TO_TICKS(4000); // 4s < 5s WDT timeout

    // Register with task watchdog
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));

    while (true) {
        // Reset watchdog at start of each iteration
        esp_task_wdt_reset();

        // Wait for a message from USB CDC instance 1 with timeout for WDT
        if (xSemaphoreTake(usb2MessageReadySem_, WDT_TIMEOUT_TICKS) == pdTRUE) {
            // Event-driven: callback fired, drain all available data (quiet logs)
            bool moreData = true;
            while (moreData) {
                // The batch cap plus one-tick yield below is what keeps the idle
                // task (also monitored by the TWDT) scheduled under sustained ingress.
                uint32_t processed = 0;
                while (processed < INGRESS_DRAIN_BATCH) {
                    // Feed per frame: one dispatch can wait up to 2 s on the dispatch lock.
                    esp_task_wdt_reset();
                    const auto messageResult = usb2Serial_.getMessageView();
                    if (messageResult.first != ESP_OK || messageResult.second.empty()) {
                        moreData = false; // no more data in CDC ring
                        break;
                    }
                    ++processed;
                    ESP_LOGV(TAG, "USB2 message received: %.*s", static_cast<int>(messageResult.second.length()),
                             messageResult.second.data());
                    // dispatchMessage internally uses dispatchMutex_ for serialization - no global mutex needed.
                    // On lock timeout, reply "?;" so the host sees a defined CAT error instead of silence.
                    if (usb2CatHandler_) {
                        if (radioManager_.dispatchMessageEx(*usb2CatHandler_, messageResult.second) ==
                            radio::DispatchOutcome::LockTimeout) {
                            usb2Serial_.sendMessage("?;");
                        }
                    }

                    // Periodic stack watermark monitoring
                    if (++messageCount % STACK_CHECK_INTERVAL == 0) {
                        const UBaseType_t watermark = uxTaskGetStackHighWaterMark(NULL);
                        if (watermark < STACK_LOW_THRESHOLD) {
                            ESP_LOGW(TAG, "usb2_task stack low: %u bytes free (consider increasing stack size)",
                                     watermark);
                        }
                        ESP_LOGD(TAG, "usb2_task stack watermark: %u bytes free", watermark);
                    }
                }
                if (moreData) {
                    vTaskDelay(1); // give idle/lower-priority tasks a tick before the next batch
                }
            }
        }
    }
}

void App::radioTask()
{
    ESP_LOGD(TAG, "Radio task started");
    constexpr TickType_t WDT_TIMEOUT_TICKS = pdMS_TO_TICKS(4000); // 4s < 5s WDT timeout

    // Register with task watchdog
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));

    while (true) {
        // Reset watchdog at start of each iteration
        esp_task_wdt_reset();

        if (xSemaphoreTake(radioMessageReadySem_, WDT_TIMEOUT_TICKS) == pdTRUE) {
            bool moreData = true;
            while (moreData) {
                // The batch cap plus one-tick yield below is what keeps the idle
                // task (also monitored by the TWDT) scheduled under sustained ingress.
                uint32_t processed = 0;
                while (processed < INGRESS_DRAIN_BATCH) {
                    // Feed per frame: a dispatch plus its lock-timeout retry can take ~4 s.
                    esp_task_wdt_reset();
                    if (!radioSerial_.hasMessage()) {
                        moreData = false;
                        break;
                    }
                    const auto messageResult = radioSerial_.getMessageView();
                    if (messageResult.first != ESP_OK || messageResult.second.empty()) {
                        continue;
                    }
                    ++processed;

                    ESP_LOGV(TAG, "Radio: '%.*s'", static_cast<int>(messageResult.second.length()),
                             messageResult.second.data());

                    // Dispatch to command handlers. Unlike client interfaces, a dropped radio
                    // answer means our cached state silently misses an update, so retry once
                    // on lock timeout before falling back to raw forwarding.
                    // (messageResult.second stays valid across the delay: getMessageView copies
                    // into a consumer-owned buffer that is only overwritten on the next call.)
                    auto outcome =
                        radioManager_.dispatchMessageEx(radioManager_.getRemoteCATHandler(), messageResult.second);
                    if (outcome == radio::DispatchOutcome::LockTimeout) {
                        esp_task_wdt_reset();
                        vTaskDelay(pdMS_TO_TICKS(15));
                        outcome =
                            radioManager_.dispatchMessageEx(radioManager_.getRemoteCATHandler(), messageResult.second);
                        if (outcome == radio::DispatchOutcome::LockTimeout) {
                            ESP_LOGW(TAG,
                                     "Radio answer not state-processed (dispatch lock timeout), forwarding raw: "
                                     "%.*s",
                                     static_cast<int>(messageResult.second.length()), messageResult.second.data());
                        }
                    }
                    const bool wasHandled = (outcome == radio::DispatchOutcome::Handled);

                    // Forward to USB if not handled by a command handler
                    if (!wasHandled && radioManager_.shouldForwardTo(radio::CatPort::UsbCdc0, messageResult.second)) {
                        usbSerial_.sendMessage(messageResult.second);
                    }

                    // Forward to Display (tuning suppression handled by ForwardingPolicy)
                    if (!wasHandled && radioManager_.shouldForwardTo(radio::CatPort::Display, messageResult.second)) {
                        // Block bare query commands (3 chars like "FA;") except RX/TX status notifications
                        const bool isStatusNotification =
                            messageResult.second.size() >= 2 &&
                            ((messageResult.second[0] == 'R' && messageResult.second[1] == 'X') ||
                             (messageResult.second[0] == 'T' && messageResult.second[1] == 'X'));
                        const bool isBareQuery = messageResult.second.length() == 3 && messageResult.second[2] == ';' &&
                                                 !isStatusNotification;

                        if (!isBareQuery) {
                            // The display sink honours UIDE0 and undoes the dedup commit
                            // made by shouldForwardTo() when the frame does not arrive.
                            radioManager_.sendToDisplay(messageResult.second);
                        }
                    }
                }
                if (moreData) {
                    vTaskDelay(1); // give idle/lower-priority tasks a tick before the next batch
                }
            }
        }
    }
}

void App::displayTask()
{
    ESP_LOGD(TAG, "Display task started");
    constexpr TickType_t WDT_TIMEOUT_TICKS = pdMS_TO_TICKS(4000); // 4s < 5s WDT timeout

    // Register with task watchdog
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));

    while (true) {
        // Reset watchdog at start of each iteration
        esp_task_wdt_reset();

        // Wait for a message from the display with timeout for WDT
        if (xSemaphoreTake(displayMessageReadySem_, WDT_TIMEOUT_TICKS) == pdTRUE) {
            bool moreData = true;
            while (moreData) {
                // The batch cap plus one-tick yield below is what keeps the idle
                // task (also monitored by the TWDT) scheduled under sustained ingress.
                uint32_t processed = 0;
                while (processed < INGRESS_DRAIN_BATCH) {
                    // Feed per frame: a dispatch plus its lock-timeout retry can take ~4 s.
                    esp_task_wdt_reset();
                    if (!displaySerial_.hasMessage()) {
                        moreData = false;
                        break;
                    }
                    const auto [fst, snd] = displaySerial_.getMessageView();
                    if (fst != ESP_OK || snd.empty()) {
                        continue;
                    }
                    ++processed;

                    ESP_LOGD(TAG, "Display message received: '%.*s'", static_cast<int>(snd.length()), snd.data());

                    // Handle display status responses (UIPS/UIPT) before standard CAT dispatch
                    if (snd.length() >= 5 && snd[0] == 'U' && snd[1] == 'I') {
                        if (snd[2] == 'P' && snd[3] == 'S' && snd.length() >= 6) {
                            // UIPS<n>; - Display awake state (0=asleep, 1=awake)
                            const bool awake = (snd[4] == '1');
                            radioManager_.setDisplayAwake(awake);
                            continue; // Don't forward to CAT dispatcher
                        } else if (snd[2] == 'P' && snd[3] == 'T' && snd.length() >= 6) {
                            // UIPT<n>; - Display screensaver timeout in minutes
                            // Parse number (could be 0, 5, 10, 15, 30)
                            int timeout = 0;
                            for (size_t i = 4; i < snd.length() && snd[i] != ';'; ++i) {
                                if (snd[i] >= '0' && snd[i] <= '9') timeout = timeout * 10 + (snd[i] - '0');
                            }
                            radioManager_.setDisplayScreensaverTimeout(static_cast<uint8_t>(timeout));
                            continue; // Don't forward to CAT dispatcher
                        }
                    }

                    // dispatchMessage internally uses dispatchMutex_ for serialization - no global mutex needed.
                    // Display messages have no raw-forward fallback; retry once on lock timeout,
                    // then log a WARNING so the drop is visible instead of silent.
                    // (snd stays valid across the delay: getMessageView copies into a
                    // consumer-owned buffer only overwritten on the next call.)
                    if (displayCatHandler_) {
                        auto outcome = radioManager_.dispatchMessageEx(*displayCatHandler_, snd);
                        if (outcome == radio::DispatchOutcome::LockTimeout) {
                            esp_task_wdt_reset();
                            vTaskDelay(pdMS_TO_TICKS(15));
                            outcome = radioManager_.dispatchMessageEx(*displayCatHandler_, snd);
                            if (outcome == radio::DispatchOutcome::LockTimeout) {
                                ESP_LOGW(TAG, "Display message not processed (dispatch lock timeout): %.*s",
                                         static_cast<int>(snd.length()), snd.data());
                            }
                        }
                    }
                }
                if (moreData) {
                    vTaskDelay(1); // give idle/lower-priority tasks a tick before the next batch
                }
            }
        }
    }
}

void App::mainTask()
{
    ESP_LOGD(TAG, "Main task started");
    uint8_t lastOnOffState = 255;
    uint64_t lastAiEnforceUs = 0;  // throttle AI enforcement
    bool aiMismatchWarned = false; // W once per mismatch run; reset when the radio matches again
    // Periodic PS0; emulation when radio is OFF and CDC connected (TS-590SG behavior)
    uint64_t lastPs0Usb0Us = 0;
    uint64_t lastPs0Usb1Us = 0;
    uint64_t lastProfilerLogUs = 0; // Display latency profiler logging
    uint8_t exRefreshIndex = 0;     // Lazy EX menu refresh position
    uint64_t lastExRefreshUs = 0;
#if CONFIG_SOC_WIFI_SUPPORTED && defined(CONFIG_TCP_CAT_BRIDGE_ENABLE)
    uint64_t lastBridgeCheckUs = 0;
    constexpr uint64_t BRIDGE_CHECK_INTERVAL_US = 2'000'000; // start/restart latency after WiFi is up
#endif

    // Register with task watchdog
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));

    while (true) {
        // Reset watchdog at start of each iteration
        esp_task_wdt_reset();

#if CONFIG_SOC_WIFI_SUPPORTED && defined(CONFIG_TCP_CAT_BRIDGE_ENABLE)
        if (const uint64_t nowUs = esp_timer_get_time(); nowUs - lastBridgeCheckUs >= BRIDGE_CHECK_INTERVAL_US) {
            startStoppedTcpBridges();
            lastBridgeCheckUs = nowUs;
        }
#endif

        auto &state = radioManager_.getState();
        const uint8_t currentOnOffState = radioManager_.getOnOffState();
        const bool keepAliveState = state.keepAlive.load();

        if (currentOnOffState == 1 && keepAliveState) {
            // Periodic polling disabled. Keep lightweight maintenance only.
            if (radioManager_.getVfoAFrequency() > 0) {
                radioManager_.updateBandFromVfoA();
            }

            // Keep the physical radio in collector mode. Client AI preferences are
            // virtual and are applied independently by ForwardingPolicy.
            const uint64_t nowUs = esp_timer_get_time();
            if (nowUs - lastAiEnforceUs >= radio::BaseCommandHandler::TTL_STATUS) { // align with STATUS TTL
                const uint8_t desiredAi =
                    static_cast<uint8_t>(radio::InterfaceSystemCommandHandler::calculateRadioAIMode(state));
                const uint8_t reportedAi = state.aiMode.load();
                const bool aiUnknown = reportedAi == radio::RadioState::AI_MODE_UNKNOWN;

                if (aiUnknown || !radio::InterfaceSystemCommandHandler::isRadioAiSatisfied(desiredAi, reportedAi)) {
                    if (aiUnknown) {
                        // Radio never answered AI; yet: set the collector mode without a
                        // mismatch warning.
                        ESP_LOGD(TAG, "AI mode unknown; sending AI%u;", desiredAi);
                    } else if (!aiMismatchWarned) {
                        ESP_LOGW(TAG, "AI mismatch: desired=%u reported=%u; sending AI%u;", desiredAi, reportedAi,
                                 desiredAi);
                        aiMismatchWarned = true;
                    } else {
                        ESP_LOGD(TAG, "AI mismatch persists: desired=%u reported=%u; sending AI%u;", desiredAi,
                                 reportedAi, desiredAi);
                    }
                    std::string aiCmd = "AI" + std::to_string(desiredAi) + ";";
                    radioManager_.sendRawRadioCommand(aiCmd);
                    radioManager_.sendRawRadioCommand("AI;");
                } else {
                    aiMismatchWarned = false;
                    // Periodic health check: query radio's actual AI mode to detect
                    // silent mode changes (e.g. external software sending AI0 on
                    // the radio's other COM port without notification to us)
                    radioManager_.sendRawRadioCommand("AI;");
                }
                lastAiEnforceUs = nowUs;
            }
        } else {
            // Radio OFF: emulate TS-590SG periodic PS0; when CDC is connected
            const uint64_t nowUs = esp_timer_get_time();
            // Only emit if we have high confidence radio is actually off:
            // - Interface powerOn is false
            // - And either we consider radio not connected, or we have no fresh PS from radio recently
            const bool radioConnected = radioManager_.isRadioConnected();
            const bool psFresh = state.commandCache.isFresh("PS", nowUs, 2000000ULL); // 2s
            const bool definitelyOff = (currentOnOffState == 0) && (!radioConnected || !psFresh);
#if (defined(CONFIG_IDF_TARGET_ESP32S2) || defined(CONFIG_IDF_TARGET_ESP32S3))
            if (UsbCdc::isConnected(0) && definitelyOff) {
                if (nowUs - lastPs0Usb0Us >= 1000000ULL) { // 1 second
                    radioManager_.sendToSource(radio::CommandSource::UsbCdc0, "PS0;");
                    lastPs0Usb0Us = nowUs;
                }
            } else {
                lastPs0Usb0Us = 0; // reset timer when disconnected
            }
            if (UsbCdc::isConnected(1) && definitelyOff) {
                if (nowUs - lastPs0Usb1Us >= 1000000ULL) { // 1 second
                    radioManager_.sendToSource(radio::CommandSource::UsbCdc1, "PS0;");
                    lastPs0Usb1Us = nowUs;
                }
            } else {
                lastPs0Usb1Us = 0;
            }
#endif
        }

#if defined(CONFIG_IDF_TARGET_ESP32S3)
        if (currentOnOffState != lastOnOffState) {
            statusLed_.showRadioPower(currentOnOffState == 1);
            lastOnOffState = currentOnOffState;
        }
#endif

        // Display latency profiler + queue health - log summary every 10 seconds
        {
            const uint64_t nowUs = esp_timer_get_time();
            constexpr uint64_t PROFILER_INTERVAL_US = 10000000; // 10 seconds
            if (nowUs - lastProfilerLogUs >= PROFILER_INTERVAL_US) {
                radio::DisplayLatencyProfiler::instance().logAndReset();

                // Radio serial queue health
                const auto rq = radioSerial_.resetQueueStats();
                if (rq.dequeued > 0 || rq.expired > 0 || rq.overflowDrops > 0) {
                    const bool abnormal = rq.expired > 0 || rq.overflowDrops > 0 || rq.maxAgeUs >= 100'000;
                    if (abnormal)
                        ESP_LOGW(
                            TAG,
                            "RadioQ abnormal: depth=%u hw=%u deq=%lu ageUs(avg=%llu max=%llu) expired=%lu dropped=%lu",
                            static_cast<unsigned>(rq.currentDepth), static_cast<unsigned>(rq.highWatermark),
                            static_cast<unsigned long>(rq.dequeued), static_cast<unsigned long long>(rq.avgAgeUs),
                            static_cast<unsigned long long>(rq.maxAgeUs), static_cast<unsigned long>(rq.expired),
                            static_cast<unsigned long>(rq.overflowDrops));
                    else
                        ESP_LOGV(TAG, "RadioQ: depth=%u hw=%u deq=%lu ageUs(avg=%llu max=%llu) expired=0 dropped=0",
                                 static_cast<unsigned>(rq.currentDepth), static_cast<unsigned>(rq.highWatermark),
                                 static_cast<unsigned long>(rq.dequeued), static_cast<unsigned long long>(rq.avgAgeUs),
                                 static_cast<unsigned long long>(rq.maxAgeUs));
                }

                // Display serial queue health
                const auto dq = displaySerial_.resetQueueStats();
                if (dq.dequeued > 0 || dq.expired > 0 || dq.overflowDrops > 0) {
                    const bool abnormal = dq.expired > 0 || dq.overflowDrops > 0 || dq.maxAgeUs >= 100'000;
                    if (abnormal)
                        ESP_LOGW(
                            TAG,
                            "DispQ abnormal: depth=%u hw=%u deq=%lu ageUs(avg=%llu max=%llu) expired=%lu dropped=%lu",
                            static_cast<unsigned>(dq.currentDepth), static_cast<unsigned>(dq.highWatermark),
                            static_cast<unsigned long>(dq.dequeued), static_cast<unsigned long long>(dq.avgAgeUs),
                            static_cast<unsigned long long>(dq.maxAgeUs), static_cast<unsigned long>(dq.expired),
                            static_cast<unsigned long>(dq.overflowDrops));
                    else
                        ESP_LOGV(TAG, "DispQ: depth=%u hw=%u deq=%lu ageUs(avg=%llu max=%llu) expired=0 dropped=0",
                                 static_cast<unsigned>(dq.currentDepth), static_cast<unsigned>(dq.highWatermark),
                                 static_cast<unsigned long>(dq.dequeued), static_cast<unsigned long long>(dq.avgAgeUs),
                                 static_cast<unsigned long long>(dq.maxAgeUs));
                }

                // Per-interface AI mode diagnostic (helps diagnose forwarding lag)
                {
                    const auto &s = radioManager_.getState();
                    using radio::CatPort;
                    ESP_LOGV(TAG, "AI modes: radio=%u CDC0=%d CDC1=%d TCP0=%d TCP1=%d disp=%d", s.aiMode.load(),
                             radio::aiModeValue(s.catPorts.aiMode(CatPort::UsbCdc0)),
                             radio::aiModeValue(s.catPorts.aiMode(CatPort::UsbCdc1)),
                             radio::aiModeValue(s.catPorts.aiMode(CatPort::Tcp0)),
                             radio::aiModeValue(s.catPorts.aiMode(CatPort::Tcp1)),
                             radio::aiModeValue(s.catPorts.aiMode(CatPort::Display)));

                    [[maybe_unused]] const uint64_t tuningStopUs = s.panelActivity.vfoKnobStopUs.load();
                    [[maybe_unused]] const uint64_t pendingAUs = s.pendingVfoA.sinceUs.load();
                    [[maybe_unused]] const uint64_t pendingBUs = s.pendingVfoB.sinceUs.load();
                    [[maybe_unused]] const auto ageMs = [nowUs](uint64_t timestampUs) -> uint64_t {
                        return timestampUs > 0 && nowUs >= timestampUs ? (nowUs - timestampUs) / 1000ULL : 0ULL;
                    };
                    ESP_LOGV(TAG,
                             "DisplaySync: knobActive=%d stopAge=%llums pendingA=%d/%llums pendingB=%d/%llums "
                             "txFail(radio=%lu display=%lu) heapFree=%u largest=%u",
                             s.panelActivity.vfoKnobActive.load(), static_cast<unsigned long long>(ageMs(tuningStopUs)),
                             s.pendingVfoA.pending.load(), static_cast<unsigned long long>(ageMs(pendingAUs)),
                             s.pendingVfoB.pending.load(), static_cast<unsigned long long>(ageMs(pendingBUs)),
                             static_cast<unsigned long>(radioSerial_.getSendFailureCount()),
                             static_cast<unsigned long>(displaySerial_.getSendFailureCount()),
                             static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_8BIT)),
                             static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)));
                }

                lastProfilerLogUs = nowUs;
            }
        }

        // Lazy EX menu refresh: one query every 15 minutes, cycling through all 100 items (~25h full cycle)
        if (currentOnOffState == 1 && keepAliveState) {
            const uint64_t nowUs = esp_timer_get_time();
            constexpr uint64_t EX_REFRESH_INTERVAL_US = 15ULL * 60 * 1000000; // 15 minutes

            if (nowUs - lastExRefreshUs > EX_REFRESH_INTERVAL_US) {
                char exCmd[12];
                snprintf(exCmd, sizeof(exCmd), "EX%03u0000;", static_cast<unsigned>(exRefreshIndex));
                radioManager_.sendRawRadioCommand(exCmd);
                exRefreshIndex = (exRefreshIndex + 1) % 100;
                lastExRefreshUs = nowUs;
            }
        }

        // Other periodic, non-critical actions can go here
        vTaskDelay(pdMS_TO_TICKS(100)); // Main loop delay - reduced from 10ms to reduce CPU overhead
    }
}
