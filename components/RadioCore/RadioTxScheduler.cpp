#include "RadioTxScheduler.h"

#include <cstring>
#include "DisplayLatencyProfiler.h"
#include "DropLogThrottle.h"
#include "RadioCommand.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "sdkconfig.h"

namespace radio
{

    RadioTxScheduler::RadioTxScheduler(ISerialChannel &radioSerial, const RadioState &state) :
        radioSerial_(radioSerial), state_(state)
    {
    }

    RadioTxScheduler::~RadioTxScheduler()
    {
        if (drainTaskHandle_ != nullptr)
        {
            ESP_LOGI(TAG, "Terminating radio-TX drainer task");
            vTaskDelete(drainTaskHandle_);
            drainTaskHandle_ = nullptr;
        }
        if (queue_ != nullptr)
        {
            vQueueDelete(queue_);
            queue_ = nullptr;
        }
    }

    esp_err_t RadioTxScheduler::start()
    {
#ifdef CONFIG_RUN_UNIT_TESTS
        // Unit tests run single-threaded against a mock serial and must not stall on
        // pacing sleeps: without a queue every frame is written inline.
        return ESP_OK;
#else
        // Static queue: its storage is fixed at compile time (no heap growth).
        queue_ = xQueueCreateStatic(QUEUE_DEPTH, sizeof(Item), queueStorage_, &queueControl_);
        if (queue_ == nullptr)
        {
            ESP_LOGE(TAG, "Failed to create radio-TX queue; sends will bypass pacing");
            return ESP_OK;
        }
        // Priority 10: the drainer is blocked on the queue almost always and only does a
        // short paced UART write when work arrives. No core affinity (main.cpp owns that).
        if (xTaskCreate(drainTask, "radio_tx", 4096, this, 10, &drainTaskHandle_) != pdPASS)
        {
            ESP_LOGE(TAG, "Failed to create radio-TX drainer task");
            vQueueDelete(queue_);
            queue_ = nullptr;
            return ESP_FAIL;
        }
        return ESP_OK;
#endif
    }

    bool RadioTxScheduler::validate(const std::string_view command)
    {
        if (command.empty())
        {
            ESP_LOGE(TAG, "BLOCKED empty command to radio");
            return false;
        }
        if (!command.ends_with(';'))
        {
            ESP_LOGE(TAG, "BLOCKED command missing semicolon: '%.*s'", (int)command.size(), command.data());
            return false;
        }
        if (command.size() < 3)
        {
            ESP_LOGE(TAG, "BLOCKED command too short: len=%zu", command.size());
            return false;
        }
        if (command.size() > CMD_MAX)
        {
            ESP_LOGE(TAG, "BLOCKED command too long: len=%zu (max=%zu)", command.size(), CMD_MAX);
            return false;
        }
        for (const char c : command)
        {
            if (c < 32 && c != ';')
            {
                ESP_LOGE(TAG, "BLOCKED command with invalid char (ASCII %d)", (int)c);
                return false;
            }
        }
        return true;
    }

    bool RadioTxScheduler::suppressedByPowerOff(const std::string_view command) const
    {
        // After a user PS0 any other traffic (PC CAT polls and sets, panel actions,
        // background queries) wakes the RRC-1258 back up.
        if (state_.powerOffRequestTime.load() == 0 || isAllowedWhilePoweredOff(command))
        {
            return false;
        }
        ESP_LOGD(TAG, "Power off: suppressed radio frame '%.*s'", (int)command.size(), command.data());
        static uint64_t lastSuppressLogUs = 0;
        const uint64_t nowUs = esp_timer_get_time();
        if (nowUs - lastSuppressLogUs > 1'000'000) // at most once per second
        {
            lastSuppressLogUs = nowUs;
            ESP_LOGI(TAG, "User power-off: suppressing radio traffic (e.g. '%.*s')", (int)command.size(),
                     command.data());
        }
        return true;
    }

    bool RadioTxScheduler::send(const std::string_view command)
    {
        if (!validate(command))
        {
            return false;
        }
        if (command.find("ID;") != std::string_view::npos)
        {
            ESP_LOGW(TAG, "WARNING: ID command being sent to radio! This should be handled locally!");
            ESP_LOGW(TAG, "Stack trace needed to find source of ID; command");
        }
        if (suppressedByPowerOff(command))
        {
            return true;
        }

        if (queue_ == nullptr)
        {
            // No drainer: write inline. Fire-and-forget like the enqueue path below, which
            // cannot report a later write failure either.
            (void)writeDirect(command);
            return true;
        }

        // An absolute FA/FB set supersedes any earlier unsent one: keep at most one per VFO
        // in the queue so encoder tuning cannot fill it (see RadioTxCoalescer).
        if (const auto kind = RadioTxCoalescer::classify(command); kind != RadioTxCoalescer::Kind::None)
        {
            return enqueueCoalesced(kind, command);
        }

        // Enqueue only; the drainer paces and writes. Never blocks the caller (which may
        // hold the dispatch lock): on a full queue the frame is dropped and counted.
        bool queued = false;
        {
            RtosLockGuard<RtosMutex> lock(enqueueMutex_);
            queued = enqueueNormalLocked(command, esp_timer_get_time());
        }
        if (!queued)
        {
            recordDrop(command);
        }
        return queued;
    }

    bool RadioTxScheduler::enqueueNormalLocked(const std::string_view command, const uint64_t nowUs)
    {
        Item item{};
        std::memcpy(item.data, command.data(), command.size());
        item.len = static_cast<uint8_t>(command.size());
        item.coalesced = RadioTxCoalescer::Kind::None;
        item.enqueueUs = nowUs;
        item.seq = barrier_.stamp();
        if (xQueueSend(queue_, &item, 0) != pdTRUE)
        {
            return false;
        }
        // This frame now sits behind any queued FA/FB marker: a later set must not
        // replace that marker's frame, or it would reach the radio before this frame.
        coalescer_.close();
        return true;
    }

    bool RadioTxScheduler::enqueueCoalesced(const RadioTxCoalescer::Kind kind, const std::string_view command)
    {
        const uint64_t nowUs = esp_timer_get_time();
        bool queued = false;
        {
            // offer + enqueue under one lock: a concurrent producer must never replace
            // the frame of a marker that is about to fail and be discarded, and the
            // close() of a normal frame must not interleave with an offer.
            RtosLockGuard<RtosMutex> lock(enqueueMutex_);
            switch (coalescer_.offer(kind, command, nowUs))
            {
            case RadioTxCoalescer::Offer::Replaced:
                return true; // its marker is already queued, nothing queued after it

            case RadioTxCoalescer::Offer::SendPlain:
                // The marker of this kind is closed (a normal frame is queued behind it)
                // and still holds its frame: this set queues behind that normal frame.
                queued = enqueueNormalLocked(command, nowUs);
                break;

            case RadioTxCoalescer::Offer::NeedsMarker:
            {
                Item marker{};
                marker.len = 0;
                marker.coalesced = kind;
                marker.enqueueUs = nowUs;
                marker.seq = barrier_.stamp();
                queued = xQueueSend(queue_, &marker, 0) == pdTRUE;
                if (!queued)
                {
                    coalescer_.discard(kind);
                }
                break;
            }
            }
        }
        if (!queued)
        {
            recordDrop(command);
        }
        return queued;
    }

    void RadioTxScheduler::recordDrop(const std::string_view command)
    {
        dropCount_.fetch_add(1, std::memory_order_relaxed);
        DisplayLatencyProfiler::instance().markRadioTxDrop();
        // Rate-limit the warning: a full queue is a burst symptom and would otherwise
        // spam the log at the exact moment the system is already under load. One line
        // per second at most, carrying the drops folded into it.
        static DropLogThrottle dropLog;
        if (const uint32_t drops = dropLog.recordDrop(esp_timer_get_time()); drops > 0)
        {
            ESP_LOGW(TAG, "Radio-TX queue full: %lu dropped in last interval (latest '%.*s')",
                     static_cast<unsigned long>(drops), static_cast<int>(command.size()), command.data());
        }
    }

    bool RadioTxScheduler::sendBackground(const std::string_view command)
    {
        // Without a queue send() writes inline, so there is no headroom to wait for.
        while (queue_ != nullptr && state_.powerOn.load() && !hasBackgroundHeadroom(uxQueueSpacesAvailable(queue_)))
        {
            vTaskDelay(1); // the drainer frees a slot every 1-2 ticks
        }
        if (!state_.powerOn.load())
        {
            return false;
        }
        return send(command);
    }

    bool RadioTxScheduler::sendUrgent(const std::string_view command)
    {
        if (!validate(command))
        {
            return false;
        }
        if (queue_ == nullptr)
        {
            // The serial result is propagated, not assumed: handleRX must be able to see
            // a real delivery failure and keep TX ownership.
            return writeDirect(command) == ESP_OK;
        }

        Item item{};
        std::memcpy(item.data, command.data(), command.size());
        item.len = static_cast<uint8_t>(command.size());
        item.coalesced = RadioTxCoalescer::Kind::None;
        item.enqueueUs = esp_timer_get_time();

        // RX must not be dropped like a normal paced send: jump the queue, and if it is
        // still full write directly rather than risk leaving the radio transmitting.
        // Jumping the queue would let RX overtake a TX queued before it (radio ends up
        // keyed), so RX first raises the barrier that cancels every TX frame stamped so
        // far, queued or held by the drainer. Front insertion leaves the coalescer slots
        // open: nothing is queued behind the markers.
        bool queued = false;
        {
            RtosLockGuard<RtosMutex> lock(enqueueMutex_);
            if (RadioTxBarrier::isUnkeyFrame(command))
            {
                barrier_.raise();
            }
            item.seq = barrier_.stamp();
            queued = xQueueSendToFront(queue_, &item, 0) == pdTRUE;
        }
        if (!queued)
        {
            ESP_LOGE(TAG, "urgent radio command '%.*s' queue full, writing directly", (int)command.size(),
                     command.data());
            // Shares the drainer's wire lock: a TX the drainer approved before this RX
            // raised the barrier finishes first, and one checked after waits and sees the
            // barrier. The enqueue lock is released above (order: wire -> enqueue).
            return writeDirect(command) == ESP_OK;
        }
        return true;
    }

    LastRadioWrite RadioTxScheduler::lastWrite() const
    {
        RtosLockGuard<RtosMutex> lock(lastWriteMutex_);
        return lastWrite_;
    }

    esp_err_t RadioTxScheduler::writeDirect(const std::string_view command)
    {
        RtosLockGuard<RtosMutex> wireLock(wireMutex_);
        return writeLocked(command);
    }

    esp_err_t RadioTxScheduler::writeLocked(const std::string_view command)
    {
        const esp_err_t result = radioSerial_.sendMessage(command);
        if (result == ESP_OK)
        {
            RtosLockGuard<RtosMutex> lock(lastWriteMutex_);
            lastWrite_.record(command, esp_timer_get_time());
        }
        return result;
    }

    void RadioTxScheduler::drainTask(void *pvParameters)
    {
        static_cast<RadioTxScheduler *>(pvParameters)->drainLoop();
    }

    uint64_t RadioTxScheduler::waitForPacingGap() const
    {
        // At CONFIG_FREERTOS_HZ=100 (10 ms tick) the finest sleep is one tick and a
        // vTaskDelay() can wake up to one tick early relative to a sub-tick remaining
        // duration. Loop, re-checking esp_timer_get_time() each wake, so writes are never
        // closer than MIN_GAP_US - GAP_WAKE_SLACK_US; in steady state that is one write
        // per tick (see pacingRemainingUs).
        if (pacingRemainingUs(lastTxStartUs_, esp_timer_get_time()) == 0)
        {
            return 0;
        }
        const uint64_t pacingStartUs = esp_timer_get_time();
        uint64_t remainingUs = 0;
        while ((remainingUs = pacingRemainingUs(lastTxStartUs_, esp_timer_get_time())) > 0)
        {
            TickType_t ticks = pdMS_TO_TICKS((remainingUs + 999) / 1000);
            if (ticks == 0)
            {
                ticks = 1; // never spin; a 1-tick block is the finest sleep available
            }
            vTaskDelay(ticks);
        }
        return esp_timer_get_time() - pacingStartUs;
    }

    void RadioTxScheduler::drainLoop()
    {
        ESP_LOGD(TAG, "Radio-TX drainer task started (min gap: %llu us)", static_cast<unsigned long long>(MIN_GAP_US));

        // Block until work arrives; the task is deleted externally at shutdown.
        Item item{};
        while (true)
        {
            if (xQueueReceive(queue_, &item, portMAX_DELAY) != pdTRUE)
            {
                continue;
            }

            const uint64_t pacingUs = waitForPacingGap();

            // Decided after pacing, right before the write, under the wire lock shared
            // with the urgent direct-write fallback (order: wire -> enqueue):
            //  - a coalesced marker fetches the newest FA/FB set now, so the radio gets
            //    the latest value and later sets can queue a fresh marker;
            //  - a TX frame an RX overtook while it waited (queued or held here during
            //    the pacing sleep) is dropped, so the radio never sees RX; then TX;.
            // The enqueue lock is released before the UART write; the wire lock is held
            // until the write returns, so an approved TX cannot be overtaken by a direct RX.
            bool cancelled = false;
            bool taken = true;
            {
                RtosLockGuard<RtosMutex> wireLock(wireMutex_);
                {
                    RtosLockGuard<RtosMutex> lock(enqueueMutex_);
                    if (item.coalesced != RadioTxCoalescer::Kind::None)
                    {
                        RadioTxCoalescer::Frame frame{};
                        taken = coalescer_.take(item.coalesced, frame);
                        if (taken)
                        {
                            std::memcpy(item.data, frame.data, frame.len);
                            item.len = frame.len;
                            item.enqueueUs = frame.firstOfferUs;
                        }
                    }
                    cancelled = taken && barrier_.cancels(std::string_view{item.data, item.len}, item.seq);
                }
                if (taken && !cancelled)
                {
                    lastTxStartUs_ = esp_timer_get_time();
                    (void)writeLocked(std::string_view{item.data, item.len});
                }
            }

            const std::string_view command{item.data, item.len};
            if (!taken)
            {
                continue; // defensive: a marker always has a pending frame
            }
            if (cancelled)
            {
                ESP_LOGW(TAG, "Dropped '%.*s': an RX was requested after it was queued",
                         static_cast<int>(command.size()), command.data());
                continue;
            }

            // queueLatency means enqueue -> wire (queue wait + this send's pacing). For a
            // coalesced set it is measured from the oldest superseded set.
            DisplayLatencyProfiler::instance().markRadioTx(esp_timer_get_time() - item.enqueueUs, pacingUs);

            if (state_.isTx.load() && state_.getTxOwner() == static_cast<int>(CommandSource::Remote))
            {
                ESP_LOGD(TAG, "TXMON: remote TX active -> command '%.*s'", (int)command.size(), command.data());
            }
            ESP_LOGD(TAG, "SEND->RADIO: '%.*s' (len=%zu)", (int)command.size(), command.data(), command.size());
        }
    }

} // namespace radio
