#pragma once

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string_view>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "rtos_mutex.h"
#include "ISerialChannel.h"
#include "RadioState.h"
#include "RadioTxBarrier.h"
#include "RadioTxCoalescer.h"

namespace radio
{

    /**
     * @brief Last frame written to the radio UART, and when.
     *
     * The radio rejects a frame with ?;, E; or O;. Those replies carry no prefix, so the
     * dispatcher attributes them to the frame recorded here. The record is made at the
     * UART write, not at dispatch: a query answered from the cache never reaches the
     * radio, and the drainer writes later than dispatch and in another order (urgent
     * frames jump the queue, FA/FB sets coalesce).
     *
     * Pure (no RTOS calls): RadioTxScheduler serialises access and hands out copies.
     */
    class LastRadioWrite
    {
    public:
        static constexpr size_t FRAME_MAX = 64;

        // Stores frame (truncated to FRAME_MAX) as written at writeUs.
        void record(const std::string_view frame, const uint64_t writeUs)
        {
            len_ = static_cast<uint8_t>(std::min(frame.size(), FRAME_MAX));
            std::copy_n(frame.data(), len_, frame_);
            writeUs_ = writeUs;
        }

        // Empty until the first write.
        std::string_view frame() const { return {frame_, len_}; }
        // esp_timer time of the write; 0 until the first write.
        uint64_t writeUs() const { return writeUs_; }

    private:
        char frame_[FRAME_MAX]{};
        uint8_t len_ = 0;
        uint64_t writeUs_ = 0;
    };

    /**
     * @brief The only writer of the radio UART.
     *
     * The TS-590SG answers ?; to frames that arrive faster than it can process them, so
     * the aggregate wire rate is bounded here (commit f9ab2b6), and no producer sleeps
     * under the dispatch lock (commit 0ac2d8d):
     *  - send() validates, applies the power-off gate and enqueues without blocking. A
     *    full queue drops the frame and counts it. Absolute FA/FB sets coalesce to one
     *    queued set per VFO (RadioTxCoalescer).
     *  - sendBackground() is send() for bulk producers on their own task. It waits until
     *    more than INTERACTIVE_RESERVE slots are free, so the drainer sets their pace.
     *  - sendUrgent() puts the frame at the front of the queue. An RX raises the barrier
     *    (RadioTxBarrier). When the queue is full it writes directly under the wire lock.
     *  - One drainer task paces the writes (pacingRemainingUs) and writes the UART.
     * Without a queue (unit-test builds, or the queue could not be created) every frame
     * is written inline, unpaced, under the wire lock.
     *
     * Every UART write records lastWrite() for radio error attribution.
     *
     * Locks. Order: the caller's dispatch lock -> wire -> enqueue. lastWrite is a leaf.
     *  - enqueue: the coalescer, the barrier, and each stamp + xQueueSend, so queue order
     *    matches stamp order. Held only for a memcpy and a non-blocking queue call
     *    (producers) or a slot take and barrier check (drainer); never with a sleep or a
     *    UART write.
     *  - wire: the drainer's final take + cancellation check + UART write, and every
     *    direct write. Never taken under the enqueue lock or with a sleep; held across
     *    one frame's UART write. The drainer releases enqueue before the write; the
     *    urgent fallback takes wire only after it released enqueue.
     *  - lastWrite: the attribution record only.
     */
    class RadioTxScheduler
    {
    public:
        // Depth 64: the drainer writes one frame per 10 ms tick (~100 frames/s, see
        // pacingRemainingUs), so a full queue is about 0.64 s of backlog. Sized for
        // concurrent interactive producers (panel + USB/TCP clients via
        // PacedRadioChannel); bulk producers wait for headroom via sendBackground().
        static constexpr size_t QUEUE_DEPTH = 64;
        // Slots bulk background producers (boot sequence, transverter menu sync) leave
        // free, so interactive traffic is not dropped while a long burst is in flight.
        static constexpr size_t INTERACTIVE_RESERVE = 16;
        static_assert(INTERACTIVE_RESERVE < QUEUE_DEPTH, "interactive reserve must leave room for background traffic");

        // CAT frames are short; 64 matches SerialHandler::MAX_MESSAGE_LENGTH (the wire cap).
        static constexpr size_t CMD_MAX = 64;
        static_assert(LastRadioWrite::FRAME_MAX >= CMD_MAX, "the attribution record must hold any frame");

        // Nominal gap between the starts of two radio writes.
        static constexpr uint64_t MIN_GAP_US = 10'000;
        // The drainer can only sleep in whole 10 ms ticks and stamps a write shortly
        // after the tick that woke it. Without slack the 10 ms deadline always lands just
        // past the next tick, so every frame costs two ticks (20 ms, ~50 frames/s). The
        // slack lets the next tick satisfy the deadline: the hard floor between write
        // starts is 8 ms (still >3x the 2.4 ms wire time of a 14-byte frame at 57600
        // baud) and the steady-state gap is one tick, ~100 frames/s.
        static constexpr uint64_t GAP_WAKE_SLACK_US = 2'000;
        static_assert(GAP_WAKE_SLACK_US < MIN_GAP_US, "slack must leave a real gap");

        // True when enqueueing one more background frame still leaves the interactive
        // reserve free.
        static constexpr bool hasBackgroundHeadroom(const size_t spacesAvailable)
        {
            return spacesAvailable > INTERACTIVE_RESERVE;
        }

        // Frames send() still lets through after a user power-off (powerOffRequestTime
        // > 0). Any other traffic to the RRC-1258 wakes it back up, so only PS0;
        // (power-off repeats and replies to the RRC's PS; poll) and RX (never block
        // returning the radio to receive) pass. PS1; is blocked on purpose: every local
        // PS1 set clears powerOffRequestTime before it is sent, so a PS1; reaching the
        // gate is the radio-answer echo during the power-off debounce.
        static constexpr bool isAllowedWhilePoweredOff(const std::string_view frame)
        {
            return frame == "PS0;" || frame.starts_with("RX");
        }

        // Microseconds the drainer must still wait before the next write, given when the
        // previous write started (0 = never written).
        static constexpr uint64_t pacingRemainingUs(const uint64_t lastTxStartUs, const uint64_t nowUs)
        {
            constexpr uint64_t requiredGapUs = MIN_GAP_US - GAP_WAKE_SLACK_US;
            if (lastTxStartUs == 0 || nowUs < lastTxStartUs)
            {
                return 0;
            }
            const uint64_t elapsedUs = nowUs - lastTxStartUs;
            return elapsedUs >= requiredGapUs ? 0 : requiredGapUs - elapsedUs;
        }

        // state supplies the power-off gate (powerOffRequestTime), the background
        // producers' stop condition (powerOn) and the TX owner for a debug log.
        RadioTxScheduler(ISerialChannel &radioSerial, const RadioState &state);
        ~RadioTxScheduler();

        RadioTxScheduler(const RadioTxScheduler &) = delete;
        RadioTxScheduler &operator=(const RadioTxScheduler &) = delete;
        RadioTxScheduler(RadioTxScheduler &&) = delete;
        RadioTxScheduler &operator=(RadioTxScheduler &&) = delete;

        // Creates the static queue and starts the drainer task. Unit-test builds skip
        // both and write inline. A queue that cannot be created is logged and not fatal
        // (frames are then written inline, unpaced). ESP_FAIL when the drainer task
        // cannot be created; the queue is deleted again.
        esp_err_t start();

        // True when the frame was handed off (enqueued, or written inline without a
        // queue). False when validation rejected it or the queue was full. A frame
        // suppressed by the power-off gate returns true: that is policy, not a delivery
        // failure. Never blocks.
        bool send(std::string_view command);

        // send() for bulk producers running in their own task. Blocks (1-tick
        // vTaskDelay polls) until hasBackgroundHeadroom. Returns false without sending
        // once the interface is powered off, or when send() rejects or drops. Never call
        // under the dispatch lock.
        bool sendBackground(std::string_view command);

        // Safety-critical frames (RX; from handleRX or the TX watchdog). Jumps to the
        // front of the queue instead of the back; when the queue is full it writes
        // directly instead of dropping. An RX also raises the barrier: every TX frame
        // queued before it (including one the drainer already holds) is dropped. Not
        // subject to the power-off gate. True only when the frame was queued, or written
        // directly and accepted by the serial channel: callers that must not proceed on
        // failure (handleRX keeping TX ownership) rely on that.
        bool sendUrgent(std::string_view command);

        // Frames dropped on a full queue since boot (all producers).
        uint32_t dropCount() const { return dropCount_.load(std::memory_order_relaxed); }

        // Copy of the last frame written to the radio UART (see LastRadioWrite).
        LastRadioWrite lastWrite() const;

    private:
        struct Item
        {
            char data[CMD_MAX];
            uint8_t len;
            // Not None: a marker for the newest FA/FB set held in coalescer_ (len 0).
            RadioTxCoalescer::Kind coalesced;
            uint64_t enqueueUs; // esp_timer at enqueue; the drainer reports enqueue->wire latency
            uint64_t seq;       // barrier_ stamp: an RX cancels keying frames stamped before it
        };

        // Rejects empty frames, frames without a trailing ';', frames longer than
        // CMD_MAX and embedded control characters.
        static bool validate(std::string_view command);
        // True (and logged, at most once per second at I) when a user power-off is
        // active and command is not isAllowedWhilePoweredOff.
        bool suppressedByPowerOff(std::string_view command) const;
        // Enqueues a marker for an absolute FA/FB set, or replaces the set that is still
        // waiting in the queue.
        bool enqueueCoalesced(RadioTxCoalescer::Kind kind, std::string_view command);
        // Enqueues command as a normal frame at the back and closes the open coalescer
        // slots behind it. Caller holds enqueueMutex_. False when the queue is full.
        bool enqueueNormalLocked(std::string_view command, uint64_t nowUs);
        // Queue-full accounting shared by every enqueue path (profiler, counter, W log).
        void recordDrop(std::string_view command);
        // Writes one frame under the wire lock (no queue, or the urgent fallback).
        esp_err_t writeDirect(std::string_view command);
        // Writes one frame and records it in lastWrite_ when the channel accepted it.
        // Caller holds wireMutex_.
        esp_err_t writeLocked(std::string_view command);

        static void drainTask(void *pvParameters);
        [[noreturn]] void drainLoop();
        // Sleeps (whole ticks, never a spin) until pacingRemainingUs is 0. Returns the
        // time spent sleeping.
        uint64_t waitForPacingGap() const;

        ISerialChannel &radioSerial_;
        const RadioState &state_;

        RadioTxCoalescer coalescer_;    // guarded by enqueueMutex_
        RadioTxBarrier barrier_;        // guarded by enqueueMutex_
        RtosMutex enqueueMutex_;
        RtosMutex wireMutex_;
        mutable RtosMutex lastWriteMutex_;
        LastRadioWrite lastWrite_;      // guarded by lastWriteMutex_
        std::atomic<uint32_t> dropCount_{0};

        QueueHandle_t queue_ = nullptr;
        StaticQueue_t queueControl_{};
        uint8_t queueStorage_[QUEUE_DEPTH * sizeof(Item)]{};
        TaskHandle_t drainTaskHandle_ = nullptr;
        // Start time of the previous paced write. Owned by the drainer task only.
        uint64_t lastTxStartUs_ = 0;

        static constexpr const char *TAG = "RadioTx";
    };

} // namespace radio
