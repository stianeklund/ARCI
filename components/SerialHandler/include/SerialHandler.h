#pragma once

#include "ISerialChannel.h"
#include "CatFrameAssembler.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "rtos_mutex.h"
#include <atomic>
#include <cstddef>
#include <string>
#include <string_view>
#include <functional>

class SerialHandler : public ISerialChannel {
public:
    explicit SerialHandler(uart_port_t uart_num);
    virtual ~SerialHandler();

public:
    static constexpr size_t MAX_MESSAGE_LENGTH = 64;
    esp_err_t setupUart(int baud_rate, int tx_pin, int rx_pin);

    // ISerialChannel interface implementation
    bool hasMessage() const override;
    std::pair<esp_err_t, std::string> getMessage() override;
    std::pair<esp_err_t, std::string_view> getMessageView() override;
    esp_err_t sendMessage(std::string_view message) override;
    uint32_t getSendFailureCount() const override { return sendFailures_.load(); }
    void setOnFrameCallback(std::function<void()> cb) override { onFrameCallback_ = std::move(cb); }

    // UART-specific methods (not part of ISerialChannel interface).
    // Both run only on the UART event task (or a test standing in for it).
    void processReceivedData(const uint8_t* data, size_t len);
    // Called after the driver dropped RX bytes (hw FIFO overflow / ring buffer
    // full): drops the partial frame and discards input through the next ';'.
    void markRxLoss();

private:
    uart_port_t m_uart_num;
    // Frames of up to MAX_MESSAGE_LENGTH bytes (';' included). Longer frames and
    // RX gaps are discarded through the next ';', never truncated or spliced.
    CatFrameAssembler<MAX_MESSAGE_LENGTH> m_assembler;
    // Last byte of the previous RX chunk, so error-frame detection can tell a
    // bare "O;" from the tail of "TO;" split across chunks. ';' = stream start.
    uint8_t m_lastRxByte{';'};

    // Byte filter applied before the assembler: drops control characters and,
    // on the radio UART, bytes that cannot start a CAT response.
    bool acceptRxByte(uint8_t byte, size_t pos) const;
    // Sink for complete frames: locates the command start, queues it, wakes the consumer.
    void queueFrame(std::string_view frame);

    static constexpr size_t QUEUE_CAPACITY = 64;  // Increased to handle high traffic in AI2/AI4 modes
    struct MsgSlot {
        char data[MAX_MESSAGE_LENGTH]{};
        size_t len{0};
        int64_t timestamp{0};  // Time when message was queued (microseconds)
    };
    MsgSlot m_queue[QUEUE_CAPACITY]{};
    size_t m_head{0};
    size_t m_tail{0};
    size_t m_count{0};
    mutable portMUX_TYPE m_queueSpinlock;  // Protects m_head, m_tail, m_count, m_queue access

    // Scratch buffer holding the most recently dequeued frame. getMessageView()
    // copies the ring slot into this buffer under m_queueSpinlock before advancing
    // m_head, so the returned view stays valid after the slot is released back to
    // the producer. Owned by the single consumer task; not shared across tasks.
    char m_dequeueBuffer[MAX_MESSAGE_LENGTH + 1]{};

    TaskHandle_t m_uartTaskHandle;
    QueueHandle_t m_uartQueue;
    static constexpr char END_MARKER = ';';
    static constexpr size_t RX_BUF_SIZE = 1024;
    static constexpr size_t TX_BUF_SIZE = 1024;
    static constexpr int64_t QUEUE_TIMEOUT_US = 1500000;  // 1.5 second timeout for queue entries

    static void uartEventTask(void* pvParameters);
    void clearExpiredMessages();  // Remove messages older than QUEUE_TIMEOUT_US

    void recordSendFailure(esp_err_t error, const char* reason, size_t attemptedLen, esp_log_level_t level);

    // Copies the last-sent-frame snapshot under m_txMutex into the caller's buffer
    // (must be at least MAX_MESSAGE_LENGTH + 1 bytes, always NUL-terminated).
    // Returns the frame length. Lets the RX diagnostics log without racing TX writers.
    size_t snapshotLastSentFrame(char (&out)[MAX_MESSAGE_LENGTH + 1]) const;

    // Optional callback to signal higher-level code that a frame is ready
    std::function<void()> onFrameCallback_{};

    std::atomic<uint32_t> sendFailures_{0};

    // Serializes concurrent sendMessage() callers: guards the TX buffer
    // free-space check, the uart_write_bytes sequence, and the lastSentFrame_
    // snapshot below. Independent of m_queueSpinlock (RX side) — no code path
    // holds both at once.
    mutable RtosMutex m_txMutex;

    // Debug tracking for last frame sent (used for correlating radio errors).
    // Fixed-size buffer instead of std::string to avoid a heap-corruption race:
    // written under m_txMutex by TX tasks, snapshot-copied under m_txMutex by the
    // uartEventTask diagnostics before logging.
    char lastSentFrame_[MAX_MESSAGE_LENGTH + 1]{};
    size_t lastSentFrameLen_{0};
    std::atomic<uint64_t> lastSentTimestampUs_{0};

    // --- Queue health diagnostics (atomic, zero overhead in hot path) ---
    std::atomic<uint32_t> queueHighWatermark_{0};  // Max queue depth seen
    std::atomic<uint32_t> totalExpired_{0};         // Messages dropped due to age
    std::atomic<uint32_t> totalOverflowDrops_{0};   // Messages dropped due to full queue
    std::atomic<uint64_t> maxDequeueAgeUs_{0};      // Worst-case message age at dequeue
    std::atomic<uint64_t> totalDequeueAgeUs_{0};    // Sum of all dequeue ages (for average)
    std::atomic<uint32_t> totalDequeued_{0};         // Count of dequeued messages

public:
    /// Snapshot of queue health counters (call periodically, e.g., every 10s)
    struct QueueStats {
        uint32_t highWatermark;
        uint32_t expired;
        uint32_t overflowDrops;
        size_t   currentDepth;
        uint64_t maxAgeUs;       // Worst-case message age at dequeue (µs)
        uint64_t avgAgeUs;       // Average message age at dequeue (µs)
        uint32_t dequeued;       // Total messages dequeued in period
    };
    QueueStats resetQueueStats();

    /// Current queue depth (lock-free read of atomic)
    size_t getQueueDepth() const {
        portENTER_CRITICAL(&m_queueSpinlock);
        const size_t d = m_count;
        portEXIT_CRITICAL(&m_queueSpinlock);
        return d;
    }

    /// Message age (µs) of the head slot, or 0 if empty.
    /// Useful for checking how stale the oldest pending message is.
    int64_t peekHeadAgeUs() const {
        portENTER_CRITICAL(&m_queueSpinlock);
        if (m_count == 0) {
            portEXIT_CRITICAL(&m_queueSpinlock);
            return 0;
        }
        const int64_t age = esp_timer_get_time() - m_queue[m_head].timestamp;
        portEXIT_CRITICAL(&m_queueSpinlock);
        return age;
    }
};
