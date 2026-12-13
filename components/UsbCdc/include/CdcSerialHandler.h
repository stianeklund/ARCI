#pragma once

#include "ISerialChannel.h"
#include "CatFrameAssembler.h"
#include "esp_err.h"
#include <string>
#include <string_view>
#include <functional>
#include <atomic>

/**
 * @brief CDC-based serial handler implementing ISerialChannel
 *
 * This class provides serial communication over USB CDC instead of UART.
 * It implements the ISerialChannel interface for polymorphic usage with
 * RadioManager and command handlers.
 */
class CdcSerialHandler : public ISerialChannel {
public:
    explicit CdcSerialHandler(uint8_t instance = 0);
    ~CdcSerialHandler() override = default;

    // ISerialChannel interface implementation
    esp_err_t sendMessage(std::string_view message) override;
    std::pair<esp_err_t, std::string> getMessage() override;
    std::pair<esp_err_t, std::string_view> getMessageView() override;
    [[nodiscard]] bool hasMessage() const override;
    uint32_t getSendFailureCount() const override { return sendFailures_.load(); }
    // CDC RX wake is delivered via UsbCdc::setRxCallback, not this ISerialChannel hook,
    // so the frame callback is intentionally unused for CDC channels.
    void setOnFrameCallback(std::function<void()>) override {}

protected:
    uint8_t getInstance() const { return m_instance; }

private:
    // Frames of up to MAX_FRAME_LENGTH bytes (';' and any leading control bytes
    // included); longer frames are discarded through the next ';'.
    static constexpr size_t MAX_FRAME_LENGTH = 256;
    // Bytes per TinyUSB read. Unread input stays in the TinyUSB RX FIFO (USB
    // flow control), so at most one chunk is read ahead of the frame returned.
    static constexpr size_t RX_CHUNK_SIZE = 128;

    uint8_t m_instance;
    CatFrameAssembler<MAX_FRAME_LENGTH> m_assembler;
    uint8_t m_rxChunk[RX_CHUNK_SIZE] = {};
    size_t m_rxChunkLen = 0;  // bytes read into m_rxChunk
    size_t m_rxChunkPos = 0;  // bytes of m_rxChunk already fed to m_assembler
    // Frame returned by getMessageView() (leading control bytes trimmed);
    // valid until the next call.
    char m_frame[MAX_FRAME_LENGTH] = {};
    std::atomic<uint32_t> sendFailures_{0};
    // Frames dropped since the last successful send (sendMessage runs on
    // several tasks, hence atomic). Used only to log once per run of drops.
    std::atomic<uint32_t> m_dropStreak{0};

    // Counts a dropped frame; logs the first drop of each run.
    void recordDrop(esp_err_t error, size_t length);
};
