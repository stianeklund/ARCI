#include "CdcSerialHandler.h"
#include "UsbCdc.h"
#include "esp_log.h"
#include "tinyusb_cdc_acm.h"
#include "tusb.h"

#include <cstring>
#include <string_view>

namespace {

tinyusb_cdcacm_itf_t toTinyUsbInterface(uint8_t instance) {
    return instance == 0 ? TINYUSB_CDC_ACM_0 : TINYUSB_CDC_ACM_1;
}

const char* instanceTag(uint8_t instance) {
    return instance == 0 ? "CDC0" : "CDC1";
}

// Control bytes other than ';' (CR/LF a terminal sends after a frame, NULs)
// that lead a frame are not part of the command.
std::string_view trimLeadingControl(const std::string_view frame) {
    size_t start = 0;
    while (start < frame.size()) {
        const auto c = static_cast<unsigned char>(frame[start]);
        if (c > 0x1F || c == ';') {
            break;
        }
        ++start;
    }
    return frame.substr(start);
}

} // namespace

static const char* TAG = "CdcSerialHandler";

CdcSerialHandler::CdcSerialHandler(const uint8_t instance)
    : m_instance(instance <= 1 ? instance : 0) {
    if (instance > 1) {
        ESP_LOGW(TAG, "Invalid CDC instance %u requested; defaulting to CDC0", instance);
    }
}

esp_err_t CdcSerialHandler::sendMessage(const std::string_view message) {
    if (message.empty()) {
        return ESP_ERR_INVALID_ARG;
    }

    ESP_LOGV(TAG, "%s send: %.*s", instanceTag(m_instance), static_cast<int>(message.length()), message.data());

    // Every frame gets its own attempt. writeData queues it whole (and flushes)
    // or not at all, so a failure drops exactly this frame.
    const auto* const bytes = reinterpret_cast<const uint8_t*>(message.data());
    const esp_err_t result = UsbCdc::writeData(bytes, message.length(), m_instance);
    if (result != ESP_OK) {
        recordDrop(result, message.length());
        return result;
    }

    if (const uint32_t dropped = m_dropStreak.exchange(0, std::memory_order_relaxed); dropped > 0) {
        ESP_LOGI(TAG, "%s TX resumed after %lu dropped frame(s)", instanceTag(m_instance),
                 static_cast<unsigned long>(dropped));
    }
    return ESP_OK;
}

void CdcSerialHandler::recordDrop(const esp_err_t error, const size_t length) {
    sendFailures_.fetch_add(1, std::memory_order_relaxed);
    // Log only the first drop of a run: a host that stopped reading (or a
    // port nobody opened, in lenient no-DTR mode) would otherwise log every
    // AI frame. The run's length is logged when a send succeeds again.
    if (m_dropStreak.fetch_add(1, std::memory_order_relaxed) == 0) {
        ESP_LOGW(TAG, "%s TX dropping frames (first: %zu bytes, %s)", instanceTag(m_instance), length,
                 esp_err_to_name(error));
    }
}

std::pair<esp_err_t, std::string> CdcSerialHandler::getMessage() {
    // Same framing as getMessageView(); a raw read here would steal bytes from
    // a frame the assembler is building.
    const auto [err, frame] = getMessageView();
    return {err, std::string(frame)};
}

std::pair<esp_err_t, std::string_view> CdcSerialHandler::getMessageView() {
    // Feed buffered bytes until one frame completes, reading the next chunk
    // from TinyUSB only when the current one is used up. Bytes after the
    // returned frame stay in m_rxChunk (or the TinyUSB FIFO) for the next call.
    const auto itf = toTinyUsbInterface(m_instance);
    for (;;) {
        while (m_rxChunkPos < m_rxChunkLen) {
            std::string_view frame;
            const CatFrameEvent event =
                m_assembler.push(m_rxChunk[m_rxChunkPos++], [this, &frame](const std::string_view complete) {
                    const std::string_view command = trimLeadingControl(complete);
                    memcpy(m_frame, command.data(), command.size());
                    frame = std::string_view(m_frame, command.size());
                });
            if (event == CatFrameEvent::Overflow) {
                ESP_LOGW(TAG, "%s RX frame exceeds %zu bytes: discarded through next ';'",
                         instanceTag(m_instance), MAX_FRAME_LENGTH);
            } else if (event == CatFrameEvent::Frame) {
                return {ESP_OK, frame};
            }
        }

        m_rxChunkLen = 0;
        m_rxChunkPos = 0;
        size_t rx_len = 0;
        const esp_err_t err = tinyusb_cdcacm_read(itf, m_rxChunk, sizeof(m_rxChunk), &rx_len);
        if (err != ESP_OK || rx_len == 0) {
            return {ESP_FAIL, std::string_view{}};  // no full frame yet
        }
        m_rxChunkLen = rx_len;
    }
}

bool CdcSerialHandler::hasMessage() const {
    // Event-driven design: hasMessage() should not be used for USB CDC
    // Callback triggers semaphore -> task reads directly
    ESP_LOGW(TAG, "%s hasMessage() called - use event-driven RX", instanceTag(m_instance));
    return false;
}
