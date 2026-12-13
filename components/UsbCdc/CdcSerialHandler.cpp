#include "CdcSerialHandler.h"
#include "UsbCdc.h"
#include "esp_log.h"
#include "tinyusb_cdc_acm.h"
#include "tusb.h"

#include <algorithm>
#include <cstring>
#include <string_view>

namespace {

tinyusb_cdcacm_itf_t toTinyUsbInterface(uint8_t instance) {
    return instance == 0 ? TINYUSB_CDC_ACM_0 : TINYUSB_CDC_ACM_1;
}

const char* instanceTag(uint8_t instance) {
    return instance == 0 ? "CDC0" : "CDC1";
}

bool isTrimChar(unsigned char c) {
    return c <= 0x1F && c != ';';
}

std::string_view sanitizeFrameBuffer(uint8_t* buffer, size_t length) {
    if (buffer == nullptr || length == 0) {
        return {};
    }

    size_t start = 0;
    while (start < length) {
        const unsigned char c = buffer[start];
        if (!isTrimChar(c)) {
            break;
        }
        ++start;
    }

    size_t end = length;
    while (end > start && isTrimChar(buffer[end - 1])) {
        --end;
    }

    if (start >= end) {
        return {};
    }

    return std::string_view{reinterpret_cast<char*>(buffer + start), end - start};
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
    UsbCdc::notifyTxMirrored(m_instance, bytes, message.length());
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
    uint8_t readBuffer[FRAME_BUFFER_SIZE];

    size_t rx_len = 0;
    const auto itf = toTinyUsbInterface(m_instance);
    const esp_err_t err = tinyusb_cdcacm_read(itf, readBuffer, sizeof(readBuffer), &rx_len);
    if (err != ESP_OK || rx_len == 0) {
        ESP_LOGD(TAG, "%s no data (err=%s, rx_len=%zu)", instanceTag(m_instance), esp_err_to_name(err), rx_len);
        return {ESP_FAIL, ""};
    }

    ESP_LOGD(TAG, "%s read %zu bytes", instanceTag(m_instance), rx_len);

    std::string message(reinterpret_cast<char*>(readBuffer), rx_len);
    ESP_LOGD(TAG, "%s RX (%zu bytes): %.*s", instanceTag(m_instance), rx_len,
             static_cast<int>(message.length()), message.data());

    return {ESP_OK, message};
}

std::string_view CdcSerialHandler::extractFrameFromAccum() {
    for (size_t i = 0; i < m_rxLen; ++i) {
        if (m_rxAccum[i] != ';') continue;
        const size_t frameLen = i + 1;

        if (frameLen > FRAME_BUFFER_SIZE) {
            // Oversized frame: discard rather than truncate-and-emit a frame with
            // no terminator (CAT frames are <=64 bytes; this is line noise/desync).
            ESP_LOGW(TAG, "%s RX oversized frame (%zu B): discarded", instanceTag(m_instance), frameLen);
            const size_t remain = m_rxLen - frameLen;
            memmove(m_rxAccum, m_rxAccum + frameLen, remain);
            m_rxLen = remain;
            i = static_cast<size_t>(-1); // restart scan from the new head
            continue;
        }

        memcpy(m_frameBuffer, m_rxAccum, frameLen);
        const size_t remain = m_rxLen - frameLen;
        memmove(m_rxAccum, m_rxAccum + frameLen, remain);
        m_rxLen = remain;

        const std::string_view frameView = sanitizeFrameBuffer(m_frameBuffer, frameLen);
        if (frameView.empty()) {
            i = static_cast<size_t>(-1); // sanitized to nothing; keep scanning
            continue;
        }
        return frameView;
    }
    return std::string_view{};
}

std::pair<esp_err_t, std::string_view> CdcSerialHandler::getMessageView() {
    // 1) accumulator may already hold a complete frame
    if (std::string_view f = extractFrameFromAccum(); !f.empty()) {
        return {ESP_OK, f};
    }

    // 2) read new bytes, append to accumulator, extract after each read
    while (true) {
        uint8_t tmp[FRAME_BUFFER_SIZE / 2];
        size_t rx_len = 0;
        const auto itf = toTinyUsbInterface(m_instance);
        const esp_err_t err = tinyusb_cdcacm_read(itf, tmp, sizeof(tmp), &rx_len);
        if (err != ESP_OK || rx_len == 0) {
            break; // nothing more available now
        }
        const size_t space = (RX_ACCUM_SIZE > m_rxLen) ? (RX_ACCUM_SIZE - m_rxLen) : 0;
        const size_t to_copy = rx_len > space ? space : rx_len;
        if (to_copy > 0) {
            memcpy(m_rxAccum + m_rxLen, tmp, to_copy);
            m_rxLen += to_copy;
        }
        // If overflow, drop oldest data to keep most recent (unlikely with CAT)
        if (to_copy < rx_len) {
            const size_t overflow = rx_len - to_copy;
            if (overflow < RX_ACCUM_SIZE) {
                const size_t keep = RX_ACCUM_SIZE - overflow;
                memmove(m_rxAccum, m_rxAccum + overflow, keep);
                memcpy(m_rxAccum + keep, tmp + to_copy, overflow);
                m_rxLen = RX_ACCUM_SIZE;
            } else {
                // Unreachable: rx_len <= sizeof(tmp) which is always < RX_ACCUM_SIZE
                m_rxLen = RX_ACCUM_SIZE;
            }
            ESP_LOGW(TAG, "%s RX accumulator overflow: dropped %zu bytes", instanceTag(m_instance), overflow);
        }

        if (std::string_view f = extractFrameFromAccum(); !f.empty()) {
            return {ESP_OK, f};
        }
    }

    // No full frame yet
    return {ESP_FAIL, std::string_view{}};
}

bool CdcSerialHandler::hasMessage() const {
    // Event-driven design: hasMessage() should not be used for USB CDC
    // Callback triggers semaphore -> task reads directly
    ESP_LOGW(TAG, "%s hasMessage() called - use event-driven RX", instanceTag(m_instance));
    return false;
}
