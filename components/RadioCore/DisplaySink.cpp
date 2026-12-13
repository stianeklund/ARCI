#include "DisplaySink.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "include/ForwardingPolicy.h"

namespace radio
{

    void DisplaySink::attach(ISerialChannel *uart)
    {
        uart_.store(uart, std::memory_order_release);
        if (uart != nullptr)
        {
            ESP_LOGD(TAG, "Display UART attached");
        }
        else
        {
            ESP_LOGW(TAG, "Display UART detached; display writes are dropped");
        }
    }

    esp_err_t DisplaySink::sendMessage(const std::string_view frames)
    {
        ISerialChannel *uart = uart_.load(std::memory_order_acquire);
        if (uart == nullptr || frames.empty())
        {
            return ESP_ERR_INVALID_STATE;
        }

        if (!state_.displayCommunicationEnabled.load(std::memory_order_relaxed))
        {
            // Not delivered: the next identical value must not be deduped after UIDE1.
            ForwardingPolicy::invalidateDedup(frames, state_.accessForwardState(CommandSource::Display));
            ESP_LOGV(TAG, "UIDE0: dropped '%.*s'", static_cast<int>(frames.size()), frames.data());
            return ESP_ERR_INVALID_STATE;
        }
        return write(*uart, frames);
    }

    esp_err_t DisplaySink::sendCommsControl(const std::string_view frame)
    {
        ISerialChannel *uart = uart_.load(std::memory_order_acquire);
        if (uart == nullptr || frame.empty())
        {
            return ESP_ERR_INVALID_STATE;
        }
        return write(*uart, frame);
    }

    esp_err_t DisplaySink::write(ISerialChannel &uart, const std::string_view frames)
    {
        const esp_err_t err = uart.sendMessage(frames);
        if (err == ESP_OK)
        {
            return ESP_OK;
        }

        // ForwardingPolicy::shouldForwardToDisplay() committed the dedup slot for this
        // frame's prefix before the write; undo it so an identical follow-up value is
        // not suppressed forever.
        ForwardingPolicy::invalidateDedup(frames, state_.accessForwardState(CommandSource::Display));

        const uint64_t nowUs = esp_timer_get_time();
        uint64_t lastLogUs = lastFailureLogUs_.load(std::memory_order_relaxed);
        if (nowUs - lastLogUs > 1'000'000 &&
            lastFailureLogUs_.compare_exchange_strong(lastLogUs, nowUs, std::memory_order_relaxed))
        {
            ESP_LOGW(TAG, "Display write failed: %s (frame='%.*s')", esp_err_to_name(err),
                     static_cast<int>(frames.size()), frames.data());
        }
        return err;
    }

    void DisplaySink::signalUserActivity(const uint64_t nowUs)
    {
        if (!isAttached())
        {
            return;
        }

        const uint64_t lastUips = state_.lastUipsSendTime.load(std::memory_order_relaxed);
        if (!state_.displayAwake.load(std::memory_order_relaxed))
        {
            if (lastUips > 0 && (nowUs - lastUips) < WAKE_DEBOUNCE_US)
            {
                return;
            }
            // Wake, then query: without the query a stuck-false awake flag would never
            // re-sync (the display does not report its state on its own).
            state_.lastUipsSendTime.store(nowUs, std::memory_order_relaxed);
            sendMessage("UIPS1;");
            sendMessage("UIPS;");
            ESP_LOGI(TAG, "Display asleep - sending UIPS1 to wake, querying state");
            return;
        }

        // Normal CAT traffic (FA/FB) also keeps the display's UI active, so a moderate
        // query interval is enough.
        if (lastUips > 0 && (nowUs - lastUips) < STATE_QUERY_INTERVAL_US)
        {
            return;
        }
        state_.lastUipsSendTime.store(nowUs, std::memory_order_relaxed);
        sendMessage("UIPS;");
        ESP_LOGD(TAG, "Display state query: sent UIPS; to verify awake status");
    }

    void DisplaySink::setAwake(const bool awake)
    {
        if (state_.displayAwake.exchange(awake, std::memory_order_relaxed) != awake)
        {
            ESP_LOGI(TAG, "Display state changed: %s", awake ? "AWAKE" : "ASLEEP");
        }
    }

    void DisplaySink::setScreensaverTimeout(const uint8_t minutes)
    {
        state_.displayScreensaverTimeoutMin.store(minutes, std::memory_order_relaxed);
        ESP_LOGI(TAG, "Display screensaver timeout: %u minutes%s", minutes, minutes == 0 ? " (disabled)" : "");
    }

    bool DisplaySink::hasMessage() const
    {
        const ISerialChannel *uart = uart_.load(std::memory_order_acquire);
        return uart != nullptr && uart->hasMessage();
    }

    std::pair<esp_err_t, std::string> DisplaySink::getMessage()
    {
        ISerialChannel *uart = uart_.load(std::memory_order_acquire);
        return uart != nullptr ? uart->getMessage() : std::pair<esp_err_t, std::string>{ESP_ERR_NOT_FOUND, {}};
    }

    std::pair<esp_err_t, std::string_view> DisplaySink::getMessageView()
    {
        ISerialChannel *uart = uart_.load(std::memory_order_acquire);
        return uart != nullptr ? uart->getMessageView()
                               : std::pair<esp_err_t, std::string_view>{ESP_ERR_NOT_FOUND, {}};
    }

    uint32_t DisplaySink::getSendFailureCount() const
    {
        const ISerialChannel *uart = uart_.load(std::memory_order_acquire);
        return uart != nullptr ? uart->getSendFailureCount() : 0;
    }

    void DisplaySink::setOnFrameCallback(std::function<void()> callback)
    {
        if (ISerialChannel *uart = uart_.load(std::memory_order_acquire); uart != nullptr)
        {
            uart->setOnFrameCallback(std::move(callback));
        }
    }

} // namespace radio
