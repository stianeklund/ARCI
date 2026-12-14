#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <string>
#include <string_view>
#include <utility>
#include "ISerialChannel.h"
#include "RadioState.h"

namespace radio {

/**
     * @brief The one path to the display UART (R9).
     *
     * Every frame for the display goes through sendMessage(): radio answers forwarded
     * by radio_task, SET mirroring, answers to display queries (the display CATHandler
     * replies through this channel), UI popups, UIBL, UIPS and the transverter FA/FB
     * refresh. While the display has switched communication off (UIDE0) every frame is
     * dropped. Only sendCommsControl(), the UIDE answer, still reaches it, so the display
     * can read the state back and switch it on again.
     *
     * A frame that does not reach an attached display (UIDE0 or a UART error) rolls back
     * the display dedup slot ForwardingPolicy committed for it, so the next identical
     * value is sent.
     *
     * The receive side delegates to the attached UART. Thread-safe: the UART pointer and
     * every other mutable member are atomic.
     *
     * RadioManager owns it by value.
     */
class DisplaySink final : public ISerialChannel {
public:
    // While asleep: UIPS1; then UIPS; at most this often.
    static constexpr uint64_t WAKE_DEBOUNCE_US = 100'000;
    // While awake: UIPS; at most this often, so a stale awake flag self-corrects.
    static constexpr uint64_t STATE_QUERY_INTERVAL_US = 15'000'000;

    explicit DisplaySink(RadioState &state) : state_(state) {}

    DisplaySink(const DisplaySink &) = delete;
    DisplaySink &operator=(const DisplaySink &) = delete;
    DisplaySink(DisplaySink &&) = delete;
    DisplaySink &operator=(DisplaySink &&) = delete;

    // The display UART; nullptr detaches.
    void attach(ISerialChannel *uart);
    bool isAttached() const { return uart_.load(std::memory_order_acquire) != nullptr; }

    // The gated write. ESP_OK when written; ESP_ERR_INVALID_STATE when no UART is
    // attached or UIDE0 is in force; otherwise the UART's error.
    esp_err_t sendMessage(std::string_view frames) override;

    // The UIDE answer only: written whatever UIDE says.
    esp_err_t sendCommsControl(std::string_view frame);

    // Panel input at nowUs. A sleeping display gets UIPS1; then UIPS; (the query
    // re-syncs the awake flag if it is wrong); an awake one gets UIPS; at most every
    // STATE_QUERY_INTERVAL_US.
    void signalUserActivity(uint64_t nowUs);

    // UIPS answer from the display.
    void setAwake(bool awake);
    bool isAwake() const { return awake_.load(std::memory_order_relaxed); }

    // UIDE state: false (UIDE0) drops every frame but the UIDE answer.
    bool communicationEnabled() const { return communicationEnabled_.load(std::memory_order_relaxed); }
    void setCommunicationEnabled(bool enabled);
    // UIPT answer from the display (0 = screensaver off).
    void setScreensaverTimeout(uint8_t minutes);

    // ISerialChannel receive side and diagnostics: the attached UART's.
    bool hasMessage() const override;
    std::pair<esp_err_t, std::string> getMessage() override;
    std::pair<esp_err_t, std::string_view> getMessageView() override;
    uint32_t getSendFailureCount() const override;
    void setOnFrameCallback(std::function<void()> callback) override;

private:
    // Writes to uart; on failure undoes the dedup commit and logs (rate-limited).
    esp_err_t write(ISerialChannel &uart, std::string_view frames);

    RadioState &state_;
    std::atomic<ISerialChannel *> uart_{nullptr};
    std::atomic<uint64_t> lastFailureLogUs_{0};
    std::atomic<bool> communicationEnabled_{true};
    std::atomic<bool> awake_{true};       // Screensaver state as the display last reported it
    std::atomic<uint64_t> lastUipsUs_{0}; // Last UIPS1;/UIPS; sent, for the wake debounce and query interval

    static constexpr const char *TAG = "DisplaySink";
};

} // namespace radio
