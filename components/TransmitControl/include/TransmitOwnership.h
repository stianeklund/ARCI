#pragma once

#include <atomic>
#include <cstdint>
#include <optional>
#include "RadioCommand.h"
#include "rtos_mutex.h"

namespace radio {

// TX P1 in the CAT spec: 0 = SEND (MIC), 1 = DATA SEND (ACC2/USB), 2 = TX Tune.
enum class TransmitMode : uint8_t { Send = 0, DataSend = 1, Tune = 2 };

// A source as the int printed in log lines, -1 for none.
constexpr int sourceLogId(const std::optional<CommandSource> source)
{
    return source ? static_cast<int>(*source) : -1;
}

/**
 * @brief Who keyed the transmitter, since when, and in which mode.
 *
 * Invariant: there is an owner exactly while transmitting, and the activation time
 * is set exactly then. One mutex guards owner, mode and activation time together, so
 * a reader never mixes two transmissions. isTransmitting() is the one lock-free read;
 * it is written only under the mutex. Task context only, never from an ISR.
 *
 * The radio is the authority. onRadioReportedTx() and onRadioReportedRx() apply its
 * IF P8 reports under the same mutex as local acquire/release and the tx_timeout task.
 */
class TransmitOwnership {
public:
    static constexpr uint64_t TIMEOUT_US = uint64_t{30} * 1000 * 1000;

    struct Snapshot {
        bool transmitting;
        std::optional<CommandSource> owner;
        TransmitMode mode;
        uint64_t sinceUs; // 0 while receiving
    };

    struct RxReport {
        bool wasTransmitting;
        std::optional<CommandSource> previousOwner;
    };

    // Takes TX for source. Fails while another source owns a transmission that has not
    // timed out. A same-owner re-acquire keeps the activation time, so a repeated poll
    // cannot postpone the timeout. mode updates the mode when given; a new transmission
    // without one starts in Send.
    bool tryAcquire(CommandSource source, uint64_t nowUs, std::optional<TransmitMode> mode = std::nullopt);

    // Ends TX if source owns it.
    bool release(CommandSource source);

    // Ends TX whoever owns it. False when not transmitting.
    bool forceRelease();

    // The radio reports TX (IF P8=1). Without an owner the radio was keyed externally
    // (e.g. MIC PTT): Remote takes TX so the timeout covers it. An existing owner is kept.
    void onRadioReportedTx(uint64_t nowUs);

    // The radio reports RX (IF P8=0). Ends TX if it was active.
    RxReport onRadioReportedRx();

    bool isTimedOut(uint64_t nowUs) const;
    bool isTransmitting() const { return transmitting_.load(std::memory_order_acquire); }
    std::optional<CommandSource> owner() const;
    Snapshot snapshot() const;

private:
    bool isTimedOutLocked(uint64_t nowUs) const;
    void clearLocked();

    mutable RtosMutex mutex_;
    std::atomic<bool> transmitting_{false};
    std::optional<CommandSource> owner_;
    TransmitMode mode_{TransmitMode::Send};
    uint64_t activationUs_{0};
};

} // namespace radio
