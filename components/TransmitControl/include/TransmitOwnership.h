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
 * The radio is the authority. onRadioReportedTx(), onRadioSentTx() and onRadioReportedRx()
 * apply its reports under the same mutex as local acquire/release and the tx_timeout task.
 *
 * The time limit covers a transmission ARCI commanded. In SEND and DATA SEND it is the one
 * set here (30 s until the display sets another, UITL); TX Tune keeps FIXED_LIMIT_US. One
 * keyed at the radio (MIC PTT, a Remoterig) is not ours to end: RX; does not open that
 * contact. It lasts as long as the radio keeps reporting TX.
 */
class TransmitOwnership {
public:
    // The settable limit of a commanded SEND or DATA SEND, in whole seconds.
    static constexpr uint32_t DEFAULT_LIMIT_S = 30;
    static constexpr uint32_t MIN_LIMIT_S = 30;
    static constexpr uint32_t MAX_LIMIT_S = 600;
    // The limit of a commanded TX Tune, and of a commanded TX that comes back after it was
    // ended here, because its RX; was lost.
    static constexpr uint64_t FIXED_LIMIT_US = uint64_t{30} * 1000 * 1000;
    // How long any TX is kept after the radio's last report of it.
    static constexpr uint64_t SILENT_RADIO_LIMIT_US = uint64_t{30} * 1000 * 1000;
    // A TX report older than this says nothing about now. IF; is polled every 500 ms
    // while transmitting, so a few lost answers fit in.
    static constexpr uint64_t REPORT_FRESH_US = uint64_t{3} * 1000 * 1000;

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

    // The radio reports TX (IF P8=1). Without an owner Remote takes TX. An existing owner
    // is kept.
    void onRadioReportedTx(uint64_t nowUs);

    // The radio sent TX by itself (TXn;). Remote takes TX. A transmission that is on goes
    // on: its start and its time limit stay.
    void onRadioSentTx(uint64_t nowUs, TransmitMode mode);

    // The radio reports RX (IF P8=0 or RX;). Ends TX if it was active.
    RxReport onRadioReportedRx();

    // Commanded by ARCI: the limit after the start. Any TX: SILENT_RADIO_LIMIT_US after the
    // last report of it, so when the radio no longer answers.
    bool isTimedOut(uint64_t nowUs) const;

    // Also counts for a transmission that is on, from its start. False, and nothing
    // changes, outside MIN_LIMIT_S..MAX_LIMIT_S.
    bool setCommandedLimitSeconds(uint32_t seconds);
    uint32_t commandedLimitSeconds() const;

    // The radio itself reported TX just now.
    bool isConfirmedByRadio(uint64_t nowUs) const;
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
    uint64_t reportedUs_{0}; // Last TX report of the radio, 0 for none in this transmission
    // A source of ours sent TX and the radio has not reported RX since. Outlives the owner:
    // a TX that comes back after a lost RX; is limited again.
    bool commanded_{false};
    bool cameBack_{false}; // This transmission is such a one
    uint32_t commandedLimitS_{DEFAULT_LIMIT_S}; // RAM only
};

} // namespace radio
