#pragma once

#include <cstdint>
#include <optional>
#include <string_view>
#include "RadioState.h"
#include "sdkconfig.h"

namespace radio {

class RadioTxScheduler;

// The single place the OpenRRC opt-in Kconfig option is read.
#ifdef CONFIG_RADIOCORE_OPENRRC
inline constexpr bool OPENRRC_OPT_IN = true;
#else
inline constexpr bool OPENRRC_OPT_IN = false;
#endif

/**
     * @brief Client for the OpenRRC server's extension commands.
     *
     * OpenRRC commands are not Kenwood commands. They travel through the control-side
     * RRC to the radio-side OpenRRC server, which answers them itself and does not
     * forward them to the radio. Nothing is sent unless the opt-in is on (a compatible
     * server is attached), the radio is powered on and connected, and no user
     * power-off is pending. Requests are absolute, never toggles.
     *
     * Features:
     *  - Temporary RTP audio mute (RRM): RRM1; set, RRM0; clear, RRM; query; the
     *    server answers RRMxy;. Driven by the AF gain push button (MultiEncoderHandler);
     *    no CAT or UI command. The status changes only on a well-formed reply that
     *    matches the outstanding request and arrives within REPLY_WINDOW_US of it.
     *
     * Not thread-safe: every call runs under RadioManager's dispatch lock, which
     * RadioManager takes in its forwarders. RadioManager owns it by value.
     */
class OpenRrc {
public:
    /// The server's answer RRMxy;
    struct MuteStatus {
        bool overrideOn; // x: the temporary mute override is set
        bool audioOff;   // y: RTP audio is effectively off (override, or the server's saved setting)

        bool operator==(const MuteStatus &) const = default;
    };

    // A reply confirms a request only when it arrives within this time of it.
    static constexpr uint64_t REPLY_WINDOW_US = 5'000'000;
    // The power-on query is repeated after this long without a reply, up to
    // POWER_ON_QUERY_ATTEMPTS sends in total.
    static constexpr uint64_t POWER_ON_RETRY_US = 2'000'000;
    static constexpr uint8_t POWER_ON_QUERY_ATTEMPTS = 3;

    // Every OpenRRC command prefix. RRM is the only one so far.
    static constexpr bool isOpenRrcFrame(const std::string_view frame) { return frame.starts_with("RRM"); }

    // RRMxy; with x, y in {0, 1}; nullopt for anything else.
    static constexpr std::optional<MuteStatus> parseMuteReply(const std::string_view frame)
    {
        const auto isBit = [](const char c) { return c == '0' || c == '1'; };
        if (frame.size() != 6 || !frame.starts_with("RRM") || !isBit(frame[3]) || !isBit(frame[4]) ||
            frame[5] != ';') {
            return std::nullopt;
        }
        return MuteStatus{frame[3] == '1', frame[4] == '1'};
    }

    // state: power, connection and power-off flags (read only). radioTx: the paced
    // radio-TX path every frame goes through.
    OpenRrc(const RadioState &state, RadioTxScheduler &radioTx);

    OpenRrc(const OpenRrc &) = delete;
    OpenRrc &operator=(const OpenRrc &) = delete;

    bool enabled() const { return enabled_; }
    // Starts as OPENRRC_OPT_IN and never changes at runtime; only tests call this.
    void setEnabled(const bool enabled) { enabled_ = enabled; }

    // --- Lifecycle ---

    // An OpenRRC frame from the radio UART (isOpenRrcFrame).
    void onFrame(std::string_view frame, uint64_t nowUs);

    // The radio confirmed a power-on: query the server's state (RRM;). service()
    // repeats it every POWER_ON_RETRY_US without a reply, POWER_ON_QUERY_ATTEMPTS
    // sends in total, then leaves the state unknown.
    void onRadioPowerOn(uint64_t nowUs);
    // Call about once per second (TxSafetyMonitor tick).
    void service(uint64_t nowUs);

    // Power-off or disconnect: forget the server state, the outstanding request and
    // the power-on query, so nothing carries over into the next session.
    void reset();

    // --- Temporary RTP mute ---

    // Sends RRM1; (mute) or RRM0; and ends a running power-on query. The status is
    // unknown until the server answers. True when the frame was handed to the radio-TX path.
    bool requestMute(bool mute, uint64_t nowUs);

    // An accepted AF gain adjustment ends the mute. Sends RRM0; unless the override
    // is confirmed off or a clear is already awaiting its reply. panelWasMuted: the
    // AF button's mute latch was set before this adjustment. False only when a clear
    // was due but could not be sent.
    bool releaseMuteAfterAdjust(bool panelWasMuted, uint64_t nowUs);

    // nullopt: unknown (no matching reply since power-on).
    std::optional<MuteStatus> muteStatus() const { return muteStatus_; }

private:
    enum class Request : uint8_t { MuteQuery, MuteClear, MuteSet };

    struct PendingRequest {
        Request kind;
        uint64_t sentUs;
    };

    bool linkReady() const;
    bool send(Request kind, uint64_t nowUs);
    // A request of this kind is outstanding and its reply window is still open.
    bool awaiting(Request kind, uint64_t nowUs) const;
    void onMuteReply(std::string_view frame, uint64_t nowUs);

    static constexpr std::string_view frameFor(Request kind);

    const RadioState &state_;
    RadioTxScheduler &radioTx_;
    bool enabled_ = OPENRRC_OPT_IN;
    std::optional<MuteStatus> muteStatus_;
    std::optional<PendingRequest> pending_;
    // Power-on query: true while retries may follow; sends made so far.
    bool powerOnQueryActive_ = false;
    uint8_t powerOnQueriesSent_ = 0;
};

} // namespace radio
