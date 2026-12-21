#include "OpenRrc.h"
#include "RadioTxScheduler.h"
#include "esp_log.h"

namespace radio {

namespace {
constexpr auto TAG = "OpenRrc";
}

OpenRrc::OpenRrc(const RadioState &state, RadioTxScheduler &radioTx) : state_(state), radioTx_(radioTx) {}

constexpr std::string_view OpenRrc::frameFor(const Request kind)
{
    switch (kind) {
    case Request::MuteSet:
        return "RRM1;";
    case Request::MuteClear:
        return "RRM0;";
    case Request::MuteQuery:
        break;
    }
    return "RRM;";
}

bool OpenRrc::linkReady() const
{
    return state_.powerOn.load() && state_.radioConnected.load() && state_.powerOffRequestTime.load() == 0;
}

bool OpenRrc::send(const Request kind, const uint64_t nowUs)
{
    if (!enabled_ || !linkReady()) {
        return false;
    }
    // Recorded before the send: the reply can arrive on another task at once.
    pending_ = PendingRequest{kind, nowUs};
    if (!radioTx_.send(frameFor(kind))) {
        pending_.reset();
        return false;
    }
    return true;
}

bool OpenRrc::awaiting(const Request kind, const uint64_t nowUs) const
{
    return pending_ && pending_->kind == kind && nowUs >= pending_->sentUs &&
           nowUs - pending_->sentUs <= REPLY_WINDOW_US;
}

void OpenRrc::onFrame(const std::string_view frame, const uint64_t nowUs)
{
    // RRM is the only OpenRRC command so far; new ones are routed here.
    onMuteReply(frame, nowUs);
}

void OpenRrc::onMuteReply(const std::string_view frame, const uint64_t nowUs)
{
    const std::optional<MuteStatus> reply = parseMuteReply(frame);
    // A query accepts any status; a set or clear only the override it asked for.
    const bool answersPending =
        reply && (awaiting(Request::MuteQuery, nowUs) ||
                  awaiting(reply->overrideOn ? Request::MuteSet : Request::MuteClear, nowUs));
    if (!answersPending || !enabled_ || !linkReady()) {
        ESP_LOGD(TAG, "Reply ignored: %.*s", static_cast<int>(frame.size()), frame.data());
        return;
    }
    // One reply per request: a later duplicate is unsolicited.
    pending_.reset();
    muteStatus_ = reply;
    ESP_LOGI(TAG, "Mute override %s, audio %s", reply->overrideOn ? "on" : "off", reply->audioOff ? "off" : "on");
}

void OpenRrc::onRadioPowerOn(const uint64_t nowUs)
{
    if (!enabled_) {
        return;
    }
    powerOnQueryActive_ = true;
    powerOnQueriesSent_ = 1;
    (void)send(Request::MuteQuery, nowUs);
}

void OpenRrc::service(const uint64_t nowUs)
{
    if (!powerOnQueryActive_) {
        return;
    }
    if (!linkReady()) {
        reset();
        return;
    }
    if (muteStatus_.has_value() || !enabled_) {
        powerOnQueryActive_ = false;
        return;
    }
    // Still waiting for the answer to the latest attempt.
    if (pending_ && (nowUs < pending_->sentUs || nowUs - pending_->sentUs < POWER_ON_RETRY_US)) {
        return;
    }
    if (powerOnQueriesSent_ >= POWER_ON_QUERY_ATTEMPTS) {
        powerOnQueryActive_ = false;
        pending_.reset(); // a late reply is no longer solicited
        ESP_LOGW(TAG, "Mute status unknown: no reply after %u queries", static_cast<unsigned>(powerOnQueriesSent_));
        return;
    }
    ++powerOnQueriesSent_;
    (void)send(Request::MuteQuery, nowUs);
}

void OpenRrc::reset()
{
    muteStatus_.reset();
    pending_.reset();
    powerOnQueryActive_ = false;
}

bool OpenRrc::requestMute(const bool mute, const uint64_t nowUs)
{
    // A deliberate set supersedes the power-on query; a later retry must not
    // replace this request.
    powerOnQueryActive_ = false;
    if (!enabled_) {
        return false;
    }
    // Unknown until the server confirms: a lost request must not leave the old status looking current.
    muteStatus_.reset();
    const bool sent = send(mute ? Request::MuteSet : Request::MuteClear, nowUs);
    if (sent) {
        ESP_LOGI(TAG, "Mute %s requested", mute ? "set" : "clear");
    } else {
        ESP_LOGW(TAG, "Mute %s not sent (radio off, disconnected or power-off pending)", mute ? "set" : "clear");
    }
    return sent;
}

bool OpenRrc::releaseMuteAfterAdjust(const bool panelWasMuted, const uint64_t nowUs)
{
    if (!enabled_ || awaiting(Request::MuteClear, nowUs)) {
        return true;
    }
    // The override may predate the panel latch (another controller, an ARCI restart)
    // or a set may still be in flight. Unknown counts as possibly on.
    const bool overrideMayBeOn = panelWasMuted || awaiting(Request::MuteSet, nowUs) || !muteStatus_.has_value() ||
                                 muteStatus_->overrideOn;
    if (!overrideMayBeOn) {
        return true;
    }
    return requestMute(false, nowUs);
}

} // namespace radio
