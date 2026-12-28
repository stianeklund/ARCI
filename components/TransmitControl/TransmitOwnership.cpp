#include "TransmitOwnership.h"
#include "esp_log.h"

namespace radio {

namespace {
constexpr const char *TAG = "TransmitOwnership";
}

bool TransmitOwnership::tryAcquire(const CommandSource source, const uint64_t nowUs,
                                   const std::optional<TransmitMode> mode)
{
    RtosLockGuard<RtosMutex> lock(mutex_);

    if (owner_ && *owner_ != source) {
        if (!isTimedOutLocked(nowUs)) {
            ESP_LOGD(TAG, "TX denied: owned by source %d, requested by %d", static_cast<int>(*owner_),
                     static_cast<int>(source));
            return false;
        }
        ESP_LOGI(TAG, "TX ownership of source %d timed out, allowing source %d", static_cast<int>(*owner_),
                 static_cast<int>(source));
    }

    const bool newTransmission = owner_ != source;
    if (newTransmission) {
        ESP_LOGI(TAG, "TX ownership: source %d -> %d", sourceLogId(owner_), static_cast<int>(source));
        activationUs_ = nowUs;
        mode_ = mode.value_or(TransmitMode::Send);
    } else if (mode) {
        mode_ = *mode;
    }
    owner_ = source;
    if (source == CommandSource::Remote) {
        reportedUs_ = nowUs;
    } else {
        commanded_ = true;
    }
    transmitting_.store(true, std::memory_order_release);
    return true;
}

bool TransmitOwnership::release(const CommandSource source)
{
    RtosLockGuard<RtosMutex> lock(mutex_);
    if (owner_ != source) {
        ESP_LOGW(TAG, "TX release denied: owned by source %d, requested by %d", sourceLogId(owner_),
                 static_cast<int>(source));
        return false;
    }
    clearLocked();
    ESP_LOGI(TAG, "TX released by source %d", static_cast<int>(source));
    return true;
}

bool TransmitOwnership::forceRelease()
{
    RtosLockGuard<RtosMutex> lock(mutex_);
    if (!owner_) {
        return false;
    }
    ESP_LOGW(TAG, "TX force released (previous owner: %d)", static_cast<int>(*owner_));
    clearLocked();
    return true;
}

void TransmitOwnership::onRadioReportedTx(const uint64_t nowUs)
{
    RtosLockGuard<RtosMutex> lock(mutex_);
    reportedUs_ = nowUs;
    if (owner_) {
        return;
    }
    ESP_LOGI(TAG, "Radio reports TX without an owner: Remote takes TX");
    owner_ = CommandSource::Remote;
    mode_ = TransmitMode::Send;
    activationUs_ = nowUs;
    transmitting_.store(true, std::memory_order_release);
}

void TransmitOwnership::onRadioSentTx(const uint64_t nowUs, const TransmitMode mode)
{
    RtosLockGuard<RtosMutex> lock(mutex_);
    if (owner_ != CommandSource::Remote) {
        ESP_LOGI(TAG, "Radio sent TX: source %d -> Remote", sourceLogId(owner_));
    }
    if (!owner_) {
        activationUs_ = nowUs;
    }
    owner_ = CommandSource::Remote;
    mode_ = mode;
    reportedUs_ = nowUs;
    transmitting_.store(true, std::memory_order_release);
}

TransmitOwnership::RxReport TransmitOwnership::onRadioReportedRx()
{
    RtosLockGuard<RtosMutex> lock(mutex_);
    const RxReport report{owner_.has_value(), owner_};
    clearLocked();
    commanded_ = false;
    return report;
}

bool TransmitOwnership::isTimedOut(const uint64_t nowUs) const
{
    RtosLockGuard<RtosMutex> lock(mutex_);
    return isTimedOutLocked(nowUs);
}

bool TransmitOwnership::isConfirmedByRadio(const uint64_t nowUs) const
{
    RtosLockGuard<RtosMutex> lock(mutex_);
    // A report newer than the caller's clock reading is fresh.
    return reportedUs_ != 0 && (nowUs <= reportedUs_ || nowUs - reportedUs_ <= REPORT_FRESH_US);
}

std::optional<CommandSource> TransmitOwnership::owner() const
{
    RtosLockGuard<RtosMutex> lock(mutex_);
    return owner_;
}

TransmitOwnership::Snapshot TransmitOwnership::snapshot() const
{
    RtosLockGuard<RtosMutex> lock(mutex_);
    return {owner_.has_value(), owner_, mode_, activationUs_};
}

bool TransmitOwnership::isTimedOutLocked(const uint64_t nowUs) const
{
    // nowUs can be older than the activation when a caller sampled the clock before
    // another task acquired TX; that transmission has not timed out.
    const uint64_t sinceUs = commanded_ ? activationUs_ : reportedUs_;
    return owner_ && nowUs > sinceUs && nowUs - sinceUs > TIMEOUT_US;
}

void TransmitOwnership::clearLocked()
{
    owner_.reset();
    mode_ = TransmitMode::Send;
    activationUs_ = 0;
    reportedUs_ = 0;
    transmitting_.store(false, std::memory_order_release);
}

} // namespace radio
