#include "ControlLease.h"

namespace radio {

bool ControlLease::tryAcquire(const CommandSource source, const int priority, const uint64_t nowUs,
                              const uint64_t durationUs)
{
    RtosLockGuard<RtosMutex> lock(mutex_);
    const uint64_t newExpiryUs = nowUs + durationUs;

    if (owner_ == source) {
        expiryUs_ = newExpiryUs;
        return true;
    }
    const bool expired = !owner_ || expiryUs_ <= nowUs;
    const bool outranks = priority > priority_;
    const bool equalNearExpiry = priority == priority_ && expiryUs_ - nowUs <= EQUAL_PRIORITY_GRACE_US;
    if (expired || outranks || equalNearExpiry) {
        grantLocked(source, priority, newExpiryUs);
        return true;
    }
    return false;
}

void ControlLease::release(const CommandSource source)
{
    RtosLockGuard<RtosMutex> lock(mutex_);
    if (owner_ == source) {
        clearLocked();
    }
}

void ControlLease::forceRelease()
{
    RtosLockGuard<RtosMutex> lock(mutex_);
    clearLocked();
}

std::optional<CommandSource> ControlLease::owner() const
{
    RtosLockGuard<RtosMutex> lock(mutex_);
    return owner_;
}

void ControlLease::grantLocked(const CommandSource source, const int priority, const uint64_t expiryUs)
{
    owner_ = source;
    priority_ = priority;
    expiryUs_ = expiryUs;
}

void ControlLease::clearLocked()
{
    owner_.reset();
    priority_ = -1;
    expiryUs_ = 0;
}

} // namespace radio
