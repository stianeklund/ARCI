#pragma once

#include <cstdint>
#include <optional>
#include "RadioCommand.h"
#include "rtos_mutex.h"

namespace radio {

/**
 * @brief Short-lived claim on VFO/mode control, so two sources do not fight over it.
 *
 * The owner refreshes the lease on every change. Another source takes over when the
 * lease expired, when its priority is higher, or at equal priority within the last
 * EQUAL_PRIORITY_GRACE_US before expiry. All state is guarded by one mutex; task
 * context only.
 */
class ControlLease {
public:
    // During an encoder turn the lease is refreshed every ~15 ms, with the final update
    // within 50 ms of the last edge, so 250 ms never expires mid-gesture. Gesture end
    // releases it explicitly (EncoderHandler); this is the ceiling if a release is
    // missed. Do not go below ~120 ms.
    static constexpr uint64_t DEFAULT_DURATION_US = 250'000;

    // Small enough that an equal-priority pair (e.g. USB0 and TCP0) cannot ping-pong
    // ownership for most of the lease window.
    static constexpr uint64_t EQUAL_PRIORITY_GRACE_US = 40'000;

    bool tryAcquire(CommandSource source, int priority, uint64_t nowUs, uint64_t durationUs = DEFAULT_DURATION_US);
    void release(CommandSource source);
    void forceRelease();
    std::optional<CommandSource> owner() const;

private:
    void grantLocked(CommandSource source, int priority, uint64_t expiryUs);
    void clearLocked();

    mutable RtosMutex mutex_;
    std::optional<CommandSource> owner_;
    int priority_{-1};
    uint64_t expiryUs_{0};
};

} // namespace radio
