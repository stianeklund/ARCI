#pragma once

#include <atomic>
#include <cstdint>

namespace radio
{

    /**
     * @brief Bounds the log output for repeated dropped radio frames.
     *
     * A full radio-TX queue drops frames in bursts (tens per second). Logging each one
     * synchronously on the 115200-baud console costs ~9 ms per line in the dropping
     * task and buries the rest of the log. recordDrop() lets at most one line through
     * per INTERVAL_US and hands that line the number of drops it stands for, including
     * the drops folded into it since the previous line.
     *
     * Lock-free: callers run on several tasks (encoder, radio, USB, display dispatch).
     */
    class DropLogThrottle
    {
    public:
        static constexpr uint64_t INTERVAL_US = 1'000'000;

        // Counts one drop at nowUs. Returns the number of drops the caller must report
        // in one line now, or 0 when the caller must not log (the drop is folded into
        // another line).
        uint32_t recordDrop(const uint64_t nowUs)
        {
            pendingDrops_.fetch_add(1, std::memory_order_relaxed);
            uint64_t lastLogUs = lastLogUs_.load(std::memory_order_relaxed);
            // Compared as nowUs < lastLogUs + INTERVAL_US: another task may have stamped a
            // lastLogUs later than this caller's nowUs, and nowUs - lastLogUs would wrap.
            if (hasLogged_.load(std::memory_order_relaxed) && nowUs < lastLogUs + INTERVAL_US)
            {
                return 0;
            }
            if (!lastLogUs_.compare_exchange_strong(lastLogUs, nowUs, std::memory_order_relaxed))
            {
                return 0; // another task won this interval's line
            }
            hasLogged_.store(true, std::memory_order_relaxed);
            return pendingDrops_.exchange(0, std::memory_order_relaxed);
        }

    private:
        std::atomic<uint64_t> lastLogUs_{0};
        std::atomic<uint32_t> pendingDrops_{0};
        std::atomic<bool> hasLogged_{false};
    };

} // namespace radio
