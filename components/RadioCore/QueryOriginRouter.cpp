#include "QueryOriginRouter.h"

#include "esp_log.h"

namespace radio
{

    void QueryOriginRouter::note(const std::string_view prefix, const CommandSource src, const uint64_t nowUs,
                                 const bool cacheServed)
    {
        if (prefix.size() < 2)
            return;
        const uint8_t id = originHash(prefix[0], prefix[1]);
        const uint16_t pfx = originPrefix(prefix[0], prefix[1]);
        const uint64_t existingTime = time_[id].load(std::memory_order_relaxed);
        const uint16_t existingPfx = prefix_[id].load(std::memory_order_relaxed);
        const int existingSrcVal = source_[id].load(std::memory_order_relaxed);
        const bool sameSlotSameSource = existingTime != 0 && (nowUs - existingTime) <= ORIGIN_TTL_US &&
                                        existingPfx == pfx && (existingSrcVal & 0xFF) == static_cast<int>(src);
        if (sameSlotSameSource)
        {
            // Burst of same-prefix queries from the same source before any answer
            // arrived: count one more pending answer instead of clobbering the slot, so
            // each queued query still gets its own answer (see consume). The cache-served
            // bit is left untouched here; it is only set on the overwrite path below,
            // when the pending count resets to 1. A mixed burst of cache-served and real
            // queries for one prefix and source is rare and not handled specially.
            const uint8_t prevPending = pending_[id].load(std::memory_order_relaxed);
            const uint8_t newPending = (prevPending < 255) ? static_cast<uint8_t>(prevPending + 1) : 255;
            pending_[id].store(newPending, std::memory_order_relaxed);
            // Publish the timestamp last so a matcher never observes a refreshed
            // timestamp before the incremented pending count.
            time_[id].store(nowUs, std::memory_order_release);
            ESP_LOGV(TAG, "Accumulated origin for %c%c -> %d, pending=%u at %llu us", prefix[0], prefix[1],
                     static_cast<int>(src), newPending, static_cast<unsigned long long>(nowUs));
            return;
        }
        prefix_[id].store(pfx, std::memory_order_relaxed);
        int srcVal = static_cast<int>(src);
        if (cacheServed)
            srcVal |= ORIGIN_CACHE_SERVED_BIT;
        source_[id].store(srcVal, std::memory_order_relaxed);
        pending_[id].store(1, std::memory_order_relaxed);
        // Publish the timestamp last so a matcher never observes a new timestamp with
        // the previous slot's source/prefix/pending metadata.
        time_[id].store(nowUs, std::memory_order_release);
        ESP_LOGV(TAG, "Recorded origin for %c%c -> %d%s at %llu us", prefix[0], prefix[1], static_cast<int>(src),
                 cacheServed ? " (cache-served)" : "", static_cast<unsigned long long>(nowUs));
    }

    std::optional<QueryOriginRouter::Match> QueryOriginRouter::consume(const std::string_view prefix,
                                                                       const uint64_t nowUs)
    {
        if (prefix.size() < 2)
            return std::nullopt;
        const uint8_t id = originHash(prefix[0], prefix[1]);
        uint64_t t = time_[id].load(std::memory_order_acquire);
        if (t == 0 || (nowUs - t) > ORIGIN_TTL_US)
        {
            return std::nullopt; // stale or no origin
        }
        if (prefix_[id].load(std::memory_order_relaxed) != originPrefix(prefix[0], prefix[1]))
        {
            return std::nullopt; // hash collision: this slot belongs to another command
        }
        const int srcInt = source_[id].load(std::memory_order_relaxed);

        // Counted consume: decrement the pending count and release the slot (CAS the
        // timestamp read above to 0) only when it reaches zero. CAS against that
        // timestamp so a note() that concurrently recorded a newer query for this
        // prefix is not clobbered.
        const uint8_t prevPending = pending_[id].load(std::memory_order_relaxed);
        const uint8_t newPending = (prevPending > 0) ? static_cast<uint8_t>(prevPending - 1) : 0;
        pending_[id].store(newPending, std::memory_order_relaxed);
        if (newPending == 0)
        {
            time_[id].compare_exchange_strong(t, 0, std::memory_order_release, std::memory_order_relaxed);
        }

        return Match{static_cast<CommandSource>(srcInt & 0xFF), (srcInt & ORIGIN_CACHE_SERVED_BIT) != 0};
    }

} // namespace radio
