#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>
#include "RadioCommand.h"

namespace radio
{

    /**
     * @brief Remembers which interface sent a READ, so the radio's answer goes back to it.
     *
     * One slot per 2-char CAT prefix (compact hash, no heap). A slot holds the source,
     * the exact prefix (rejects hash collisions), a pending count and the time of the
     * last query. Entries expire after ORIGIN_TTL_US.
     *
     * Burst-aware: N same-prefix queries from one source before any answer (e.g. an AI0
     * client sending EX001;EX002;EX003;) get N answers, one per consume(). The slot is
     * released after the last one, so a later answer with the same prefix (e.g. the
     * display polling shortly after) falls through to ForwardingPolicy's AI checks.
     *
     * Pure (no RTOS calls). Lock-free: the timestamp is published last (release) and
     * read first (acquire), so a reader never sees a new timestamp with old metadata.
     */
    class QueryOriginRouter
    {
    public:
        struct Match
        {
            CommandSource source;
            // The client was already answered from the cache: suppress forwarding the
            // radio's answer to it, but still treat the answer as claimed.
            bool cacheServed;
        };

        // Records the origin of a READ about to reach the radio (or answered from the
        // cache when cacheServed). A fresh unconsumed slot for the same prefix and source
        // counts one more pending answer; anything else overwrites the slot.
        void note(std::string_view prefix, CommandSource src, uint64_t nowUs, bool cacheServed);

        // Claims one pending answer for prefix. Nullopt when there is no fresh origin.
        // Releases the slot when the last pending answer is claimed.
        std::optional<Match> consume(std::string_view prefix, uint64_t nowUs);

    private:
        static constexpr size_t ORIGIN_TABLE_SIZE = 128;
        static constexpr uint64_t ORIGIN_TTL_US = 2000000; // 2s window to match answer to origin
        static constexpr int ORIGIN_CACHE_SERVED_BIT = 0x100; // cached response already sent to client

        static constexpr uint8_t originHash(const char c1, const char c2)
        {
            return static_cast<uint8_t>(((static_cast<unsigned>(c1) * 31) + static_cast<unsigned>(c2)) %
                                        ORIGIN_TABLE_SIZE);
        }
        static constexpr uint16_t originPrefix(const char c1, const char c2)
        {
            return static_cast<uint16_t>((static_cast<uint16_t>(static_cast<uint8_t>(c1)) << 8) |
                                         static_cast<uint8_t>(c2));
        }

        std::array<std::atomic<uint64_t>, ORIGIN_TABLE_SIZE> time_{};     // 0 == empty/consumed
        std::array<std::atomic<int>, ORIGIN_TABLE_SIZE> source_{};        // int(CommandSource) | cache-served bit
        std::array<std::atomic<uint16_t>, ORIGIN_TABLE_SIZE> prefix_{};   // exact prefix, validates the hash slot
        // Outstanding answers for the slot's source (e.g. 3 for EX001;EX002;EX003;).
        // Meaningful only while time_ for the slot is nonzero.
        std::array<std::atomic<uint8_t>, ORIGIN_TABLE_SIZE> pending_{};

        static constexpr const char *TAG = "QueryOrigin";
    };

} // namespace radio
