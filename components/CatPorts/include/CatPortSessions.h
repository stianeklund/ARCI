#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string_view>
#include "AiMode.h"
#include "CatPort.h"

namespace radio {

// Lightweight per-interface query tracking for AI0 isolation.
// Only queries from THIS interface are recorded here, so AI0 mode
// can distinguish "I queried IF" from "the display queried IF".
// Uses a compact 16-slot table instead of a full CommandTimestampTracker
// because there is one per interface.
// Slots are found by a linear scan over all SLOTS entries rather than
// direct cmdHash(cmd) % SLOTS indexing: two prefixes can share the low
// 4 bits of that hash (e.g. "VD" and "MD" both land on the same slot),
// and direct indexing let one overwrite the other's pending query.
// SLOTS is small (16), so the scan cost is trivial.
struct LightQueryTracker {
    static constexpr size_t SLOTS = 16;
    static constexpr uint64_t TTL_US = 5000000; // 5 seconds
    struct Entry {
        std::atomic<uint16_t> hash{0};
        std::atomic<uint64_t> timestamp{0}; // 0 == empty/consumed
    };
    std::array<Entry, SLOTS> entries{};

    static uint16_t cmdHash(const std::string_view cmd)
    {
        if (cmd.size() < 2) return 0;
        return (static_cast<uint16_t>(static_cast<unsigned char>(cmd[0])) << 8) |
               static_cast<uint16_t>(static_cast<unsigned char>(cmd[1]));
    }

    // Refreshes an existing entry for this hash if one exists; else
    // claims the first empty or expired slot; else, if the table is
    // fully saturated with live entries, overwrites the globally
    // oldest one so a burst of distinct queries can't wedge the
    // tracker (bounded, no allocation, no logging dependency).
    void recordQuery(const std::string_view cmd, const uint64_t time)
    {
        const uint16_t h = cmdHash(cmd);
        int freeIdx = -1;
        size_t oldestIdx = 0;
        uint64_t oldestTime = 0;
        for (size_t i = 0; i < SLOTS; ++i) {
            auto &e = entries[i];
            const uint16_t eh = e.hash.load(std::memory_order_relaxed);
            const uint64_t et = e.timestamp.load(std::memory_order_relaxed);
            if (eh == h && et > 0) {
                e.timestamp.store(time, std::memory_order_relaxed);
                return; // refreshed the existing entry for this prefix
            }
            if (freeIdx < 0 && (et == 0 || (time - et) >= TTL_US)) {
                freeIdx = static_cast<int>(i);
            }
            if (i == 0 || et < oldestTime) {
                oldestTime = et;
                oldestIdx = i;
            }
        }
        const size_t idx = freeIdx >= 0 ? static_cast<size_t>(freeIdx) : oldestIdx;
        entries[idx].hash.store(h, std::memory_order_relaxed);
        entries[idx].timestamp.store(time, std::memory_order_relaxed);
    }

    [[nodiscard]] bool wasRecentlyQueried(const std::string_view cmd, const uint64_t now) const
    {
        const uint16_t h = cmdHash(cmd);

        return std::ranges::any_of(entries, [h, now](const Entry &entry) {
            const uint16_t eh = entry.hash.load(std::memory_order_relaxed);
            const uint64_t et = entry.timestamp.load(std::memory_order_relaxed);
            return eh == h && et > 0 && (now - et) < TTL_US;
        });
    }

    void invalidate(const std::string_view cmd)
    {
        const uint16_t h = cmdHash(cmd);
        for (auto &[hash, timestamp] : entries) {
            if (hash.load(std::memory_order_relaxed) == h) {
                timestamp.store(0, std::memory_order_relaxed);
            }
        }
    }
};

// Per-port forwarding state: dedup of the last forwarded values, rate limiting, and
// which queries this port has outstanding. Atomics: written from several tasks.
struct ForwardState {
    std::atomic<uint64_t> lastFAMessage{0};
    std::atomic<uint64_t> lastFBMessage{0};
    std::atomic<uint64_t> lastIFMessage{0};
    std::atomic<int> lastSMValue{0};
    std::atomic<uint64_t> lastSMTime{0};
    std::atomic<uint64_t> lastForwardTime{0};
    std::atomic<bool> lastForwardedWasSM{false};
    // RM meter deduplication: track last value per meter type (1=SWR, 2=COMP, 3=ALC)
    std::atomic<int> lastRM1Value{-1}; // SWR
    std::atomic<int> lastRM2Value{-1}; // COMP/PWR
    std::atomic<int> lastRM3Value{-1}; // ALC

    LightQueryTracker localQueryTracker;
};

struct CatPortSession {
    std::atomic<AiMode> aiMode{AiMode::Off};
    ForwardState forward;
};

/// One session per CAT port. The display starts in AI2 so it gets rapid updates.
class CatPortSessions {
public:
    CatPortSessions() { (*this)[CatPort::Display].aiMode.store(AiMode::On, std::memory_order_relaxed); }

    CatPortSession &operator[](const CatPort port) { return sessions_[catPortIndex(port)]; }
    const CatPortSession &operator[](const CatPort port) const { return sessions_[catPortIndex(port)]; }

    AiMode aiMode(const CatPort port) const { return (*this)[port].aiMode.load(std::memory_order_relaxed); }

private:
    std::array<CatPortSession, ALL_CAT_PORTS.size()> sessions_{};
};

} // namespace radio
