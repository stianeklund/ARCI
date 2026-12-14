#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace radio {

/**
     * @brief Command-keyed timestamp table using open addressing
     *
     * 256-slot hash table with 16-bit verification tags for collision detection.
     * With ~170 max entries (72 commands + up to 100 EX menus), load factor is
     * ~66% giving average probe length of ~1.5 with linear probing.
     *
     * Memory: 2 KB per instance (256 slots of one 64-bit word each).
     */
class CommandTimestampTable {
private:
    // Tag and timestamp are fused into a single 64-bit word so a slot is always
    // published and observed atomically. This removes tag/timestamp cross-pairing
    // (reader matching a new tag but reading an old timestamp), two-writer
    // interleaving on an empty slot, and lost invalidates. High 16 bits = the
    // verification tag (0 = empty slot); low 48 bits = microsecond timestamp
    // (2^48 us ~= 8.9 years of uptime, far beyond any esp_timer runtime).
    static constexpr int kTagShift = 48;
    static constexpr uint64_t kTimestampMask = (static_cast<uint64_t>(1) << kTagShift) - 1;
    static_assert(kTagShift + 16 == 64, "tag(16 bits) + timestamp(48 bits) must fill the 64-bit word");
    static_assert(kTimestampMask == 0x0000FFFFFFFFFFFFULL, "48-bit timestamp mask");

    struct Slot {
        std::atomic<uint64_t> value{0}; // high 16 bits: tag (0 = empty), low 48 bits: timestamp us
    };

    static constexpr uint64_t packSlot(const uint16_t tag, const uint64_t timestamp)
    {
        return (static_cast<uint64_t>(tag) << kTagShift) | (timestamp & kTimestampMask);
    }
    static constexpr uint16_t slotTag(const uint64_t word) { return static_cast<uint16_t>(word >> kTagShift); }
    static constexpr uint64_t slotTimestamp(const uint64_t word) { return word & kTimestampMask; }

    static constexpr size_t TABLE_SIZE = 256;
    static constexpr size_t MAX_PROBES = 8;

    static size_t computeTableIndex(std::string_view command)
    {
        if (command.empty()) {
            return 0;
        }
        size_t h = static_cast<unsigned char>(command[0]);
        if (command.size() > 1) {
            h = h * 48 + static_cast<unsigned char>(command[1]);
        }
        constexpr size_t MAX_HASH_CHARS = 5;
        const size_t hashLen = std::min(command.size(), MAX_HASH_CHARS);
        for (size_t i = 2; i < hashLen; ++i) {
            h = h * 31 + static_cast<unsigned char>(command[i]);
        }
        return h % TABLE_SIZE;
    }

    static uint16_t computeTag(std::string_view command)
    {
        // 16-bit verification tag using a different hash mix to reduce false matches
        if (command.empty()) return 1; // never 0 (0 = empty slot)
        uint32_t h = 0x811c9dc5u;      // FNV-1a offset basis
        for (char c : command) {
            h ^= static_cast<unsigned char>(c);
            h *= 0x01000193u; // FNV-1a prime
        }
        uint16_t t = static_cast<uint16_t>(h ^ (h >> 16));
        return t == 0 ? 1 : t; // ensure non-zero
    }

    mutable std::array<Slot, TABLE_SIZE> slots_{};

public:
    void record(std::string_view command, const uint64_t timestamp) const
    {
        const size_t base = computeTableIndex(command);
        const uint16_t t = computeTag(command);
        const uint64_t fused = packSlot(t, timestamp);

        for (size_t i = 0; i < MAX_PROBES; ++i) {
            auto &slot = slots_[(base + i) % TABLE_SIZE];
            const uint16_t existing = slotTag(slot.value.load(std::memory_order_acquire));
            if (existing == t || existing == 0) {
                // Single atomic publish: tag and timestamp can never be torn apart.
                slot.value.store(fused, std::memory_order_release);
                return;
            }
        }
        // Table full in probe window — overwrite last probed slot
        slots_[(base + MAX_PROBES - 1) % TABLE_SIZE].value.store(fused, std::memory_order_release);
    }

    uint64_t get(std::string_view command) const
    {
        const size_t base = computeTableIndex(command);
        const uint16_t t = computeTag(command);

        for (size_t i = 0; i < MAX_PROBES; ++i) {
            // Single atomic load: tag and timestamp are inherently paired.
            const uint64_t word = slots_[(base + i) % TABLE_SIZE].value.load(std::memory_order_acquire);
            const uint16_t existing = slotTag(word);
            if (existing == t) {
                return slotTimestamp(word);
            }
            if (existing == 0) {
                return 0; // empty slot — not found
            }
        }
        return 0;
    }

    bool isFresh(std::string_view command, const uint64_t currentTime, const uint64_t ttlUs) const
    {
        const uint64_t lastUpdate = get(command);
        return lastUpdate > 0 && currentTime - lastUpdate < ttlUs;
    }

    void clear() const
    {
        for (auto &slot : slots_) {
            slot.value.store(0, std::memory_order_relaxed);
        }
    }

    void invalidate(std::string_view command) const
    {
        const size_t base = computeTableIndex(command);
        const uint16_t t = computeTag(command);

        for (size_t i = 0; i < MAX_PROBES; ++i) {
            auto &slot = slots_[(base + i) % TABLE_SIZE];
            const uint16_t existing = slotTag(slot.value.load(std::memory_order_acquire));
            if (existing == t) {
                // Keep the tag (slot stays claimed for probing), clear the timestamp
                // so get() returns 0 and isFresh() reports stale — same semantics as
                // the previous separate timestamp.store(0), but as one atomic word.
                slot.value.store(packSlot(t, 0), std::memory_order_release);
                return;
            }
            if (existing == 0) {
                return;
            }
        }
    }
};

} // namespace radio
