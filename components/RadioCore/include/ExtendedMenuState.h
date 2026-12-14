#pragma once

#include "rtos_mutex.h"
#include <cstddef>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>

namespace radio {

struct sv_hash {
    using is_transparent = void;
    using hash_type = std::hash<std::string_view>;
    size_t operator()(const std::string_view s) const noexcept { return hash_type{}(s); }
    size_t operator()(const std::string &s) const noexcept { return hash_type{}(s); }
    size_t operator()(const char *s) const noexcept { return hash_type{}(s); }
};

/**
     * @brief Current values of the TS-590SG's EX menu items.
     *
     * Kept apart from RadioState: these are static configuration values that rarely
     * change. RadioManager owns the one instance (getExtendedMenuState());
     * ExtendedCommandHandler reads and writes it on the dispatch path and NvsManager
     * persists it.
     */
struct ExtendedMenuState {
    // Fixed-size snapshot of the numeric-key values ("000".."099"), used by NVS
    // persistence so it never has to touch the map (or its lock) while formatting
    // strings or writing flash.
    static constexpr size_t kSnapshotCount = 100;       // menu numbers "000".."099"
    static constexpr size_t kSnapshotValueCapacity = 8; // incl. NUL; longer values are skipped
    using SnapshotValues = char[kSnapshotCount][kSnapshotValueCapacity];

    // Enable heterogeneous lookup with transparent hash + equal
    std::unordered_map<std::string, std::string, sv_hash, std::equal_to<>> menuValues{
        {"000", "3"}, // Display brightness mid-level
        {"002", "3"}, {"003", "1"}, {"004", "1"}, {"013", "0"},
        {"014", "0"}, {"020", "0"}, {"056", "0"}, // Transverter - default off
        {"067", "3"},                             // COM speed - 38400 (index 3)
        {"068", "3"},                             // USB speed - 38400 (index 3)
    };

    // Guards menuValues against the NVS save worker (off-dispatch task) reading
    // it concurrently with setValue/clearCache. Makes the struct non-copyable
    // and non-movable: it lives in place inside its owner.
    mutable RtosMutex mutex_;

    // Return a view to avoid copying (be aware it is invalidated if the map mutates).
    // NOT internally locked: the only caller is ExtendedCommandHandler::handleCommand(),
    // reached exclusively via dispatchMessageEx() under dispatchMutex_, which serialises
    // all such callers against each other. The returned view is only valid until the next
    // setValue/clearCache. Any reader outside the dispatch/handleCommand path (in
    // particular the NVS deferred-save worker) must use snapshot() instead.
    std::string_view getValue(const std::string_view menuNumber) const
    {
        if (const auto it = menuValues.find(menuNumber); it != menuValues.end()) return it->second;
        return {}; // empty view if not set
    }

    // Construct in-place; no temporary std::string for the value assignment path
    void setValue(const std::string_view menuNumber, std::string_view value)
    {
        RtosLockGuard<RtosMutex> lock(mutex_);
        // try_emplace builds the key/value from the views; on existing key, just assign
        auto [it, inserted] = menuValues.try_emplace(std::string(menuNumber), value);
        if (!inserted) it->second.assign(value.data(), value.size());
    }

    void clearCache()
    {
        RtosLockGuard<RtosMutex> lock(mutex_);
        menuValues.clear();
    }

    /**
         * @brief Copy the numeric-key values ("000".."099") into a fixed buffer under the lock.
         * Entries that are missing or >= kSnapshotValueCapacity chars become "". Safe to call
         * from any task (in particular, the NVS deferred-save worker, off the dispatch task).
         * @return number of populated entries
         */
    size_t snapshot(SnapshotValues &out) const;

    // Locked numeric read, safe from any task (unlike getValue). nullopt when the
    // menu has no value yet or the value is not a decimal number.
    std::optional<int> intValue(std::string_view menuNumber) const;
};

} // namespace radio
