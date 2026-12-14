#include "ExtendedMenuState.h"
#include <charconv>
#include <cstdio>
#include <cstring>

namespace radio {

size_t ExtendedMenuState::snapshot(SnapshotValues &out) const
{
    RtosLockGuard<RtosMutex> lock(mutex_);
    memset(out, 0, sizeof(SnapshotValues));

    size_t populated = 0;
    for (size_t i = 0; i < kSnapshotCount; i++) {
        char key[4];
        snprintf(key, sizeof(key), "%03u", static_cast<unsigned>(i));
        if (const auto it = menuValues.find(std::string_view(key)); it != menuValues.end()) {
            const std::string &value = it->second;
            if (!value.empty() && value.size() < kSnapshotValueCapacity) {
                memcpy(out[i], value.data(), value.size());
                out[i][value.size()] = '\0';
                populated++;
            }
        }
    }
    return populated;
}

std::optional<int> ExtendedMenuState::intValue(const std::string_view menuNumber) const
{
    RtosLockGuard<RtosMutex> lock(mutex_);
    const auto it = menuValues.find(menuNumber);
    if (it == menuValues.end() || it->second.empty()) {
        return std::nullopt;
    }
    const std::string &value = it->second;
    int parsed = 0;
    const auto [ptr, ec] = std::from_chars(value.data(), value.data() + value.size(), parsed);
    if (ec != std::errc{} || ptr != value.data() + value.size()) {
        return std::nullopt;
    }
    return parsed;
}

} // namespace radio
