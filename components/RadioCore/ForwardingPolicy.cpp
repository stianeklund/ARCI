#include "ForwardingPolicy.h"
#include <cctype>
#include <charconv>
#include <optional>
#include <string>
#include <system_error>
#include <utility>
#include "DisplayLatencyProfiler.h"
#include "RadioCommand.h"
#include "RadioState.h"
#include "esp_log.h"

namespace radio {

static const char *TAG = "ForwardingPolicy";

namespace {

constexpr uint64_t FNV_OFFSET_BASIS = 1469598103934665603ULL;
constexpr uint64_t FNV_PRIME = 1099511628211ULL;

/**
         * @brief Parse numeric payload after 2-char command prefix
         * @tparam T Numeric type (int, uint64_t, etc.)
         * @param response Full CAT response (e.g., "FA00014074000;")
         * @param prefixLen Characters to skip (default 2 for standard commands)
         * @return Parsed value or nullopt on error
         */
template <typename T>
std::optional<T> parseNumericPayload(const std::string_view response, const size_t prefixLen = 2)
{
    if (response.length() <= prefixLen + 1) {
        return std::nullopt;
    }

    const char *begin = response.data() + prefixLen;
    const char *ptr = begin;
    const char *end = response.data() + response.length();

    while (ptr < end && *ptr != ';') {
        if (!std::isdigit(static_cast<unsigned char>(*ptr))) {
            return std::nullopt;
        }
        ++ptr;
    }

    if (ptr == begin) {
        return std::nullopt; // no digits found
    }

    T value = 0;
    if (const auto result = std::from_chars(begin, ptr, value); result.ec != std::errc()) {
        return std::nullopt;
    }
    return value;
}

// Convenience aliases for common types
inline std::optional<uint64_t> parseFrequencyPayload(const std::string_view response)
{
    return parseNumericPayload<uint64_t>(response);
}

inline std::optional<int> parseSmValue(const std::string_view response)
{
    return parseNumericPayload<int>(response);
}

// Parse RM response: RMP1P2P2P2P2; where P1 is meter type, P2 is 4-digit value
// Returns {meter_type (1-3), value (0-30)} or nullopt on error
std::optional<std::pair<int, int>> parseRmValue(const std::string_view response)
{
    // Minimum: RM + P1 + P2P2P2P2 = 7 chars
    if (response.length() < 7) {
        return std::nullopt;
    }

    const char meterType = response[2];
    if (meterType < '1' || meterType > '3') {
        return std::nullopt; // Only interested in meter types 1, 2, 3
    }

    // Parse 4-digit meter value starting at position 3
    const char *begin = response.data() + 3;
    const char *end = begin + 4;

    int value = 0;
    if (const auto [ptr, ec] = std::from_chars(begin, end, value); ec != std::errc()) {
        return std::nullopt;
    }

    return std::make_pair(meterType - '0', value);
}

uint64_t fnv1a64(const std::string_view data)
{
    uint64_t hash = FNV_OFFSET_BASIS;
    for (const unsigned char ch : data) {
        hash ^= ch;
        hash *= FNV_PRIME;
    }
    return hash;
}

} // namespace

bool ForwardingPolicy::shouldForwardTo(const CatPort port, const std::string_view response, const RadioState &state,
                                       const uint64_t currentTime)
{
    if (response.length() < 2) {
        return false;
    }
    const AiMode aiMode = state.catPorts.aiMode(port);
    auto &sinkState = state.catPorts[port].forward;
    const std::string_view prefix = getCommandPrefix(response);

    ESP_LOGV(TAG, "shouldForwardTo port=%d: response='%.*s', ai=%d", static_cast<int>(port),
             static_cast<int>(response.length()), response.data(), aiModeValue(aiMode));

    // Tuning suppression: Block IF/FA/FB updates to the display during active tuning to prevent flicker
    if (port == CatPort::Display && (prefix == "IF" || prefix == "FA" || prefix == "FB")) {
        constexpr uint64_t TUNING_DEBOUNCE_US =
            150000; // 150ms (post-last-edge settle; vfoKnobActive still gates during the turn)
        const bool vfoKnobActive = state.panelActivity.vfoKnobActive.load();
        const uint64_t lastEncoderActivity = state.panelActivity.lastEncoderUs.load();
        const bool withinDebounce = lastEncoderActivity > 0 && (currentTime - lastEncoderActivity) < TUNING_DEBOUNCE_US;

        if (vfoKnobActive || withinDebounce) {
            ESP_LOGV(TAG, "Tuning suppression: blocking %.*s (knob=%d, debounce=%d)", static_cast<int>(prefix.length()),
                     prefix.data(), vfoKnobActive, withinDebounce);
            if (prefix == "FA") {
                DisplayLatencyProfiler::instance().markDisplaySuppressed(
                    DisplayLatencyProfiler::SuppressReason::TuningDebounce);
            }
            return false;
        }
    }

    if (sendsAutoInformation(aiMode)) {
        return shouldForwardInAIMode(response, aiMode, sinkState, currentTime, port);
    }
    return shouldForwardInAi0(response, sinkState, currentTime);
}

bool ForwardingPolicy::shouldForwardInAIMode(const std::string_view response, const AiMode mode,
                                             ForwardState &sinkState, const uint64_t currentTime, const CatPort sink)
{
    const int aiMode = aiModeValue(mode);
    const std::string_view prefix = getCommandPrefix(response);

    // EX (menu) answers are never unsolicited updates: forward one only to a port
    // that queried EX itself, and consume that query so one answer goes out per query.
    if (prefix == "EX") {
        if (sinkState.localQueryTracker.wasRecentlyQueried(prefix, currentTime)) {
            sinkState.localQueryTracker.invalidate(prefix);
            ESP_LOGV(TAG, "AI mode %d: forwarding EX - this port queried it", aiMode);
            return true;
        }
        ESP_LOGV(TAG, "AI mode %d: not forwarding EX - this port did not query it", aiMode);
        return false;
    }

    if (!handleDeduplication(response, sinkState, currentTime, false)) {
        ESP_LOGV(TAG, "AI mode %d: skipping %.*s (dedup)", aiMode, static_cast<int>(prefix.length()), prefix.data());
        if (sink == CatPort::Display && prefix == "FA") {
            DisplayLatencyProfiler::instance().markDisplaySuppressed(
                DisplayLatencyProfiler::SuppressReason::Deduplication);
        }
        return false;
    }

    if (!handleRateLimiting(response, sinkState, currentTime, sink)) {
        ESP_LOGV(TAG, "AI mode %d: skipping %.*s (rate limited)", aiMode, static_cast<int>(prefix.length()),
                 prefix.data());
        if (sink == CatPort::Display && prefix == "FA") {
            DisplayLatencyProfiler::instance().markDisplaySuppressed(
                DisplayLatencyProfiler::SuppressReason::RateLimited);
        }
        return false;
    }

    // Commit dedup state now that the frame will be forwarded
    (void)handleDeduplication(response, sinkState, currentTime, true);

    ESP_LOGV(TAG, "AI mode %d: forwarding %.*s", aiMode, static_cast<int>(prefix.length()), prefix.data());
    return true;
}

bool ForwardingPolicy::shouldForwardInAi0(const std::string_view response, ForwardState &sinkState,
                                          const uint64_t currentTime)
{
    const std::string_view prefix = getCommandPrefix(response);

    // AI0 = no unsolicited updates, but query responses MUST still be forwarded.
    // Use per-interface tracker so queries from OTHER interfaces (e.g. display
    // polling IF) don't cause responses to leak to this AI0 interface.
    if (sinkState.localQueryTracker.wasRecentlyQueried(prefix, currentTime)) {
        // Consume the tracker entry so only one response is forwarded per query.
        // Without this, the 5s TTL window would leak unsolicited updates
        // (e.g. encoder-driven FA changes) to AI0 interfaces.
        sinkState.localQueryTracker.invalidate(prefix);
        ESP_LOGV(TAG, "AI0 forwarding query response: %.*s", static_cast<int>(prefix.length()), prefix.data());
        return true;
    }
    ESP_LOGV(TAG, "AI0 suppressing unsolicited: %.*s", static_cast<int>(prefix.length()), prefix.data());
    return false;
}

bool ForwardingPolicy::handleDeduplication(std::string_view response, ForwardState &sinkState, uint64_t /*currentTime*/,
                                           bool commit)
{
    const std::string_view prefix = getCommandPrefix(response);

    if (prefix == "FA" || prefix == "FB") {
        const auto frequency = parseFrequencyPayload(response);
        if (!frequency.has_value()) {
            return true; // Unable to parse; forward to be safe
        }

        auto &slot = (prefix == "FA") ? sinkState.lastFAMessage : sinkState.lastFBMessage;
        if (const uint64_t previous = slot.load(std::memory_order_relaxed); previous == *frequency) {
            return false;
        }
        if (commit) {
            slot.store(*frequency, std::memory_order_relaxed);
        }
        return true;
    }

    if (prefix == "IF") {
        const uint64_t hash = fnv1a64(response);
        auto &slot = sinkState.lastIFMessage;
        if (const uint64_t previous = slot.load(std::memory_order_relaxed); previous == hash) {
            return false;
        }
        if (commit) {
            slot.store(hash, std::memory_order_relaxed);
        }
        return true;
    }

    if (prefix == "SM") {
        const auto smValue = parseSmValue(response);
        if (!smValue.has_value()) {
            return true;
        }
        auto &slot = sinkState.lastSMValue;
        if (const int previous = slot.load(std::memory_order_relaxed); previous == *smValue) {
            return false;
        }
        if (commit) {
            slot.store(*smValue, std::memory_order_relaxed);
        }
        return true;
    }

    if (prefix == "RM") {
        const auto rmValue = parseRmValue(response);
        if (!rmValue.has_value()) {
            return true; // Unable to parse; forward to be safe
        }

        const auto [meterType, value] = *rmValue;
        std::atomic<int> *slot = nullptr;

        switch (meterType) {
        case 1:
            slot = &sinkState.lastRM1Value;
            break;
        case 2:
            slot = &sinkState.lastRM2Value;
            break;
        case 3:
            slot = &sinkState.lastRM3Value;
            break;
        default:
            return true; // Unknown meter type, forward anyway
        }

        if (const int previous = slot->load(std::memory_order_relaxed); previous == value) {
            ESP_LOGV(TAG, "RM%d dedup: value=%d unchanged", meterType, value);
            return false;
        }
        if (commit) {
            slot->store(value, std::memory_order_relaxed);
        }
        return true;
    }

    // Default: no dedup performed
    return true;
}

bool ForwardingPolicy::handleRateLimiting(std::string_view response, ForwardState &sinkState, uint64_t currentTime,
                                          const CatPort sink)
{

    if (const std::string_view prefix = getCommandPrefix(response); prefix == "SM") {
        // Use display-specific rate limit for display sink, standard limit for others
        const uint64_t smRateLimit = (sink == CatPort::Display) ? SM_MIN_INTERVAL_DISPLAY_US : SM_MIN_INTERVAL_US;

        if (const uint64_t lastSmTime = sinkState.lastSMTime.load(std::memory_order_relaxed);
            lastSmTime != 0 && (currentTime - lastSmTime) < smRateLimit) {
            ESP_LOGV(TAG, "SM rate limited: dt=%lluus < %lluus (sink=%d)",
                     static_cast<unsigned long long>(currentTime - lastSmTime),
                     static_cast<unsigned long long>(smRateLimit), static_cast<int>(sink));
            return false;
        }

        if (const uint64_t lastForward = sinkState.lastForwardTime.load(std::memory_order_relaxed);
            lastForward != 0 && (currentTime - lastForward) < FAIRNESS_WINDOW_US &&
            sinkState.lastForwardedWasSM.load(std::memory_order_relaxed)) {
            ESP_LOGV(TAG, "SM fairness drop: dt=%lluus < %lluus",
                     static_cast<unsigned long long>(currentTime - lastForward),
                     static_cast<unsigned long long>(FAIRNESS_WINDOW_US));
            return false;
        }

        sinkState.lastSMTime.store(currentTime, std::memory_order_relaxed);
        sinkState.lastForwardedWasSM.store(true, std::memory_order_relaxed);
    } else {
        sinkState.lastForwardedWasSM.store(false, std::memory_order_relaxed);
    }

    sinkState.lastForwardTime.store(currentTime, std::memory_order_relaxed);
    return true;
}

void ForwardingPolicy::invalidateDedup(const std::string_view response, ForwardState &sinkState)
{
    const std::string_view prefix = getCommandPrefix(response);

    if (prefix == "FA") {
        sinkState.lastFAMessage.store(UINT64_MAX, std::memory_order_relaxed);
        return;
    }

    if (prefix == "FB") {
        sinkState.lastFBMessage.store(UINT64_MAX, std::memory_order_relaxed);
        return;
    }

    if (prefix == "IF") {
        sinkState.lastIFMessage.store(0, std::memory_order_relaxed);
        return;
    }

    if (prefix == "SM") {
        sinkState.lastSMValue.store(-1, std::memory_order_relaxed);
        // The rate-limit state was also committed at decision time; a failed
        // delivery must not count as a forward there either, or the retried
        // value is suppressed for a full SM rate-limit window.
        sinkState.lastSMTime.store(0, std::memory_order_relaxed);
        sinkState.lastForwardedWasSM.store(false, std::memory_order_relaxed);
        return;
    }

    if (prefix == "RM") {
        // Reset only the meter slot this failed frame belongs to; the other two
        // meter types' dedup state is untouched.
        const auto rmValue = parseRmValue(response);
        if (!rmValue.has_value()) {
            return; // Can't identify which meter slot; nothing safe to invalidate
        }

        switch (rmValue->first) {
        case 1:
            sinkState.lastRM1Value.store(-1, std::memory_order_relaxed);
            break;
        case 2:
            sinkState.lastRM2Value.store(-1, std::memory_order_relaxed);
            break;
        case 3:
            sinkState.lastRM3Value.store(-1, std::memory_order_relaxed);
            break;
        default:
            break;
        }
        return;
    }

    // Unknown prefix: no dedup state tracked for it, nothing to invalidate.
}

std::string_view ForwardingPolicy::getCommandPrefix(const std::string_view response)
{
    if (response.length() >= 2) {
        return response.substr(0, 2);
    }
    return "";
}

} // namespace radio
