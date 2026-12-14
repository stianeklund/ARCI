#pragma once

#include <cstdint>
#include <string_view>
#include "RadioState.h"
#include "CatPortSessions.h"

namespace radio {

/**
     * @brief Centralized policy class for CAT command routing decisions
     *
     * This class encapsulates all the logic for determining when and where
     * CAT responses should be forwarded, consolidating the complex routing
     * logic that was previously scattered across RadioManager and handlers.
     */
class ForwardingPolicy {
public:
    /**
     * @brief Decide whether a radio frame goes to one CAT port
     *
     * AI2/AI4 ports get unsolicited updates, deduplicated and rate limited; AI0 ports only
     * get answers to their own outstanding queries. The display also skips FA/FB/IF while
     * the VFO knob turns. A true result commits the port's dedup state.
     */
    static bool shouldForwardTo(CatPort port, std::string_view response, const RadioState &state, uint64_t currentTime);

    /**
         * @brief Undo a dedup commit for one sink after delivery of `response` failed
         *
         * shouldForwardTo() commits the dedup slot (see handleDeduplication) BEFORE the
         * caller actually writes the frame to the sink. If that write fails (e.g. the
         * display serial queue is full), the slot has already recorded "delivered" for
         * a value that was never actually sent, so an identical follow-up value would be
         * wrongly suppressed forever. This resets only the slot matching `response`'s
         * prefix to a sentinel that no real value can match, so the next attempt (retry
         * or next natural update) is forwarded instead of deduped away.
         * Unknown/untracked prefixes are a no-op.
         *
         * @param response The frame that failed to be delivered
         * @param sinkState The forwarding state for the sink the delivery failed on
         */
    static void invalidateDedup(std::string_view response, ForwardState &sinkState);

private:
    static bool shouldForwardInAIMode(std::string_view response, AiMode mode, const RadioState &state,
                                      ForwardState &sinkState, uint64_t currentTime, CatPort sink);

    static bool shouldForwardInAi0(std::string_view response, ForwardState &sinkState, uint64_t currentTime);

    static bool handleDeduplication(std::string_view response, ForwardState &sinkState, uint64_t currentTime,
                                    bool commit = false);

    static bool handleRateLimiting(std::string_view response, ForwardState &sinkState, uint64_t currentTime,
                                   CatPort sink);

    static std::string_view getCommandPrefix(std::string_view response);

    // Constants
    static constexpr uint64_t FAIRNESS_WINDOW_US = 10000;         // 10ms fairness window
    static constexpr uint64_t SM_MIN_INTERVAL_US = 100000;        // 100ms = 10 per second
    static constexpr uint64_t SM_MIN_INTERVAL_DISPLAY_US = 20000; // 20ms for display = 50 per second
};

} // namespace radio
