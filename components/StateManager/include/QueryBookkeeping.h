#pragma once

#include <cstdint>
#include <string_view>
#include "CommandTimestampTable.h"

namespace radio {

/*
 * Query bookkeeping: four records answer four different questions.
 *
 *  RadioState::commandCache  (CommandTimestampTable)
 *      When did state for this command last arrive or change? Read through
 *      isFresh() to serve local queries from cache instead of asking the radio.
 *      invalidate() forces the next query to go to the radio.
 *
 *  RadioState::queryTracker  (RadioQueryLog, below)
 *      When did we last send this query to the radio, from any source? Written by
 *      BaseCommandHandler::sendQuery. Debounces repeated radio refreshes and tells
 *      an expected IF RX report from an unsolicited one. Says nothing about who asked.
 *
 *  CatPortSession::forward.localQueryTracker  (LightQueryTracker, CatPortSessions.h)
 *      Which commands did this one CAT port ask for? An AI0 port only receives
 *      radio answers it queried; an AI2/AI4 port only receives EX answers it queried.
 *
 *  QueryOriginRouter  (RadioCore)
 *      Which source asked first? Sends the matching radio answer straight back
 *      to that source (strict pairing).
 */
class RadioQueryLog {
public:
    static constexpr uint64_t DEFAULT_WINDOW_US = 5'000'000;

    void recordQuery(const std::string_view command, const uint64_t nowUs) const { table_.record(command, nowUs); }

    [[nodiscard]] bool wasRecentlyQueried(const std::string_view command, const uint64_t nowUs,
                                          const uint64_t windowUs = DEFAULT_WINDOW_US) const
    {
        return table_.isFresh(command, nowUs, windowUs);
    }

    // A query sent before the value changed must not hold back the next one.
    void invalidate(const std::string_view command) const { table_.invalidate(command); }

    // 0 when the command was never queried
    [[nodiscard]] uint64_t lastQueryUs(const std::string_view command) const { return table_.get(command); }

    void clear() const { table_.clear(); }

private:
    CommandTimestampTable table_;
};

} // namespace radio
