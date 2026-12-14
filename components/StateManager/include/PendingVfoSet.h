#pragma once

#include <atomic>
#include <cstdint>

namespace radio {

/**
 * @brief A local FA/FB set sent to the radio and not yet echoed back
 *
 * While pending, a radio answer with a different frequency is a stale echo of an
 * earlier value and is ignored. After CONFIRM_WINDOW_US a mismatch means the
 * radio's own value changed, so the pending set is dropped and the answer honored.
 */
struct PendingVfoSet {
    static constexpr uint64_t CONFIRM_WINDOW_US = 300'000;

    enum class AnswerCheck : uint8_t {
        NotPending, // nothing outstanding: accept the answer
        Confirmed,  // answer matches the pending value: cleared, accept
        Stale,      // mismatch inside the window: ignore the answer
        TimedOut,   // window elapsed: cleared, accept
    };

    std::atomic<bool> pending{false};
    std::atomic<uint64_t> sinceUs{0};
    std::atomic<uint64_t> valueHz{0};

    void mark(const uint64_t frequencyHz, const uint64_t nowUs)
    {
        valueHz.store(frequencyHz);
        sinceUs.store(nowUs);
        pending.store(true);
    }

    void clear()
    {
        pending.store(false);
        sinceUs.store(0);
        valueHz.store(0);
    }

    // Classifies a radio FA/FB answer against the pending set and clears it on
    // Confirmed or TimedOut.
    AnswerCheck checkAnswer(const uint64_t answerHz, const uint64_t nowUs)
    {
        const uint64_t markedUs = sinceUs.load();
        if (!pending.load() || markedUs == 0) {
            return AnswerCheck::NotPending;
        }
        if (nowUs - markedUs >= CONFIRM_WINDOW_US) {
            clear();
            return AnswerCheck::TimedOut;
        }
        if (answerHz != valueHz.load()) {
            return AnswerCheck::Stale;
        }
        clear();
        return AnswerCheck::Confirmed;
    }
};

} // namespace radio
