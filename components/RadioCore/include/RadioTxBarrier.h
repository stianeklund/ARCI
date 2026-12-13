#pragma once

#include <cstdint>
#include <string_view>

namespace radio
{

    /**
     * @brief RX barrier for keying frames on the radio-TX queue.
     *
     * RX; is urgent and jumps to the front of the queue, so it can overtake a TX; that
     * was queued at the back before it. The radio would then get RX; ... TX; and stay
     * keyed. Every enqueued frame gets a sequence number from stamp(). An RX raises the
     * barrier: every keying frame (TX;, TX0;, TX1;, TX2;) stamped before it is cancelled.
     * The drainer asks cancels() right before the UART write, so a TX frame it already
     * dequeued and holds during its pacing sleep is dropped too. Keying frames stamped
     * after the RX are not affected.
     *
     * Pure (no RTOS calls): the owner serialises access (RadioManager uses the radio-TX
     * enqueue mutex).
     */
    class RadioTxBarrier
    {
    public:
        // TX command family (spec: TXP1; set, P1 = 0/1/2, or TX; for SEND). No other
        // TS-590SG command starts with "TX".
        static constexpr bool isKeyingFrame(const std::string_view frame)
        {
            return frame.size() >= 3 && frame[0] == 'T' && frame[1] == 'X';
        }

        static constexpr bool isUnkeyFrame(const std::string_view frame)
        {
            return frame.size() >= 3 && frame[0] == 'R' && frame[1] == 'X';
        }

        // Sequence number for a frame about to be enqueued. The first stamp is 1.
        uint64_t stamp() { return ++lastSeq_; }

        // Cancels every keying frame stamped so far.
        void raise() { barrierSeq_ = lastSeq_ + 1; }

        // True when frame must not reach the radio: a keying frame enqueued before the
        // latest RX.
        bool cancels(const std::string_view frame, const uint64_t seq) const
        {
            return isKeyingFrame(frame) && seq < barrierSeq_;
        }

    private:
        uint64_t lastSeq_ = 0;
        uint64_t barrierSeq_ = 0;
    };

} // namespace radio
