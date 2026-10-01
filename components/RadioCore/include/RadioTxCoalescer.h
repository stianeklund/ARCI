#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string_view>

namespace radio
{

    /**
     * @brief Latest-value-wins slots for absolute VFO frequency sets on the radio-TX queue.
     *
     * An absolute set (FAnnnnnnnnnnn; / FBnnnnnnnnnnn;) supersedes every earlier unsent
     * set of the same VFO, so the radio only needs the newest one. While the encoder turns
     * it produces one FA set per live update (~66/s at 15 ms), faster than the drainer can
     * write, and queuing each of them filled the 64-deep radio-TX queue: the radio
     * followed the knob more than 1 s late and other frames (PS1; keepalive replies) were
     * dropped.
     *
     * The radio-TX queue carries a small marker per kind instead of the frame. The slot
     * holds the newest frame:
     *   - offer() stores the frame and returns true only when the slot was empty, i.e.
     *     the caller must enqueue one marker. Later offers replace the frame in place.
     *   - take() is called by the drainer when it reaches the marker, right before the
     *     write, so the radio gets the newest value. The slot is then empty again.
     *   - discard() undoes an offer whose marker could not be enqueued.
     * So the queue holds at most one FA set and one FB set at any time. The newest value
     * goes out at the queue position of the oldest unsent set of that kind.
     *
     * Pure (no RTOS calls): the owner serialises access (RadioManager uses a mutex).
     */
    class RadioTxCoalescer
    {
    public:
        enum class Kind : uint8_t
        {
            None, // not coalesced: queued as a normal frame
            VfoA, // FA absolute set
            VfoB  // FB absolute set
        };

        // "FA" + 11 frequency digits + ';' (spec: set format FAP1x11;)
        static constexpr size_t FREQUENCY_SET_LEN = 14;

        struct Frame
        {
            char data[FREQUENCY_SET_LEN]{};
            uint8_t len = 0;
            uint64_t firstOfferUs = 0; // when the oldest superseded set was offered
        };

        static constexpr Kind classify(const std::string_view frame)
        {
            if (frame.size() != FREQUENCY_SET_LEN || frame[0] != 'F' || frame.back() != ';')
            {
                return Kind::None;
            }
            for (size_t i = 2; i < FREQUENCY_SET_LEN - 1; ++i)
            {
                if (frame[i] < '0' || frame[i] > '9')
                {
                    return Kind::None;
                }
            }
            if (frame[1] == 'A')
            {
                return Kind::VfoA;
            }
            if (frame[1] == 'B')
            {
                return Kind::VfoB;
            }
            return Kind::None;
        }

        // Stores frame as the newest set of its kind. Returns true when the slot was
        // empty, i.e. the caller must enqueue a marker for this kind. kind must match
        // classify(frame) and must not be Kind::None.
        bool offer(const Kind kind, const std::string_view frame, const uint64_t nowUs)
        {
            Slot &slot = slotFor(kind);
            const bool needsMarker = !slot.pending;
            if (needsMarker)
            {
                slot.pending = true;
                slot.frame.firstOfferUs = nowUs;
            }
            std::memcpy(slot.frame.data, frame.data(), FREQUENCY_SET_LEN);
            slot.frame.len = static_cast<uint8_t>(FREQUENCY_SET_LEN);
            return needsMarker;
        }

        // Moves the newest frame of kind into out and empties the slot. Returns false
        // when nothing is pending.
        bool take(const Kind kind, Frame &out)
        {
            Slot &slot = slotFor(kind);
            if (!slot.pending)
            {
                return false;
            }
            out = slot.frame;
            slot = Slot{};
            return true;
        }

        // Empties the slot without sending (its marker could not be enqueued).
        void discard(const Kind kind) { slotFor(kind) = Slot{}; }

        bool isPending(const Kind kind) const { return slots_[indexOf(kind)].pending; }

    private:
        struct Slot
        {
            Frame frame{};
            bool pending = false;
        };

        static constexpr size_t indexOf(const Kind kind) { return kind == Kind::VfoB ? 1 : 0; }
        Slot &slotFor(const Kind kind) { return slots_[indexOf(kind)]; }

        std::array<Slot, 2> slots_{};
    };

} // namespace radio
