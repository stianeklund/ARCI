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
     * holds the newest frame for that marker:
     *   - offer() stores the frame. NeedsMarker: the slot was empty, the caller must
     *     enqueue one marker. Replaced: no normal frame was queued after the marker, the
     *     newer value replaces the old one in place. SendPlain: the slot is closed and
     *     its marker not yet sent, the caller enqueues the frame as a normal item (which
     *     closes the other slot too, like any normal frame).
     *   - close() is called whenever a normal (non-marker) frame is enqueued. A frame
     *     queued after the marker must not be overtaken by a later set, so the slot stops
     *     taking replacements. FA<X>;VV;FA<Y>; then reaches the radio in that order.
     *   - take() is called by the drainer when it reaches the marker, right before the
     *     write, so the radio gets the newest value offered before the slot closed. The
     *     slot is then empty again.
     *   - discard() undoes an offer whose marker could not be enqueued.
     * So the queue holds at most one marker per kind. FA and FB markers do not close each
     * other's slot: the two VFOs are independent, so their relative order does not matter.
     *
     * Pure (no RTOS calls): the owner serialises access (RadioTxScheduler holds its
     * enqueue mutex).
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

        enum class Offer : uint8_t
        {
            NeedsMarker, // slot was empty: enqueue a marker for this kind
            Replaced,    // replaced the unsent set in place: its marker is already queued
            SendPlain    // slot closed, its marker still queued: enqueue frame as a normal item
        };

        // Stores frame as the newest set of its kind (see Offer). kind must match
        // classify(frame) and must not be Kind::None.
        Offer offer(const Kind kind, const std::string_view frame, const uint64_t nowUs)
        {
            Slot &slot = slotFor(kind);
            if (slot.pending && !slot.open)
            {
                return Offer::SendPlain;
            }
            const Offer result = slot.pending ? Offer::Replaced : Offer::NeedsMarker;
            if (result == Offer::NeedsMarker)
            {
                slot.pending = true;
                slot.open = true;
                slot.frame.firstOfferUs = nowUs;
            }
            std::memcpy(slot.frame.data, frame.data(), FREQUENCY_SET_LEN);
            slot.frame.len = static_cast<uint8_t>(FREQUENCY_SET_LEN);
            return result;
        }

        // A normal frame is being enqueued behind every queued marker: later sets must
        // not replace the frames those markers will send.
        void close()
        {
            for (Slot &slot : slots_)
            {
                slot.open = false;
            }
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
        bool isOpen(const Kind kind) const { return slots_[indexOf(kind)].open; }

    private:
        struct Slot
        {
            Frame frame{};
            bool pending = false; // a marker for this frame is queued
            bool open = false;    // nothing was queued after that marker: offers replace
        };

        static constexpr size_t indexOf(const Kind kind) { return kind == Kind::VfoB ? 1 : 0; }
        Slot &slotFor(const Kind kind) { return slots_[indexOf(kind)]; }

        std::array<Slot, 2> slots_{};
    };

} // namespace radio
