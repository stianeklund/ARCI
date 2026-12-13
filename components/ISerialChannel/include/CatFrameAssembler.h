#pragma once

#include <cstddef>
#include <cstdint>
#include <string_view>

// What one byte did to a CatFrameAssembler.
enum class CatFrameEvent : uint8_t {
    None,     // byte buffered, or discarded while resynchronising
    Frame,    // byte completed a frame; the sink was called with it
    Overflow, // frame grew past the capacity: it is dropped and input is
              // discarded through the next ';' (this byte included)
};

/**
 * @brief Splits a CAT byte stream into ';'-terminated frames.
 *
 * Fixed N-byte buffer, no heap. One rule for every transport: a frame longer
 * than N bytes (terminator included), or any input loss (markRxLoss), drops
 * the frame and discards input through the next ';'. A frame is never
 * truncated, and bytes from either side of a discard are never spliced into
 * one frame.
 *
 * Byte filtering (control characters, start-of-frame checks) is the caller's
 * job: it decides which bytes to push. Not thread-safe; one task owns an
 * instance, or the caller holds a lock around every call.
 */
template <size_t N>
class CatFrameAssembler {
    static_assert(N >= 2, "a CAT frame needs at least one byte plus ';'");

public:
    static constexpr size_t kCapacity = N;
    static constexpr char kTerminator = ';';

    /**
     * @brief Feed one byte.
     * @param sink Called as sink(std::string_view frame) when this byte completes
     *        a frame. The view includes the ';' and is valid only during the call.
     */
    template <typename Sink>
    CatFrameEvent push(const uint8_t byte, Sink &&sink)
    {
        const char c = static_cast<char>(byte);
        if (m_discarding) {
            if (c == kTerminator) {
                m_discarding = false;
            }
            return CatFrameEvent::None;
        }
        if (m_len == N) {
            // N bytes buffered and still no ';': the frame is over-length. A ';'
            // here ends it, so the stream is already back on a boundary.
            m_len = 0;
            m_discarding = (c != kTerminator);
            return CatFrameEvent::Overflow;
        }
        m_buf[m_len++] = c;
        if (c != kTerminator) {
            return CatFrameEvent::None;
        }
        const std::string_view frame(m_buf, m_len);
        m_len = 0;
        sink(frame);
        return CatFrameEvent::Frame;
    }

    /// Feed a chunk; calls sink once per completed frame, in order.
    template <typename Sink>
    void feed(const uint8_t *data, const size_t len, Sink &&sink)
    {
        for (size_t i = 0; i < len; ++i) {
            push(data[i], sink);
        }
    }

    /**
     * @brief The input lost bytes (driver FIFO overflow, ring buffer full).
     *
     * Drops the partial frame and discards through the next ';'. This applies
     * even when the gap fell on a frame boundary: the position of the next byte
     * in the stream is unknown, so the first ';'-terminated run after the gap
     * is dropped too.
     */
    void markRxLoss()
    {
        m_len = 0;
        m_discarding = true;
    }

    /// Forget any partial frame and discard state (e.g. a new connection).
    void reset()
    {
        m_len = 0;
        m_discarding = false;
    }

    /// True when the next pushed byte would be the first byte of a frame.
    [[nodiscard]] bool atFrameStart() const { return m_len == 0 && !m_discarding; }

private:
    char m_buf[N]{};
    size_t m_len{0};
    bool m_discarding{false};
};
