#pragma once

#include <cstdint>

// Relative path so unit tests (built without this component's REQUIRES) can include it.
#include "../../QuadratureDecoder/include/QuadratureDecoder.h"

namespace quadrature {

/**
 * @brief Noise-filtered quadrature-to-detent decoder for a mechanical encoder.
 *
 * Feed every A/B edge to step(). Rotation is counted in transitions and reported
 * in detents (detentThreshold transitions per detent).
 *
 * Invariant: m_state is the last ACCEPTED encoder state, so the accumulated count
 * always matches the position implied by m_state. A transition rejected by the
 * rate limit or the burst filter leaves m_state unchanged; when the glitch returns
 * to the accepted state the edge decodes as "no change" and cancels itself, so a
 * rejected glitch can never leave a half-counted step behind (count drift).
 *
 * Decoder table semantics (quadrature::decode): a jump of two states (a missed
 * edge) decodes to 0 and resyncs to the pins. That loses exactly two transitions,
 * so the detent alignment of the accumulator is kept.
 *
 * Not thread-safe: one writer (the encoder ISR). No allocation, no logging.
 */
class DetentFilter {
public:
    struct Config {
        uint32_t minTransitionUs;  // Faster accepted transitions are treated as EMI
        uint8_t burstThreshold;    // Reject from this many consecutive direction reversals
        uint32_t burstWindowUs;    // A gap this long between edges ends a burst
        int8_t detentThreshold;    // Transitions per reported detent
    };

    struct Result {
        int8_t detents;  // +1 CW detent completed, -1 CCW, 0 none
        bool rejected;   // Edge decoded as movement but was not counted
    };

    constexpr DetentFilter(const Config &config, const uint8_t initialState)
        : m_config(config), m_state(static_cast<uint8_t>(initialState & 0x03)) {}

    /**
     * @param newState  Current 2-bit pin state (A << 1 | B)
     * @param nowUs     Edge timestamp in microseconds
     * @param lockedOut Rotation deliberately ignored (e.g. just after a switch press)
     */
    Result step(const uint8_t newState, const uint64_t nowUs, const bool lockedOut) {
        const int8_t delta = decode(m_state, newState);

        if (lockedOut) {
            // Follow the pins so the first edge after the lockout decodes from the
            // true position. The knob starts and ends a lockout on a detent, so the
            // ignored movement is whole detents and the accumulator stays aligned.
            m_state = newState;
            return {0, delta != 0};
        }

        if (delta == 0) {
            m_state = newState;  // No change, or a missed edge: resync to the pins
            return {0, false};
        }

        const bool afterQuietGap = m_lastEdgeUs == 0 || nowUs - m_lastEdgeUs >= m_config.burstWindowUs;
        m_lastEdgeUs = nowUs;
        if (afterQuietGap) {
            m_burstCount = 0;
        }

        if (m_lastAcceptedUs != 0 && nowUs - m_lastAcceptedUs < m_config.minTransitionUs) {
            return {0, true};
        }

        if (m_lastDelta != 0 && delta == -m_lastDelta) {
            // Saturate: sustained chatter must not wrap the count back below the
            // threshold and let transitions through again.
            if (m_burstCount < m_config.burstThreshold) {
                ++m_burstCount;
            }
            if (m_burstCount >= m_config.burstThreshold) {
                return {0, true};
            }
        } else {
            m_burstCount = 0;
        }

        m_state = newState;
        m_lastDelta = delta;
        m_lastAcceptedUs = nowUs;
        m_accumulator = static_cast<int8_t>(m_accumulator + delta);

        if (m_accumulator >= m_config.detentThreshold) {
            m_accumulator = static_cast<int8_t>(m_accumulator - m_config.detentThreshold);
            return {1, false};
        }
        if (m_accumulator <= -m_config.detentThreshold) {
            m_accumulator = static_cast<int8_t>(m_accumulator + m_config.detentThreshold);
            return {-1, false};
        }
        return {0, false};
    }

    [[nodiscard]] uint8_t state() const { return m_state; }

private:
    Config m_config;
    uint8_t m_state;              // Last accepted 2-bit state
    int8_t m_lastDelta = 0;       // Direction of the last accepted transition
    uint8_t m_burstCount = 0;     // Consecutive reversals inside the burst window
    int8_t m_accumulator = 0;     // Transitions toward the next detent
    uint64_t m_lastAcceptedUs = 0;
    uint64_t m_lastEdgeUs = 0;    // Last decoded edge, accepted or rejected
};

}  // namespace quadrature
