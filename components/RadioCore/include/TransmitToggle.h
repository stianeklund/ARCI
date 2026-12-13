#pragma once

#include <cstdint>

namespace radio
{

    // What the caller of a toggle may do. Only ToggleTarget::Transmit tells them apart.
    enum class TogglePermission : uint8_t
    {
        Full,       // may start and end a transmission
        EndOwnOnly, // locked panel or interface off: may only end a TX its own source started
    };

    /**
     * @brief The MOX short-press decision (R15), evaluated under the dispatch lock.
     *
     * Transmitting: RX; when the caller may act fully or its source owns the TX.
     * Receiving: TX0; only with full permission.
     * Returns nullptr when nothing is to be sent.
     */
    constexpr const char *transmitToggleFrame(const bool transmitting, const bool sourceOwnsTx,
                                              const TogglePermission permission)
    {
        const bool full = permission == TogglePermission::Full;
        if (transmitting)
        {
            return (full || sourceOwnsTx) ? "RX;" : nullptr;
        }
        return full ? "TX0;" : nullptr;
    }

} // namespace radio
