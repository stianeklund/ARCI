#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <string>
#include <string_view>
#include "ArciSettings.h"
#include "CatPortSessions.h"
#include "PanelActivity.h"
#include "PendingVfoSet.h"
#include "RadioMirrorGroups.h"
#include "QueryBookkeeping.h"
#include "TransmitOwnership.h"

namespace radio {

/**
 * @brief Single authoritative data model for all radio state
 *
 * The nested groups (vfo, rx, tx, cw, tone, meters, memory) mirror the radio. arci
 * holds the settings only ARCI has; the rest is link, power and bookkeeping state.
 *
 * Mirror fields are atomic: command handlers write them under the dispatch mutex,
 * while the button, encoder, macro and UI paths read and write them outside it.
 * Fields of 4 bytes or less are lock-free on Xtensa. The 64-bit ones (the VFO
 * frequencies) are not: ESP-IDF implements their atomic operations with a short
 * spinlock critical section, which is safe from any task on either core.
 *
 * Lives in internal SRAM, which the ESP32-S3 CPU reads without a data cache, so
 * member order carries no performance meaning: fields are grouped by topic only.
 **/
struct RadioState {
    VfoMirror vfo;
    RxMirror rx;
    TxMirror tx;
    CwMirror cw;
    ToneMirror tone;
    MeterMirror meters;
    MemoryMirror memory;

    // Settings only ARCI has
    ArciSettings arci;

    // Radio link and power (PS)
    std::atomic<bool> radioConnected{false};        // Physical radio connection status
    std::atomic<bool> powerOn{false};               // Radio power state
    std::atomic<bool> powerStateEstablished{false}; // Has PS answer been received from radio?
    // Power-off debounce: timestamp when PS0 was requested locally
    // Used to ignore PS1 responses during radio power-down sequence (~2s window)
    std::atomic<uint64_t> powerOffRequestTime{0};
    std::atomic<bool> keepAlive{false}; // Keep alive status

    // Physical radio AI mode as last reported (0, 2 or 4). AI_MODE_UNKNOWN until the
    // radio answers AI; so the first collector enforcement is not a false mismatch.
    // Every consumer tests for 2/4 explicitly, so unknown behaves like AI off.
    static constexpr uint8_t AI_MODE_UNKNOWN = 0xFF;
    std::atomic<uint8_t> aiMode{AI_MODE_UNKNOWN};
    std::atomic<uint64_t> lastAiCoordinationTime{0}; // Timestamp of last AI coordination (for debouncing)

    // Transverter (EX056 and XO)
    std::atomic<bool> transverter{false};          // Transverter mode
    std::atomic<bool> transverterOffsetPlus{true}; // Transverter offset direction (true=plus, false=minus)
    std::atomic<uint64_t> transverterOffsetHz{0};  // Transverter offset frequency in Hz

    // Menu and front-panel settings (MF/LK/MK/VG/VR)
    std::atomic<int> menuBank{0};       // Menu bank (0=A, 1=B)
    std::atomic<bool> panelLock{false}; // Panel lock status (accessed by ButtonHandler)
    std::atomic<int> modeKey{0};        // Mode key
    std::atomic<int> vgs1Target{0};     // VGS-1 target
    std::atomic<int> vgs1Status{0};     // VGS-1 status

    // Transmitter owner, mode and timeout; the one source of "is the radio transmitting"
    TransmitOwnership transmitOwnership;

    // Local FA/FB sets awaiting radio confirmation
    PendingVfoSet pendingVfoA;
    PendingVfoSet pendingVfoB;

    PanelActivity panelActivity;
    std::atomic<bool> macroInProgress{false}; // Flag indicating macro execution in progress

    // When state for each command last arrived; see QueryBookkeeping.h
    mutable CommandTimestampTable commandCache;

    // When each query was last sent to the radio; see QueryBookkeeping.h
    mutable RadioQueryLog queryTracker;

    // Per CAT port AI mode and forwarding state. Mutable: ForwardingPolicy records
    // dedup and query state through a const RadioState.
    mutable CatPortSessions catPorts;

    // Radio-side (base) VFO frequency range of the TS-590SG: 30 kHz - 60 MHz.
    // The CAT spec carries frequencies as an 11-digit Hz field (FA/FB/IF/XI P1)
    // and gives no range; the radio rejects anything outside its tuning range.
    // Transverter display offsets are applied on top of this base range by
    // RadioManager and never reach the radio or this check.
    static constexpr uint64_t MIN_FREQUENCY_HZ = 30'000;
    static constexpr uint64_t MAX_FREQUENCY_HZ = 60'000'000;

    /**
         * @brief Check if a radio (base) frequency is inside the TS-590SG tuning range
         */
    static constexpr bool isValidFrequency(const uint64_t freq)
    {
        return freq >= MIN_FREQUENCY_HZ && freq <= MAX_FREQUENCY_HZ;
    }

    /**
         * @brief Check if mode value is valid
         */
    static bool isValidMode(const int8_t mode)
    {
        return mode >= 0 && mode <= 9; // Typical mode range for most radios
    }

    /**
         * @brief Check if radio is in split mode based on VFO selection
         * @return true if RX and TX VFOs are different (split mode)
         */
    bool isInSplitMode() const
    {
        return vfo.currentRxVfo.load(std::memory_order_relaxed) != vfo.currentTxVfo.load(std::memory_order_relaxed);
    }

    /**
         * @brief Get the frequency of the currently active receive VFO
         * @return Current RX frequency in Hz
         */
    uint64_t getCurrentRxFrequency() const
    {
        return vfo.currentRxVfo.load(std::memory_order_relaxed) == 0
                   ? vfo.vfoAFrequency.load(std::memory_order_relaxed)
                   : vfo.vfoBFrequency.load(std::memory_order_relaxed);
    }
};

} // namespace radio
