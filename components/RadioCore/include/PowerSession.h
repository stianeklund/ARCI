#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include "BootSyncGate.h"
#include "RadioState.h"

class NvsManager;

namespace radio
{
    class BandTunerPolicy;
    class RadioTxScheduler;

    /**
     * @brief Holds a local power-on until the radio confirms it (R14).
     *
     * A local PS1 sets powerOn before the radio is up, so the radio's own PS1 answer is
     * no longer a state change. The latch makes that answer start the boot sync anyway,
     * exactly as a power-on first noticed from the radio does. The sync waits for the
     * radio's answer, not the local set, because the radio needs time to start before
     * it answers queries.
     *
     * Pure (no RTOS calls). Lock-free; local sets run under the dispatch lock, radio
     * answers too, so the calls do not interleave in practice.
     */
    class LocalPowerOnLatch
    {
    public:
        // A local PS set. interfaceTurnedOn: this set changed the interface from off to
        // on. A PS1 to an interface that is already on (a client keepalive) does not arm
        // the latch; a PS0 clears it.
        void onLocalPowerSet(const bool powerOn, const bool interfaceTurnedOn)
        {
            if (!powerOn)
            {
                pending_.store(false, std::memory_order_relaxed);
            }
            else if (interfaceTurnedOn)
            {
                pending_.store(true, std::memory_order_relaxed);
            }
        }

        // The radio answered PS1 (accepted past the power-off debounce). True when a boot
        // sync is due: the answer itself turned the interface on, or a local power-on was
        // waiting for it. Consumes the pending local power-on either way.
        bool onRadioPowerOn(const bool interfaceTurnedOn)
        {
            const bool awaited = pending_.exchange(false, std::memory_order_relaxed);
            return interfaceTurnedOn || awaited;
        }

        bool isPending() const { return pending_.load(std::memory_order_relaxed); }

    private:
        std::atomic<bool> pending_{false};
    };

    /**
     * @brief Radio power session: boot sync after power-on, transverter menu sync,
     *        paced power-off.
     *
     * The boot sync re-reads the radio (core state, common menus, all EX menus) on its
     * own task, off the dispatch lock, and saves the EX menu to NVS. At most one sync
     * runs at a time; a power-on during a sync requests one more run (BootSyncGate).
     * Unit-test builds never start the task.
     *
     * RadioManager owns it by value and forwards to it.
     */
    class PowerSession
    {
    public:
        // EX menus read by syncTransverterMenuSettings(): EX056 transverter enable,
        // EX059 HF / EX060 VHF linear amplifier control, EX085 DRV connector function.
        // The boot sync runs that sync first (its answers set the transverter state
        // before the core-state answers arrive) and skips these menus in its EX sweep,
        // so each is queried once per power-on.
        static constexpr std::array<uint8_t, 4> TRANSVERTER_SYNC_EX_MENUS{56, 59, 60, 85};
        static constexpr bool isTransverterSyncExMenu(const size_t menu)
        {
            for (const uint8_t synced : TRANSVERTER_SYNC_EX_MENUS)
            {
                if (menu == synced)
                {
                    return true;
                }
            }
            return false;
        }

        // state: power and connection flags. radioTx: every frame to the radio.
        // bandTuner: applies the saved per-band ATU policy at the start of each sync.
        PowerSession(const RadioState &state, RadioTxScheduler &radioTx, BandTunerPolicy &bandTuner);

        PowerSession(const PowerSession &) = delete;
        PowerSession &operator=(const PowerSession &) = delete;
        PowerSession(PowerSession &&) = delete;
        PowerSession &operator=(PowerSession &&) = delete;

        // Target of the boot sync's EX menu save. Null: the save is skipped.
        void setNvsManager(NvsManager *nvs) { nvs_ = nvs; }

        // A local PS set (any local source) after the handler updated powerOn.
        // interfaceTurnedOn: updatePowerState reported an off -> on change.
        void onLocalPowerSet(const bool powerOn, const bool interfaceTurnedOn)
        {
            powerOnLatch_.onLocalPowerSet(powerOn, interfaceTurnedOn);
        }

        // The radio answered PS1. Requests a boot sync when the answer turned the
        // interface on, or confirms a local power-on (R14). True when requested.
        bool onRadioPowerOn(bool interfaceTurnedOn);

        // Starts the boot sync task while powered on. A request during a sync in flight
        // becomes one more run instead of being lost.
        void requestBootSync();

        // Queries TRANSVERTER_SYNC_EX_MENUS, XO and AN. Runs inline and may wait for
        // radio-TX queue headroom (RadioTxScheduler::sendBackground): never call under
        // the dispatch lock. True when the queries were sent (powered on, keepAlive,
        // radio connected).
        bool syncTransverterMenuSettings() const;

        // PS0; three times, 50 ms apart, from a one-shot task off the dispatch lock (the
        // TS-590SG can drop it while busy). If the task cannot be created the repeats
        // are queued inline; the drainer still paces them. Unit tests send inline.
        void sendPowerOffAsync() const;

        // Boot syncs requested while powered on since boot, including requests folded
        // into a sync in flight. Diagnostics and tests.
        uint32_t bootSyncRequestCount() const { return bootSyncRequests_.load(std::memory_order_relaxed); }

    private:
        static void bootSequenceTask(void *pvParameters);
        // One full boot sync: transverter sync, ATU policy, core/phase-2/EX queries,
        // EX menu NVS save. Stops early once the interface powers off.
        void runBootSync();
        static void powerOffTask(void *pvParameters);

        static constexpr int POWER_OFF_REPEATS = 3;

        // Core state queried first. PS/AI are not here: InterfaceSystemCommandHandler
        // handles them. Commands that may return ?; in some modes are last.
        static constexpr size_t BOOT_SEQUENCE_SIZE = 24;
        static constexpr std::array<const char *, BOOT_SEQUENCE_SIZE> bootSequence_{
            // Core state: VFO, mode, frequencies
            "IF;", "FR;", "FT;", "MD;", "FA;", "FB;",
            // DSP/Filter settings
            "FL;", "SH;", "SL;",
            // TX/RX settings
            "PC;", "SQ0;", "XT;", "RT;",
            // Gain knobs: panel encoders accumulate from cached state, so RF/AF
            // gain must be primed from the radio or the first click jumps to ~0.
            "AG0;", "RG;",
            // Button states for panel sync
            "PA;", "RA;", "NB;", "NR;", "NT;", "VX;",
            // Optional (may fail in some modes)
            "GC;", "TO;", "SP;"};

        // Phase 2: common commands the TS-590G Programmer queries.
        static constexpr size_t BOOT_PHASE2_CMD_COUNT = 13;
        static constexpr std::array<const char *, BOOT_PHASE2_CMD_COUNT> bootPhase2Commands_{
            "FS;", "GT;", "KS;", "LK;", "MG;", "ML;",
            "NL;", "PL;", "PR;", "RL;", "SD;", "VD;", "VG;"};

        static constexpr size_t EX_MENU_COUNT = 100;

        const RadioState &state_;
        RadioTxScheduler &radioTx_;
        BandTunerPolicy &bandTuner_;
        NvsManager *nvs_ = nullptr;

        BootSyncGate bootSyncGate_;
        LocalPowerOnLatch powerOnLatch_;
        std::atomic<uint32_t> bootSyncRequests_{0};
        // Rate limit for the "re-run requested" log. Dispatch path only.
        uint64_t lastRerunLogUs_ = 0;

        static constexpr const char *TAG = "PowerSession";
    };

} // namespace radio
