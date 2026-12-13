#pragma once

#include <atomic>

namespace radio
{

    /**
     * @brief Single-runner gate for the boot sync task, with re-run requests.
     *
     * At most one boot sync runs at a time. A power-on that arrives while a sync is in
     * flight (for example a fast PS0/PS1 during the final delay or the NVS save) must
     * not be lost: it requests a re-run, and the running task syncs once more before it
     * exits.
     *
     * Usage:
     *   requester: if (gate.requestRun()) spawn the task; if spawning fails, abandon().
     *   task:      do { gate.beginRun(); sync(); } while (gate.finishRun());
     *
     * Lock-free; requestRun() may race finishRun() from another task. Whichever side
     * wins the running flag owns the next run, so a request is never dropped.
     */
    class BootSyncGate
    {
    public:
        // True when the caller must start a run (none in flight; the caller now owns
        // it). Otherwise records a re-run request for the run in flight.
        bool requestRun()
        {
            if (tryAcquire())
            {
                return true;
            }
            rerunRequested_.store(true, std::memory_order_release);
            // The runner may have released between the failed acquire and the store,
            // after it checked for a re-run request: take the run here in that case.
            return tryAcquire();
        }

        // Start of each run: requests made before it are covered by this run.
        void beginRun() { rerunRequested_.store(false, std::memory_order_release); }

        // End of a run. True when a re-run was requested and the caller still owns the
        // gate: it must run again. False: the gate is free and the caller exits.
        bool finishRun()
        {
            running_.store(false, std::memory_order_release);
            if (!rerunRequested_.exchange(false, std::memory_order_acq_rel))
            {
                return false;
            }
            return tryAcquire();
        }

        // The owner could not start the task: free the gate.
        void abandon() { running_.store(false, std::memory_order_release); }

        bool isRunning() const { return running_.load(std::memory_order_acquire); }

    private:
        bool tryAcquire()
        {
            bool expected = false;
            return running_.compare_exchange_strong(expected, true, std::memory_order_acq_rel);
        }

        std::atomic<bool> running_{false};
        std::atomic<bool> rerunRequested_{false};
    };

} // namespace radio
