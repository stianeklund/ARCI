#pragma once

#include <atomic>
#include <cstdint>
#include "RadioState.h"

class NvsManager;

namespace radio
{
    class RadioTxScheduler;

    /**
     * @brief Current band and the per-band antenna-tuner (ATU) policy.
     *
     * The band follows VFO A (RadioState::bandNumber). The ATU policy records, per
     * receive band, whether TX-AT should be IN or THRU (RadioState::tunerConfiguredBands
     * / tunerEnabledBands) and applies it when the receive band changes or the radio
     * powers on.
     *
     * Persistence (R5): an AC set or answer that changes the policy runs on the dispatch
     * path, often on radio_task. It only asks NvsManager's save worker to write the
     * masks; it never commits flash itself. Requests made before the worker runs fold
     * into one commit of the latest masks.
     *
     * RadioManager owns it by value and forwards to it.
     */
    class BandTunerPolicy
    {
    public:
        // Band numbers follow the TS-590SG BD/BU order; 10 is general coverage.
        static constexpr int GENERAL_COVERAGE_BAND = 10;

        // Amateur band containing frequencyHz, else GENERAL_COVERAGE_BAND.
        static constexpr int bandFromFrequency(const uint64_t frequencyHz)
        {
            struct Range
            {
                uint64_t lowHz;
                uint64_t highHz;
            };
            constexpr Range bands[GENERAL_COVERAGE_BAND] = {
                {1'800'000, 2'000'000},   {3'500'000, 4'000'000},   {7'000'000, 7'300'000},
                {10'100'000, 10'150'000}, {14'000'000, 14'350'000}, {18'068'000, 18'168'000},
                {21'000'000, 21'450'000}, {24'890'000, 24'990'000}, {28'000'000, 29'700'000},
                {50'000'000, 54'000'000}};
            for (int band = 0; band < GENERAL_COVERAGE_BAND; ++band)
            {
                if (frequencyHz >= bands[band].lowHz && frequencyHz <= bands[band].highHz)
                {
                    return band;
                }
            }
            return GENERAL_COVERAGE_BAND;
        }

        static constexpr uint16_t bandBit(const int band) { return static_cast<uint16_t>(1U << band); }

        // True when recording `enabled` for bandBit changes the stored policy: the band
        // had no preference yet, or its IN/THRU flips. Only then is a save needed.
        static constexpr bool preferenceChanged(const uint16_t previousConfigured, const uint16_t previousEnabled,
                                                const uint16_t bit, const bool enabled)
        {
            const bool wasConfigured = (previousConfigured & bit) != 0;
            const bool wasEnabled = (previousEnabled & bit) != 0;
            return !wasConfigured || wasEnabled != enabled;
        }

        // state: band, VFO, power and ATU fields. radioTx: AC sets that apply the policy.
        BandTunerPolicy(RadioState &state, RadioTxScheduler &radioTx);

        BandTunerPolicy(const BandTunerPolicy &) = delete;
        BandTunerPolicy &operator=(const BandTunerPolicy &) = delete;
        BandTunerPolicy(BandTunerPolicy &&) = delete;
        BandTunerPolicy &operator=(BandTunerPolicy &&) = delete;

        // Save worker for the ATU masks. Null (unit tests): changes stay in RAM.
        void setNvsManager(NvsManager *nvs) { nvs_ = nvs; }

        // bandNumber from VFO A; no-op while VFO A is unknown.
        void updateBandFromVfoA();
        // bandNumber from frequencyHz; no-op for 0.
        void decodeBandFromFreq(uint64_t frequencyHz);

        // Records the current receive band's ATU IN/THRU preference. Requests a deferred
        // save when the policy changed. Never touches flash; safe under the dispatch lock.
        void setCurrentBandTunerEnabled(bool enabled);

        // Sends the configured ATU state for the current receive band (THRU for a band
        // without a preference). No-op while powered off: the boot sync applies it on
        // power-on.
        void applyCurrentBandTunerSetting();

        // Policy changes that requested a save since boot. Diagnostics and tests.
        uint32_t saveRequestCount() const { return saveRequests_.load(std::memory_order_relaxed); }

    private:
        RadioState &state_;
        RadioTxScheduler &radioTx_;
        NvsManager *nvs_ = nullptr;
        std::atomic<uint32_t> saveRequests_{0};

        static constexpr const char *TAG = "BandTuner";
    };

} // namespace radio
