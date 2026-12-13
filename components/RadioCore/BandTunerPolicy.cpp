#include "BandTunerPolicy.h"

#include "NvsManager.h"
#include "RadioTxScheduler.h"
#include "esp_log.h"
#include "esp_timer.h"

namespace radio
{

    BandTunerPolicy::BandTunerPolicy(RadioState &state, RadioTxScheduler &radioTx) :
        state_(state), radioTx_(radioTx)
    {
    }

    void BandTunerPolicy::updateBandFromVfoA()
    {
        if (const uint64_t freq = state_.vfoAFrequency.load(); freq > 0)
        {
            decodeBandFromFreq(freq);
        }
    }

    void BandTunerPolicy::decodeBandFromFreq(const uint64_t frequencyHz)
    {
        if (frequencyHz == 0)
            return;

        state_.bandNumber.store(bandFromFrequency(frequencyHz), std::memory_order_relaxed);
    }

    void BandTunerPolicy::setCurrentBandTunerEnabled(const bool enabled)
    {
        const uint64_t frequency = state_.getCurrentRxFrequency();
        if (frequency == 0)
        {
            ESP_LOGW(TAG, "Ignoring ATU band preference because the receive frequency is unknown");
            return;
        }
        const int band = bandFromFrequency(frequency);
        const uint16_t bit = bandBit(band);

        const uint16_t previousConfigured = state_.tunerConfiguredBands.fetch_or(bit, std::memory_order_relaxed);
        const uint16_t previousEnabled =
            enabled ? state_.tunerEnabledBands.fetch_or(bit, std::memory_order_relaxed)
                    : state_.tunerEnabledBands.fetch_and(static_cast<uint16_t>(~bit), std::memory_order_relaxed);

        if (!preferenceChanged(previousConfigured, previousEnabled, bit, enabled))
        {
            return;
        }

        // R5: this runs on the dispatch path (radio_task for AC answers). The worker
        // reads the masks when it runs, so a burst of changes is saved once, latest wins.
        saveRequests_.fetch_add(1, std::memory_order_relaxed);
        if (nvs_ != nullptr)
        {
            nvs_->requestTunerBandSave();
        }
        ESP_LOGI(TAG, "ATU %s for band %d; save requested", enabled ? "IN" : "THRU", band);
    }

    void BandTunerPolicy::applyCurrentBandTunerSetting()
    {
        // While the radio is off an AC set cannot take effect, and marking the AC cache
        // here would suppress the real apply after power-on. The boot sync applies the
        // policy once the radio reports PS1.
        if (!state_.powerOn.load())
        {
            return;
        }

        const uint64_t frequency = state_.getCurrentRxFrequency();
        if (frequency == 0)
        {
            return;
        }

        const int band = bandFromFrequency(frequency);
        const uint16_t bit = bandBit(band);
        const uint16_t configured = state_.tunerConfiguredBands.load(std::memory_order_relaxed);
        // A band that has never been configured is deliberately bypassed. That lets
        // enabling the ATU on one band turn it off automatically on every other band.
        const bool enabled = (configured & bit) != 0 &&
                             (state_.tunerEnabledBands.load(std::memory_order_relaxed) & bit) != 0;
        // On boot there is no AC response cached yet. In that case the default false
        // state is not evidence that the physical tuner is bypassed, so still issue
        // the command to restore the persisted policy.
        if (state_.commandCache.get("AC") != 0 &&
            state_.txAtIn.load(std::memory_order_relaxed) == enabled)
        {
            return;
        }

        state_.txAtIn.store(enabled, std::memory_order_relaxed);
        // AC...0 explicitly stops a tune operation. Do not infer ATU completion from
        // RX; which only reports the transmitter state and may arrive independently.
        state_.atTuning.store(false, std::memory_order_relaxed);
        state_.commandCache.update("AC", esp_timer_get_time());
        radioTx_.send(enabled ? "AC010;" : "AC000;");
        ESP_LOGD(TAG, "Applied saved ATU %s for band %d", enabled ? "IN" : "THRU", band);
    }

} // namespace radio
