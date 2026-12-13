/**
 * @file test_band_tuner_policy.cpp
 * @brief BandTunerPolicy: band decoding, the ATU preference save decision, and that
 *        AC answers only request a deferred save (R5).
 *
 * The commit itself runs on NvsManager's save worker, which unit tests do not wire:
 * saveRequestCount() records what the dispatch path asked for.
 */

#include <memory>
#include "unity.h"
#include "test_hooks.h"
#include "../../SerialHandler/mock/include/MockSerialHandler.h"
#include "BandTunerPolicy.h"
#include "RadioManager.h"

using radio::BandTunerPolicy;

namespace {
    class TunerTestRadioManager : public radio::RadioManager {
    public:
        TunerTestRadioManager(MockSerialHandler &radioSerial, MockSerialHandler &usbSerial)
            : RadioManager(radioSerial, usbSerial) {}

        using RadioManager::bandTunerPolicy;
    };

    // Heap: RadioManager is large (RadioState, the radio-TX queue storage).
    struct TunerFixture {
        TunerFixture()
            : radioSerial(std::make_unique<MockSerialHandler>()),
              usbSerial(std::make_unique<MockSerialHandler>()),
              rm(std::make_unique<TunerTestRadioManager>(*radioSerial, *usbSerial)) {}

        uint32_t saveRequests() { return rm->bandTunerPolicy().saveRequestCount(); }

        std::unique_ptr<MockSerialHandler> radioSerial;
        std::unique_ptr<MockSerialHandler> usbSerial;
        std::unique_ptr<TunerTestRadioManager> rm;
    };

    constexpr uint16_t TWENTY_METERS = BandTunerPolicy::bandBit(4);

    void test_band_from_frequency_edges() {
        TEST_ASSERT_EQUAL(0, BandTunerPolicy::bandFromFrequency(1'800'000));
        TEST_ASSERT_EQUAL(0, BandTunerPolicy::bandFromFrequency(2'000'000));
        TEST_ASSERT_EQUAL(10, BandTunerPolicy::bandFromFrequency(1'799'999));
        TEST_ASSERT_EQUAL(10, BandTunerPolicy::bandFromFrequency(2'000'001));
        TEST_ASSERT_EQUAL(1, BandTunerPolicy::bandFromFrequency(3'573'000));
        TEST_ASSERT_EQUAL(2, BandTunerPolicy::bandFromFrequency(7'074'000));
        TEST_ASSERT_EQUAL(3, BandTunerPolicy::bandFromFrequency(10'136'000));
        TEST_ASSERT_EQUAL(4, BandTunerPolicy::bandFromFrequency(14'074'000));
        TEST_ASSERT_EQUAL(5, BandTunerPolicy::bandFromFrequency(18'100'000));
        TEST_ASSERT_EQUAL(6, BandTunerPolicy::bandFromFrequency(21'074'000));
        TEST_ASSERT_EQUAL(7, BandTunerPolicy::bandFromFrequency(24'915'000));
        TEST_ASSERT_EQUAL(8, BandTunerPolicy::bandFromFrequency(29'700'000));
        TEST_ASSERT_EQUAL(9, BandTunerPolicy::bandFromFrequency(50'313'000));
        TEST_ASSERT_EQUAL(9, BandTunerPolicy::bandFromFrequency(54'000'000));
        TEST_ASSERT_EQUAL(10, BandTunerPolicy::bandFromFrequency(54'000'001));
        TEST_ASSERT_EQUAL(10, BandTunerPolicy::bandFromFrequency(5'357'000));
        TEST_ASSERT_EQUAL(10, BandTunerPolicy::bandFromFrequency(0));
    }

    void test_preference_changed_decides_save() {
        constexpr uint16_t bit = TWENTY_METERS;
        // First preference for the band: save, whichever way.
        TEST_ASSERT_TRUE(BandTunerPolicy::preferenceChanged(0, 0, bit, false));
        TEST_ASSERT_TRUE(BandTunerPolicy::preferenceChanged(0, 0, bit, true));
        // Same preference again: nothing to save.
        TEST_ASSERT_FALSE(BandTunerPolicy::preferenceChanged(bit, bit, bit, true));
        TEST_ASSERT_FALSE(BandTunerPolicy::preferenceChanged(bit, 0, bit, false));
        // IN/THRU flip: save.
        TEST_ASSERT_TRUE(BandTunerPolicy::preferenceChanged(bit, bit, bit, false));
        TEST_ASSERT_TRUE(BandTunerPolicy::preferenceChanged(bit, 0, bit, true));
        // Other bands' bits do not matter.
        constexpr uint16_t forty = BandTunerPolicy::bandBit(2);
        TEST_ASSERT_FALSE(BandTunerPolicy::preferenceChanged(bit | forty, bit, bit, true));
        TEST_ASSERT_TRUE(BandTunerPolicy::preferenceChanged(forty, forty, bit, true));
    }

    // R5: AC answers arrive on radio_task under the dispatch lock. They may only request
    // a save (the NVS worker commits later); repeats that change nothing request none,
    // and after a burst the masks hold the last answer for the worker to read.
    void test_ac_answers_request_deferred_save_only_on_change() {
        TunerFixture f;
        auto &rm = *f.rm;
        auto &state = rm.getState();
        state.currentRxVfo.store(0);
        rm.updateVfoAFrequency(14'074'000); // 20 m; powered off, so no AC is applied

        rm.getRemoteCATHandler().parseMessage("AC010;"); // TX-AT IN: first preference
        TEST_ASSERT_EQUAL_UINT32(1, f.saveRequests());
        TEST_ASSERT_EQUAL_UINT16(TWENTY_METERS, state.tunerConfiguredBands.load());
        TEST_ASSERT_EQUAL_UINT16(TWENTY_METERS, state.tunerEnabledBands.load());

        rm.getRemoteCATHandler().parseMessage("AC110;"); // RX-AT changed only
        rm.getRemoteCATHandler().parseMessage("AC111;"); // tuning with TX-AT IN
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, f.saveRequests(), "Unchanged preference must not request a save");

        rm.getRemoteCATHandler().parseMessage("AC001;"); // tune start with TX-AT THRU: no preference
        TEST_ASSERT_EQUAL_UINT32(1, f.saveRequests());
        TEST_ASSERT_EQUAL_UINT16(TWENTY_METERS, state.tunerEnabledBands.load());

        // Burst of flips: one request each, the masks end at the last answer.
        rm.getRemoteCATHandler().parseMessage("AC000;");
        rm.getRemoteCATHandler().parseMessage("AC010;");
        rm.getRemoteCATHandler().parseMessage("AC000;");
        TEST_ASSERT_EQUAL_UINT32(4, f.saveRequests());
        TEST_ASSERT_EQUAL_UINT16(TWENTY_METERS, state.tunerConfiguredBands.load());
        TEST_ASSERT_EQUAL_UINT16(0, state.tunerEnabledBands.load());
    }

    void test_band_follows_vfo_a() {
        TunerFixture f;
        auto &rm = *f.rm;
        rm.getState().bandNumber.store(0);

        rm.updateBandFromVfoA(); // VFO A unknown: unchanged
        TEST_ASSERT_EQUAL(0, rm.getState().bandNumber.load());

        rm.updateVfoAFrequency(21'074'000);
        rm.updateBandFromVfoA();
        TEST_ASSERT_EQUAL(6, rm.getState().bandNumber.load());

        rm.decodeBandFromFreq(0); // ignored
        TEST_ASSERT_EQUAL(6, rm.getState().bandNumber.load());
        rm.decodeBandFromFreq(144'300'000);
        TEST_ASSERT_EQUAL(BandTunerPolicy::GENERAL_COVERAGE_BAND, rm.getState().bandNumber.load());
    }
} // namespace

extern "C" void run_band_tuner_policy_tests(void) {
    RUN_TEST(test_band_from_frequency_edges);
    RUN_TEST(test_preference_changed_decides_save);
    RUN_TEST(test_ac_answers_request_deferred_save_only_on_change);
    RUN_TEST(test_band_follows_vfo_a);
}
