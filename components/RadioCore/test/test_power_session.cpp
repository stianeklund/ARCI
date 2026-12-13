/**
 * @file test_power_session.cpp
 * @brief PowerSession: the local power-on latch (R14) and the boot sync it triggers.
 *
 * Unit-test builds never start the boot sync task; bootSyncRequestCount() counts the
 * requests made while powered on, which is what the PS handler decides.
 */

#include <memory>
#include "unity.h"
#include "test_hooks.h"
#include "../../SerialHandler/mock/include/MockSerialHandler.h"
#include "PowerSession.h"
#include "RadioManager.h"

using radio::LocalPowerOnLatch;
using radio::PowerSession;

namespace {
    class PowerTestRadioManager : public radio::RadioManager {
    public:
        PowerTestRadioManager(MockSerialHandler &radioSerial, MockSerialHandler &usbSerial)
            : RadioManager(radioSerial, usbSerial) {}

        using RadioManager::powerSession;
    };

    // Heap: RadioManager is large (RadioState, the radio-TX queue storage).
    struct PowerFixture {
        PowerFixture()
            : radioSerial(std::make_unique<MockSerialHandler>()),
              usbSerial(std::make_unique<MockSerialHandler>()),
              rm(std::make_unique<PowerTestRadioManager>(*radioSerial, *usbSerial)) {}

        uint32_t bootSyncs() { return rm->powerSession().bootSyncRequestCount(); }

        std::unique_ptr<MockSerialHandler> radioSerial;
        std::unique_ptr<MockSerialHandler> usbSerial;
        std::unique_ptr<PowerTestRadioManager> rm;
    };

    void test_local_power_on_latch() {
        LocalPowerOnLatch latch;

        // A radio PS1 that turns the interface on syncs; a repeat does not.
        TEST_ASSERT_TRUE(latch.onRadioPowerOn(true));
        TEST_ASSERT_FALSE(latch.onRadioPowerOn(false));

        // A local power-on waits for the radio's answer, which then syncs once.
        latch.onLocalPowerSet(true, true);
        TEST_ASSERT_TRUE(latch.isPending());
        TEST_ASSERT_TRUE(latch.onRadioPowerOn(false));
        TEST_ASSERT_FALSE(latch.isPending());
        TEST_ASSERT_FALSE(latch.onRadioPowerOn(false));

        // A PS1 to an interface that is already on (client keepalive) arms nothing.
        latch.onLocalPowerSet(true, false);
        TEST_ASSERT_FALSE(latch.isPending());
        TEST_ASSERT_FALSE(latch.onRadioPowerOn(false));

        // A local PS0 before the radio confirmed cancels the pending power-on.
        latch.onLocalPowerSet(true, true);
        latch.onLocalPowerSet(false, true);
        TEST_ASSERT_FALSE(latch.isPending());
        TEST_ASSERT_FALSE(latch.onRadioPowerOn(false));

        // An answer that turns the interface on itself also consumes the latch, so the
        // next answer does not sync a second time.
        latch.onLocalPowerSet(true, true);
        TEST_ASSERT_TRUE(latch.onRadioPowerOn(true));
        TEST_ASSERT_FALSE(latch.onRadioPowerOn(false));
    }

    // R14: after a local PS0 then PS1 (e.g. from the PC), the radio's PS1 answer must
    // start the same boot sync as a power-on first noticed from the radio. The local
    // PS1 already set powerOn, so before the fix that answer was "no change" and the
    // radio was never re-read.
    void test_local_ps0_ps1_runs_boot_sync_on_radio_answer() {
        PowerFixture f;
        auto &rm = *f.rm;

        rm.getRemoteCATHandler().parseMessage("PS1;");
        TEST_ASSERT_EQUAL(radio::PowerState::On, rm.getPowerState());
        TEST_ASSERT_EQUAL_UINT32(1, f.bootSyncs());
        rm.getRemoteCATHandler().parseMessage("PS1;");
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, f.bootSyncs(), "A repeated radio PS1 is no power-on");

        rm.getLocalCATHandler().parseMessage("PS0;");
        TEST_ASSERT_EQUAL(radio::PowerState::Off, rm.getPowerState());
        rm.getLocalCATHandler().parseMessage("PS1;");
        TEST_ASSERT_EQUAL(radio::PowerState::On, rm.getPowerState());
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, f.bootSyncs(), "The local set waits for the radio's answer");

        rm.getRemoteCATHandler().parseMessage("PS1;");
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(2, f.bootSyncs(), "The radio's PS1 after a local power-on must boot-sync");

        rm.getRemoteCATHandler().parseMessage("PS1;");
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(2, f.bootSyncs(), "Later radio PS1 answers are no power-on");
    }

    // A client sending PS1; as a keepalive to a powered interface must not re-sync.
    void test_local_ps1_while_on_does_not_boot_sync() {
        PowerFixture f;
        auto &rm = *f.rm;

        rm.getRemoteCATHandler().parseMessage("PS1;");
        TEST_ASSERT_EQUAL_UINT32(1, f.bootSyncs());

        rm.getLocalCATHandler().parseMessage("PS1;");
        rm.getRemoteCATHandler().parseMessage("PS1;");
        TEST_ASSERT_EQUAL_UINT32(1, f.bootSyncs());
    }

    // A local PS0 still sends PS0; three times (inline in unit tests) and never syncs.
    void test_local_ps0_sends_power_off_repeats() {
        PowerFixture f;
        auto &rm = *f.rm;

        rm.getRemoteCATHandler().parseMessage("PS1;");
        f.radioSerial->sentMessages.clear();

        rm.getLocalCATHandler().parseMessage("PS0;");
        int ps0Count = 0;
        for (const auto &frame : f.radioSerial->sentMessages) {
            if (frame == "PS0;") {
                ++ps0Count;
            }
        }
        TEST_ASSERT_EQUAL(3, ps0Count);
        TEST_ASSERT_EQUAL_UINT32(1, f.bootSyncs());
    }
} // namespace

extern "C" void run_power_session_tests(void) {
    RUN_TEST(test_local_power_on_latch);
    RUN_TEST(test_local_ps0_ps1_runs_boot_sync_on_radio_answer);
    RUN_TEST(test_local_ps1_while_on_does_not_boot_sync);
    RUN_TEST(test_local_ps0_sends_power_off_repeats);
}
