/**
 * @file test_display_sink.cpp
 * @brief DisplaySink: the one display write path and its UIDE0 gate (R9).
 *
 * Before R9 only RadioManager::sendToDisplay checked UIDE0; SET mirroring, radio answer
 * forwarding, the FA/FB refresh, UIBL, UIPS, UI popups and display query answers wrote
 * the UART directly. test_uide0_blocks_every_display_write_path drives each of them.
 */

#include <cstdint>
#include <memory>
#include "unity.h"
#include "test_hooks.h"
#include "../../SerialHandler/mock/include/MockSerialHandler.h"
#include "DisplaySink.h"
#include "RadioManager.h"

using radio::CommandSource;
using radio::DisplaySink;
using radio::RadioState;

namespace {
    // Heap: RadioState and RadioManager are large.
    struct SinkFixture {
        SinkFixture() : state(std::make_unique<RadioState>()), sink(std::make_unique<DisplaySink>(*state)) {
            sink->attach(&uart);
        }
        std::unique_ptr<RadioState> state;
        MockSerialHandler uart;
        std::unique_ptr<DisplaySink> sink;
    };

    void test_display_sink_gates_on_uide0() {
        SinkFixture f;
        TEST_ASSERT_EQUAL(ESP_OK, f.sink->sendMessage("FA00014150000;"));
        TEST_ASSERT_EQUAL(1, f.uart.sentMessages.size());

        f.state->displayCommunicationEnabled.store(false);
        f.uart.clearSentMessages();
        TEST_ASSERT_EQUAL(ESP_ERR_INVALID_STATE, f.sink->sendMessage("FA00014150000;"));
        TEST_ASSERT_TRUE(f.uart.sentMessages.empty());

        // The UIDE answer passes, so the display can read the state back.
        TEST_ASSERT_EQUAL(ESP_OK, f.sink->sendCommsControl("UIDE0;"));
        TEST_ASSERT_EQUAL_STRING("UIDE0;", f.uart.sentMessages.back().c_str());
    }

    void test_display_sink_unattached_writes_nothing() {
        SinkFixture f;
        f.sink->attach(nullptr);
        TEST_ASSERT_FALSE(f.sink->isAttached());
        TEST_ASSERT_EQUAL(ESP_ERR_INVALID_STATE, f.sink->sendMessage("FA00014150000;"));
        TEST_ASSERT_EQUAL(ESP_ERR_INVALID_STATE, f.sink->sendCommsControl("UIDE1;"));
        TEST_ASSERT_TRUE(f.uart.sentMessages.empty());
    }

    // A frame dropped by UIDE0 never reached the display: the FA dedup slot committed
    // for it is rolled back, so the same value is sent again after UIDE1.
    void test_display_sink_gated_frame_rolls_back_dedup() {
        SinkFixture f;
        auto &fwd = f.state->accessForwardState(CommandSource::Display);
        fwd.lastFAMessage.store(14150000);
        f.state->displayCommunicationEnabled.store(false);
        (void)f.sink->sendMessage("FA00014150000;");
        TEST_ASSERT_TRUE(fwd.lastFAMessage.load() == UINT64_MAX);
    }

    void test_display_sink_user_activity_wakes_then_queries() {
        SinkFixture f;
        f.state->displayAwake.store(false);

        f.sink->signalUserActivity(1'000'000);
        TEST_ASSERT_EQUAL(2, f.uart.sentMessages.size());
        TEST_ASSERT_EQUAL_STRING("UIPS1;", f.uart.sentMessages[0].c_str());
        TEST_ASSERT_EQUAL_STRING("UIPS;", f.uart.sentMessages[1].c_str());

        f.uart.clearSentMessages();
        f.sink->signalUserActivity(1'000'000 + DisplaySink::WAKE_DEBOUNCE_US - 1);
        TEST_ASSERT_TRUE_MESSAGE(f.uart.sentMessages.empty(), "wake is debounced");

        // Awake: the state query repeats only after STATE_QUERY_INTERVAL_US.
        f.sink->setAwake(true);
        f.sink->signalUserActivity(2'000'000);
        TEST_ASSERT_TRUE(f.uart.sentMessages.empty());
        f.sink->signalUserActivity(1'000'000 + DisplaySink::STATE_QUERY_INTERVAL_US);
        TEST_ASSERT_EQUAL(1, f.uart.sentMessages.size());
        TEST_ASSERT_EQUAL_STRING("UIPS;", f.uart.sentMessages[0].c_str());
    }

    // ---------------------------------------------------------------------------
    // R9 through RadioManager: every display write path honours UIDE0.
    // ---------------------------------------------------------------------------

    struct ManagerFixture {
        ManagerFixture()
            : radioSerial(std::make_unique<MockSerialHandler>()),
              usbSerial(std::make_unique<MockSerialHandler>()),
              display(std::make_unique<MockSerialHandler>()),
              rm(std::make_unique<radio::RadioManager>(*radioSerial, *usbSerial)) {
            auto &state = rm->getState();
            state.powerOn.store(true);
            state.keepAlive.store(true);
            rm->setDisplaySerial(display.get());
        }
        ~ManagerFixture() { rm->setDisplaySerial(nullptr); }

        std::unique_ptr<MockSerialHandler> radioSerial;
        std::unique_ptr<MockSerialHandler> usbSerial;
        std::unique_ptr<MockSerialHandler> display;
        std::unique_ptr<radio::RadioManager> rm;
    };

    struct DisplayPath {
        const char *name;
        bool writesWhenEnabled; // asserted in the UIDE1 round (paths whose output is certain)
        void (*run)(radio::RadioManager &rm, int round);
    };

    const DisplayPath kDisplayPaths[] = {
        {"sendToDisplay (EncoderHandler FA/FB, ButtonHandler UIBL)", true,
         [](radio::RadioManager &rm, int) { rm.sendToDisplay("FA00014150000;"); }},
        {"sendToSource(Display) (TX watchdog RX;)", true,
         [](radio::RadioManager &rm, int) { rm.sendToSource(CommandSource::Display, "RX;"); }},
        {"refreshDisplayFrequencies (UIXD)", true,
         [](radio::RadioManager &rm, int) { rm.refreshDisplayFrequencies(); }},
        {"updatePowerState UIBL", true,
         [](radio::RadioManager &rm, int) {
             rm.updatePowerState(false);
             rm.updatePowerState(true);
         }},
        {"signalUserActivity UIPS", true,
         [](radio::RadioManager &rm, int) {
             rm.getState().lastUipsSendTime.store(0);
             rm.signalUserActivity();
         }},
        {"UI popup frames", true,
         [](radio::RadioManager &rm, int) {
             rm.enterUIMode(radio::UIControl::CarrierLevel, 5, 0, 20, 1);
             rm.adjustUIValue(1);
             rm.exitUIMode(false);
         }},
        {"display CATHandler reply channel", true,
         [](radio::RadioManager &rm, int) { rm.displayChannel().sendMessage("ID023;"); }},
        {"UICommandHandler reply (UIXD;)", true,
         [](radio::RadioManager &rm, int) { rm.getLocalCATHandler().parseMessage("UIXD;"); }},
        {"radio answer forwarded to the display", false,
         [](radio::RadioManager &rm, int round) {
             rm.getRemoteCATHandler().parseMessage(round == 0 ? "FA00014150000;" : "FA00014160000;");
         }},
        {"panel SET mirrored to the display", false,
         [](radio::RadioManager &rm, int) { rm.dispatchMessage(rm.getPanelCATHandler(), "AG0100;"); }},
        {"USB SET mirrored to the display", false,
         [](radio::RadioManager &rm, int) { rm.getLocalCATHandler().parseMessage("MD2;"); }},
    };

    void test_uide0_blocks_every_display_write_path() {
        ManagerFixture f;
        auto &display = *f.display;

        // UIDE1: the paths reach the display.
        for (const DisplayPath &path : kDisplayPaths) {
            display.clearSentMessages();
            path.run(*f.rm, 0);
            if (path.writesWhenEnabled) {
                TEST_ASSERT_FALSE_MESSAGE(display.sentMessages.empty(), path.name);
            }
        }

        f.rm->getLocalCATHandler().parseMessage("UIDE0;");
        TEST_ASSERT_FALSE(f.rm->getState().displayCommunicationEnabled.load());
        TEST_ASSERT_EQUAL_STRING("UIDE0;", display.sentMessages.back().c_str());

        // UIDE0: nothing reaches the display.
        for (const DisplayPath &path : kDisplayPaths) {
            display.clearSentMessages();
            path.run(*f.rm, 1);
            TEST_ASSERT_TRUE_MESSAGE(display.sentMessages.empty(), path.name);
        }

        // Only the UIDE answer passes.
        f.rm->getLocalCATHandler().parseMessage("UIDE;");
        TEST_ASSERT_EQUAL(1, display.sentMessages.size());
        TEST_ASSERT_EQUAL_STRING("UIDE0;", display.sentMessages.back().c_str());

        f.rm->getLocalCATHandler().parseMessage("UIDE1;");
        display.clearSentMessages();
        f.rm->sendToDisplay("FB00007100000;");
        TEST_ASSERT_EQUAL(1, display.sentMessages.size());
    }
} // namespace

extern "C" void run_display_sink_tests(void) {
    RUN_TEST(test_display_sink_gates_on_uide0);
    RUN_TEST(test_display_sink_unattached_writes_nothing);
    RUN_TEST(test_display_sink_gated_frame_rolls_back_dedup);
    RUN_TEST(test_display_sink_user_activity_wakes_then_queries);
    RUN_TEST(test_uide0_blocks_every_display_write_path);
}
