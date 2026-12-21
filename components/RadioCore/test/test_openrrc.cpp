/**
 * @file test_openrrc.cpp
 * @brief OpenRrc (OpenRRC server extensions; the RRM temporary RTP mute) on its own, and its wiring in
 *        RadioManager: reply routing, power and connection lifecycle, the dispatch lock.
 *
 * Unit-test builds never start the radio-TX drainer, so every frame is written inline
 * and is visible in the mock serial at once.
 */

#include <algorithm>
#include <memory>
#include <string>
#include "unity.h"
#include "test_hooks.h"
#include "../../SerialHandler/mock/include/MockSerialHandler.h"
#include "OpenRrc.h"
#include "RadioManager.h"
#include "RadioState.h"
#include "RadioTxScheduler.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

using radio::OpenRrc;
using MuteStatus = radio::OpenRrc::MuteStatus;

namespace {
constexpr uint64_t SEC = 1'000'000;
// Arbitrary fixed clock; the class takes time as a parameter.
constexpr uint64_t T0 = 100 * SEC;

static_assert(OpenRrc::parseMuteReply("RRM10;") == MuteStatus{true, false});
static_assert(OpenRrc::parseMuteReply("RRM01;") == MuteStatus{false, true});
static_assert(!OpenRrc::parseMuteReply("RRM;"));
static_assert(!OpenRrc::parseMuteReply("RRM1;"));
static_assert(!OpenRrc::parseMuteReply("RRM21;"));
static_assert(!OpenRrc::parseMuteReply("RRM021;"));
static_assert(!OpenRrc::parseMuteReply("RRM11"));
static_assert(OpenRrc::isOpenRrcFrame("RRM;") && !OpenRrc::isOpenRrcFrame("RM1;"));

size_t countFrames(const MockSerialHandler &serial, const char *frame)
{
    return static_cast<size_t>(std::count(serial.sentMessages.begin(), serial.sentMessages.end(), std::string(frame)));
}

size_t countRrmFrames(const MockSerialHandler &serial)
{
    return static_cast<size_t>(std::count_if(serial.sentMessages.begin(), serial.sentMessages.end(),
                                             [](const std::string &frame) { return frame.starts_with("RRM"); }));
}

// Heap: RadioState is large and cache-line aligned. Powered on, connected, opted in.
struct MuteFixture {
    MuteFixture()
        : state(std::make_unique<radio::RadioState>()),
          radioTx(std::make_unique<radio::RadioTxScheduler>(serial, *state)),
          mute(std::make_unique<OpenRrc>(*state, *radioTx))
    {
        state->powerOn.store(true);
        state->radioConnected.store(true);
        mute->setEnabled(true);
    }

    size_t sent(const char *frame) const { return countFrames(serial, frame); }
    size_t rrmSent() const { return countRrmFrames(serial); }

    MockSerialHandler serial;
    std::unique_ptr<radio::RadioState> state;
    std::unique_ptr<radio::RadioTxScheduler> radioTx;
    std::unique_ptr<OpenRrc> mute; // the unit under test
};

void test_openrrc_opt_in_off_sends_nothing()
{
    MuteFixture f;
    f.mute->setEnabled(false);

    TEST_ASSERT_FALSE(f.mute->requestMute(true, T0));
    TEST_ASSERT_FALSE(f.mute->requestMute(false, T0));
    TEST_ASSERT_TRUE(f.mute->releaseMuteAfterAdjust(true, T0)); // nothing due
    f.mute->onRadioPowerOn(T0);
    f.mute->service(T0 + 10 * SEC);
    TEST_ASSERT_EQUAL(0, f.rrmSent());
    TEST_ASSERT_FALSE(f.mute->muteStatus().has_value());
}

void test_openrrc_set_clear_sends_absolute_frames()
{
    MuteFixture f;

    TEST_ASSERT_TRUE(f.mute->requestMute(true, T0));
    TEST_ASSERT_EQUAL_STRING("RRM1;", f.serial.sentMessages.back().c_str());
    TEST_ASSERT_FALSE(f.mute->muteStatus().has_value()); // unknown until answered
    f.mute->onFrame("RRM11;", T0);
    TEST_ASSERT_TRUE(f.mute->muteStatus() == (MuteStatus{true, true}));

    // A repeated set is the same absolute frame, never a toggle.
    TEST_ASSERT_TRUE(f.mute->requestMute(true, T0));
    TEST_ASSERT_EQUAL(2, f.sent("RRM1;"));
    f.mute->onFrame("RRM11;", T0);

    TEST_ASSERT_TRUE(f.mute->requestMute(false, T0));
    TEST_ASSERT_EQUAL_STRING("RRM0;", f.serial.sentMessages.back().c_str());
    TEST_ASSERT_FALSE(f.mute->muteStatus().has_value());
    f.mute->onFrame("RRM00;", T0);
    TEST_ASSERT_TRUE(f.mute->muteStatus() == (MuteStatus{false, false}));
}

void test_openrrc_only_solicited_matching_reply_updates_status()
{
    MuteFixture f;

    // Unsolicited: nothing was requested.
    f.mute->onFrame("RRM11;", T0);
    TEST_ASSERT_FALSE(f.mute->muteStatus().has_value());

    // Mismatched: a clear was requested, the reply says override on.
    TEST_ASSERT_TRUE(f.mute->requestMute(false, T0));
    f.mute->onFrame("RRM11;", T0);
    TEST_ASSERT_FALSE(f.mute->muteStatus().has_value());
    // Malformed frames are ignored too.
    f.mute->onFrame("RRM2;", T0);
    f.mute->onFrame("RRM021;", T0);
    TEST_ASSERT_FALSE(f.mute->muteStatus().has_value());
    // The matching reply is accepted once.
    f.mute->onFrame("RRM01;", T0);
    TEST_ASSERT_TRUE(f.mute->muteStatus() == (MuteStatus{false, true}));
    f.mute->onFrame("RRM00;", T0); // duplicate: request already consumed
    TEST_ASSERT_TRUE(f.mute->muteStatus() == (MuteStatus{false, true}));

    // Stale: the reply arrives after the window.
    TEST_ASSERT_TRUE(f.mute->requestMute(true, T0));
    f.mute->onFrame("RRM11;", T0 + OpenRrc::REPLY_WINDOW_US + 1);
    TEST_ASSERT_FALSE(f.mute->muteStatus().has_value());

    // A reply while disconnected is ignored.
    TEST_ASSERT_TRUE(f.mute->requestMute(true, T0));
    f.state->radioConnected.store(false);
    f.mute->onFrame("RRM11;", T0);
    TEST_ASSERT_FALSE(f.mute->muteStatus().has_value());
}

void test_openrrc_gates_block_requests()
{
    MuteFixture f;

    f.state->radioConnected.store(false);
    TEST_ASSERT_FALSE(f.mute->requestMute(true, T0));
    f.state->radioConnected.store(true);

    f.state->powerOffRequestTime.store(1);
    TEST_ASSERT_FALSE(f.mute->requestMute(true, T0));
    f.state->powerOffRequestTime.store(0);

    f.state->powerOn.store(false);
    TEST_ASSERT_FALSE(f.mute->requestMute(false, T0));
    TEST_ASSERT_EQUAL(0, f.rrmSent());

    // Open again: the same call goes out.
    f.state->powerOn.store(true);
    TEST_ASSERT_TRUE(f.mute->requestMute(true, T0));
    TEST_ASSERT_EQUAL(1, f.rrmSent());
}

void test_openrrc_power_on_query_retries_then_gives_up()
{
    MuteFixture f;

    f.mute->onRadioPowerOn(T0);
    TEST_ASSERT_EQUAL(1, f.sent("RRM;"));
    f.mute->service(T0 + 1 * SEC); // still waiting
    TEST_ASSERT_EQUAL(1, f.sent("RRM;"));
    f.mute->service(T0 + 2 * SEC); // attempt 2
    TEST_ASSERT_EQUAL(2, f.sent("RRM;"));
    f.mute->service(T0 + 3 * SEC);
    TEST_ASSERT_EQUAL(2, f.sent("RRM;"));
    f.mute->service(T0 + 4 * SEC); // attempt 3
    TEST_ASSERT_EQUAL(3, f.sent("RRM;"));
    f.mute->service(T0 + 5 * SEC);
    f.mute->service(T0 + 6 * SEC); // gives up
    f.mute->service(T0 + 20 * SEC);
    TEST_ASSERT_EQUAL(OpenRrc::POWER_ON_QUERY_ATTEMPTS, f.sent("RRM;")); // never a fourth
    TEST_ASSERT_FALSE(f.mute->muteStatus().has_value());
    // A reply after giving up is unsolicited.
    f.mute->onFrame("RRM00;", T0 + 6 * SEC);
    TEST_ASSERT_FALSE(f.mute->muteStatus().has_value());
}

void test_openrrc_power_on_query_stops_on_reply_and_link_loss()
{
    MuteFixture f;

    f.mute->onRadioPowerOn(T0);
    f.mute->onFrame("RRM01;", T0 + SEC / 2);
    TEST_ASSERT_TRUE(f.mute->muteStatus() == (MuteStatus{false, true}));
    f.mute->service(T0 + 3 * SEC);
    TEST_ASSERT_EQUAL(1, f.sent("RRM;"));
    TEST_ASSERT_TRUE(f.mute->muteStatus().has_value()); // stays known, no expiry

    // Power-off during retries stops them and forgets everything.
    f.mute->reset();
    f.mute->onRadioPowerOn(T0);
    f.state->powerOn.store(false);
    f.mute->service(T0 + 3 * SEC);
    f.state->powerOn.store(true);
    f.mute->service(T0 + 6 * SEC);
    TEST_ASSERT_EQUAL(2, f.sent("RRM;"));
}

void test_openrrc_mute_request_supersedes_power_on_query()
{
    MuteFixture f;

    f.mute->onRadioPowerOn(T0);
    f.mute->service(T0 + OpenRrc::POWER_ON_RETRY_US);
    TEST_ASSERT_EQUAL(2, f.sent("RRM;"));
    const uint64_t setUs = T0 + OpenRrc::POWER_ON_RETRY_US + 1;
    TEST_ASSERT_TRUE(f.mute->requestMute(true, setUs));
    f.mute->service(T0 + 20 * SEC);
    TEST_ASSERT_EQUAL(2, f.sent("RRM;"));

    // The outstanding request is the set: a clear-shaped reply does not match it.
    f.mute->onFrame("RRM00;", setUs);
    TEST_ASSERT_FALSE(f.mute->muteStatus().has_value());
    f.mute->onFrame("RRM11;", setUs);
    TEST_ASSERT_TRUE(f.mute->muteStatus() == (MuteStatus{true, true}));
}

void test_openrrc_release_after_adjust()
{
    MuteFixture f;

    // Unknown status counts as possibly on: clear it.
    TEST_ASSERT_TRUE(f.mute->releaseMuteAfterAdjust(false, T0));
    TEST_ASSERT_EQUAL(1, f.sent("RRM0;"));
    // A clear already awaiting its reply is not repeated.
    TEST_ASSERT_TRUE(f.mute->releaseMuteAfterAdjust(false, T0 + SEC));
    TEST_ASSERT_EQUAL(1, f.sent("RRM0;"));
    // An expired clear proves nothing: send again.
    TEST_ASSERT_TRUE(f.mute->releaseMuteAfterAdjust(false, T0 + OpenRrc::REPLY_WINDOW_US + 1));
    TEST_ASSERT_EQUAL(2, f.sent("RRM0;"));
    const uint64_t t1 = T0 + OpenRrc::REPLY_WINDOW_US + 1;

    // Override confirmed off: nothing to do, even with effective audio-off set.
    f.mute->onFrame("RRM01;", t1);
    TEST_ASSERT_TRUE(f.mute->releaseMuteAfterAdjust(false, t1));
    TEST_ASSERT_EQUAL(2, f.sent("RRM0;"));
    // The panel latch was set: clear regardless of the last readback.
    TEST_ASSERT_TRUE(f.mute->releaseMuteAfterAdjust(true, t1));
    TEST_ASSERT_EQUAL(3, f.sent("RRM0;"));

    // A set still in flight is followed by an explicit clear.
    TEST_ASSERT_TRUE(f.mute->requestMute(true, t1));
    TEST_ASSERT_TRUE(f.mute->releaseMuteAfterAdjust(false, t1));
    TEST_ASSERT_EQUAL(4, f.sent("RRM0;"));

    // Override confirmed on (another controller, an ARCI restart): clear it.
    f.mute->onFrame("RRM00;", t1);
    TEST_ASSERT_TRUE(f.mute->requestMute(true, t1));
    f.mute->onFrame("RRM11;", t1);
    TEST_ASSERT_TRUE(f.mute->releaseMuteAfterAdjust(false, t1));
    TEST_ASSERT_EQUAL(5, f.sent("RRM0;"));

    // Due but blocked by a gate: reported.
    f.mute->reset();
    f.state->powerOffRequestTime.store(1);
    TEST_ASSERT_FALSE(f.mute->releaseMuteAfterAdjust(false, t1));
}

// --- Wiring in RadioManager ---

class MuteTestRadioManager : public radio::RadioManager {
public:
    MuteTestRadioManager(MockSerialHandler &radioSerial, MockSerialHandler &usbSerial)
        : RadioManager(radioSerial, usbSerial)
    {}

    using RadioManager::openRrc;
};

// Heap: RadioManager is large. Powered on, connected, opted in.
struct ManagerFixture {
    ManagerFixture()
        : radioSerial(std::make_unique<MockSerialHandler>()), usbSerial(std::make_unique<MockSerialHandler>()),
          rm(std::make_unique<MuteTestRadioManager>(*radioSerial, *usbSerial))
    {
        rm->getState().powerOn.store(true);
        rm->getState().keepAlive.store(true);
        rm->setRadioConnected(true);
        rm->openRrc().setEnabled(true);
    }

    OpenRrc &openRrc() const { return rm->openRrc(); }
    size_t sent(const char *frame) const { return countFrames(*radioSerial, frame); }

    std::unique_ptr<MockSerialHandler> radioSerial;
    std::unique_ptr<MockSerialHandler> usbSerial;
    std::unique_ptr<MuteTestRadioManager> rm;
};

void test_openrrc_radio_reply_is_consumed_not_forwarded()
{
    ManagerFixture f;
    f.rm->getState().catPorts[radio::CatPort::UsbCdc0].aiMode.store(radio::AiMode::On);

    f.rm->requestOpenRrcMute(true);
    TEST_ASSERT_EQUAL(1, f.sent("RRM1;"));
    f.rm->getRemoteCATHandler().parseMessage("RRM11;");
    TEST_ASSERT_TRUE(f.openRrc().muteStatus() == (MuteStatus{true, true}));
    // Malformed and unsolicited RRM frames are swallowed as well.
    f.rm->getRemoteCATHandler().parseMessage("RRM2;");
    f.rm->forwardUnhandledRadioFrame("RRM11;");
    TEST_ASSERT_EQUAL(0, countRrmFrames(*f.usbSerial));
}

void test_openrrc_rrm_from_local_source_is_refused()
{
    ManagerFixture f;

    f.rm->getLocalCATHandler().parseMessage("RRM1;");
    f.rm->getPanelCATHandler().parseMessage("RRM0;");
    f.rm->getLocalCATHandler().parseMessage("RRM;");
    // Never forwarded to the radio; the sender gets ?;
    TEST_ASSERT_EQUAL(0, countRrmFrames(*f.radioSerial));
    TEST_ASSERT_FALSE(f.usbSerial->sentMessages.empty());
    TEST_ASSERT_EQUAL_STRING("?;", f.usbSerial->sentMessages.back().c_str());
    TEST_ASSERT_FALSE(f.openRrc().muteStatus().has_value());
}

void test_openrrc_status_cleared_on_power_off_and_disconnect()
{
    ManagerFixture f;
    auto &remote = f.rm->getRemoteCATHandler();

    f.rm->requestOpenRrcMute(true);
    remote.parseMessage("RRM11;");
    TEST_ASSERT_TRUE(f.openRrc().muteStatus().has_value());
    f.rm->setRadioConnected(false);
    TEST_ASSERT_FALSE(f.openRrc().muteStatus().has_value());

    f.rm->setRadioConnected(true);
    f.rm->requestOpenRrcMute(false);
    remote.parseMessage("RRM00;");
    TEST_ASSERT_TRUE(f.openRrc().muteStatus().has_value());
    f.rm->updatePowerState(false);
    TEST_ASSERT_FALSE(f.openRrc().muteStatus().has_value());
}

// The query starts when the radio confirms PS1, the same moment as the boot sync.
// After a user PS0 / PS1 the first query must go out: the local PS1 has cleared the
// power-off request by the time the radio answers.
void test_openrrc_query_on_radio_power_on()
{
    ManagerFixture f;
    auto &state = f.rm->getState();
    state.powerOn.store(false);
    state.keepAlive.store(false);

    f.rm->getRemoteCATHandler().parseMessage("PS1;");
    TEST_ASSERT_EQUAL(1, f.sent("RRM;"));
    f.rm->getRemoteCATHandler().parseMessage("PS1;"); // a repeat is no power-on
    TEST_ASSERT_EQUAL(1, f.sent("RRM;"));

    f.rm->getLocalCATHandler().parseMessage("PS0;");
    f.rm->getLocalCATHandler().parseMessage("PS1;");
    TEST_ASSERT_EQUAL(1, f.sent("RRM;")); // the local set waits for the radio
    f.rm->getRemoteCATHandler().parseMessage("PS1;");
    TEST_ASSERT_EQUAL(2, f.sent("RRM;"));
}

struct RetryTaskContext {
    radio::RadioManager *manager;
    uint64_t nowUs;
    SemaphoreHandle_t started;
    SemaphoreHandle_t finished;
};

void retryTask(void *argument)
{
    auto *context = static_cast<RetryTaskContext *>(argument);
    xSemaphoreGive(context->started);
    context->manager->serviceOpenRrc(context->nowUs);
    xSemaphoreGive(context->finished);
    vTaskDelete(nullptr);
}

// A retry tick on another task waits for the panel's critical section; the panel's
// set then supersedes the query, so the retry sends nothing.
void test_openrrc_retry_serializes_with_panel_request()
{
    ManagerFixture f;
    {
        const auto lock = f.rm->lockDispatch();
        f.openRrc().onRadioPowerOn(esp_timer_get_time());
    }
    RetryTaskContext context{f.rm.get(), esp_timer_get_time() + OpenRrc::POWER_ON_RETRY_US,
                             xSemaphoreCreateBinary(), xSemaphoreCreateBinary()};
    TEST_ASSERT_NOT_NULL(context.started);
    TEST_ASSERT_NOT_NULL(context.finished);
    BaseType_t created = pdFAIL;
    bool workerStarted = false;
    bool finishedEarly = false;
    TaskHandle_t worker = nullptr;
    {
        const auto lock = f.rm->lockDispatch();
        TEST_ASSERT_TRUE(lock.owns_lock());
        created = xTaskCreate(retryTask, "rrm_retry_test", 4096, &context, 5, &worker);
        if (created == pdPASS) {
            workerStarted = xSemaphoreTake(context.started, pdMS_TO_TICKS(500)) == pdTRUE;
        }
        if (workerStarted) {
            finishedEarly = xSemaphoreTake(context.finished, pdMS_TO_TICKS(50)) == pdTRUE;
            // Recursive acquisition models the real panel callback.
            f.rm->requestOpenRrcMute(true);
        }
    }
    const bool finished =
        created == pdPASS && (finishedEarly || xSemaphoreTake(context.finished, pdMS_TO_TICKS(4000)) == pdTRUE);
    if (created == pdPASS && !finished) vTaskDelete(worker);
    vSemaphoreDelete(context.started);
    vSemaphoreDelete(context.finished);
    TEST_ASSERT_EQUAL(pdPASS, created);
    TEST_ASSERT_TRUE(workerStarted);
    TEST_ASSERT_FALSE(finishedEarly);
    TEST_ASSERT_TRUE(finished);
    TEST_ASSERT_EQUAL(1, f.sent("RRM;"));
    TEST_ASSERT_EQUAL(1, f.sent("RRM1;"));
    // The outstanding request is still the set.
    f.rm->getRemoteCATHandler().parseMessage("RRM11;");
    TEST_ASSERT_TRUE(f.openRrc().muteStatus() == (MuteStatus{true, true}));
}
} // namespace

extern "C" void run_openrrc_tests(void)
{
    RUN_TEST(test_openrrc_opt_in_off_sends_nothing);
    RUN_TEST(test_openrrc_set_clear_sends_absolute_frames);
    RUN_TEST(test_openrrc_only_solicited_matching_reply_updates_status);
    RUN_TEST(test_openrrc_gates_block_requests);
    RUN_TEST(test_openrrc_power_on_query_retries_then_gives_up);
    RUN_TEST(test_openrrc_power_on_query_stops_on_reply_and_link_loss);
    RUN_TEST(test_openrrc_mute_request_supersedes_power_on_query);
    RUN_TEST(test_openrrc_release_after_adjust);
    RUN_TEST(test_openrrc_radio_reply_is_consumed_not_forwarded);
    RUN_TEST(test_openrrc_rrm_from_local_source_is_refused);
    RUN_TEST(test_openrrc_status_cleared_on_power_off_and_disconnect);
    RUN_TEST(test_openrrc_query_on_radio_power_on);
    RUN_TEST(test_openrrc_retry_serializes_with_panel_request);
}
