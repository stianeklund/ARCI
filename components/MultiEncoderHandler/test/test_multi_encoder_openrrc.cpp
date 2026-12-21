/**
 * @file test_multi_encoder_openrrc.cpp
 * @brief The AF gain encoder drives the OpenRRC temporary RTP mute: the push button
 *        sends the absolute target of its latch, an accepted rotation releases it.
 *
 * Drives the real default callbacks (configureDefaultCallbacks). Unit-test builds never
 * start the radio-TX drainer, so frames reach the mock serial inline.
 */

#include <algorithm>
#include <memory>
#include <string>
#include "unity.h"
#include "test_hooks.h"
#include "../../SerialHandler/mock/include/MockSerialHandler.h"
#include "MultiEncoderHandler.h"
#include "OpenRrc.h"
#include "RadioManager.h"
#include "esp_timer.h"

class MultiEncoderHandlerTestAccess {
public:
    static void pressAf(MultiEncoderHandler &handler)
    {
        handler.m_switchCallback(MultiEncoderHandler::EncoderId::AF_GAIN, true);
    }
    static void rotateAf(MultiEncoderHandler &handler, const int32_t delta)
    {
        // An accepted detent without waiting out the physical switch guard.
        handler.m_afGainSwitchPressTime.store(0);
        handler.m_encoderCallback(MultiEncoderHandler::EncoderId::AF_GAIN, delta);
    }
};

namespace {
using MuteStatus = radio::OpenRrc::MuteStatus;

class EncoderTestRadioManager : public radio::RadioManager {
public:
    EncoderTestRadioManager(MockSerialHandler &radioSerial, MockSerialHandler &usbSerial)
        : RadioManager(radioSerial, usbSerial)
    {}

    using RadioManager::openRrc;
};

// Heap: RadioManager is large. Powered on, connected, AF gain known (123), opted in.
struct EncoderFixture {
    EncoderFixture()
        : radioSerial(std::make_unique<MockSerialHandler>()), usbSerial(std::make_unique<MockSerialHandler>()),
          rm(std::make_unique<EncoderTestRadioManager>(*radioSerial, *usbSerial)),
          encoder(std::make_unique<MultiEncoderHandler>(rm.get()))
    {
        auto &state = rm->getState();
        state.powerOn.store(true);
        state.keepAlive.store(true);
        state.rx.afGain.store(123);
        state.commandCache.record("AG", esp_timer_get_time());
        rm->setRadioConnected(true);
        rm->openRrc().setEnabled(true);
        encoder->configureDefaultCallbacks();
    }

    size_t sent(const char *frame) const
    {
        return static_cast<size_t>(
            std::count(radioSerial->sentMessages.begin(), radioSerial->sentMessages.end(), std::string(frame)));
    }
    size_t rrmSent() const
    {
        return static_cast<size_t>(std::count_if(radioSerial->sentMessages.begin(), radioSerial->sentMessages.end(),
                                                 [](const std::string &frame) { return frame.starts_with("RRM"); }));
    }
    void clearSent() const { radioSerial->sentMessages.clear(); }
    radio::OpenRrc &openRrc() const { return rm->openRrc(); }

    std::unique_ptr<MockSerialHandler> radioSerial;
    std::unique_ptr<MockSerialHandler> usbSerial;
    std::unique_ptr<EncoderTestRadioManager> rm;
    std::unique_ptr<MultiEncoderHandler> encoder;
};

void test_af_switch_opt_in_off_keeps_ag_mute_only()
{
    EncoderFixture f;
    f.openRrc().setEnabled(false);

    MultiEncoderHandlerTestAccess::pressAf(*f.encoder);
    TEST_ASSERT_EQUAL(1, f.sent("AG0000;"));
    MultiEncoderHandlerTestAccess::pressAf(*f.encoder);
    TEST_ASSERT_EQUAL(1, f.sent("AG0123;"));
    TEST_ASSERT_EQUAL(0, f.rrmSent());
}

void test_af_switch_sends_latch_target()
{
    EncoderFixture f;
    auto &remote = f.rm->getRemoteCATHandler();

    MultiEncoderHandlerTestAccess::pressAf(*f.encoder);
    TEST_ASSERT_EQUAL(1, f.sent("AG0000;"));
    TEST_ASSERT_EQUAL(1, f.sent("RRM1;"));

    // The server confirms. The next press follows the button's latch (unmute, RRM0;),
    // not the readback.
    remote.parseMessage("RRM11;");
    TEST_ASSERT_TRUE(f.openRrc().muteStatus() == (MuteStatus{true, true}));
    f.clearSent();
    MultiEncoderHandlerTestAccess::pressAf(*f.encoder);
    TEST_ASSERT_EQUAL(1, f.sent("AG0123;"));
    TEST_ASSERT_EQUAL(1, f.sent("RRM0;"));
    TEST_ASSERT_EQUAL(0, f.sent("RRM1;"));

    // Power-off pending: AG still runs, the RRM request is refused.
    f.rm->getState().powerOffRequestTime.store(1);
    f.clearSent();
    MultiEncoderHandlerTestAccess::pressAf(*f.encoder); // latch: mute
    TEST_ASSERT_EQUAL(0, f.rrmSent());
    f.rm->getState().powerOffRequestTime.store(0);
    MultiEncoderHandlerTestAccess::pressAf(*f.encoder); // latch: unmute
    TEST_ASSERT_EQUAL(1, f.sent("RRM0;"));
}

void test_af_rotation_releases_openrrc_mute()
{
    EncoderFixture f;
    auto &remote = f.rm->getRemoteCATHandler();

    // A set in flight is followed by an explicit clear, sent once.
    MultiEncoderHandlerTestAccess::pressAf(*f.encoder);
    TEST_ASSERT_EQUAL(1, f.sent("RRM1;"));
    f.clearSent();
    MultiEncoderHandlerTestAccess::rotateAf(*f.encoder, 1);
    TEST_ASSERT_EQUAL(1, f.sent("RRM0;"));
    MultiEncoderHandlerTestAccess::rotateAf(*f.encoder, 1);
    TEST_ASSERT_EQUAL(1, f.sent("RRM0;")); // clear already awaiting its reply

    // Override confirmed off: further detents send nothing, even with audio-off set.
    remote.parseMessage("RRM01;");
    TEST_ASSERT_TRUE(f.openRrc().muteStatus() == (MuteStatus{false, true}));
    f.clearSent();
    MultiEncoderHandlerTestAccess::rotateAf(*f.encoder, 1);
    TEST_ASSERT_EQUAL(0, f.rrmSent());

    // The rotation reset the latch: the next press mutes again.
    MultiEncoderHandlerTestAccess::pressAf(*f.encoder);
    TEST_ASSERT_EQUAL(1, f.sent("RRM1;"));

    // Opt-in off: rotation never sends.
    f.openRrc().reset();
    f.openRrc().setEnabled(false);
    f.clearSent();
    MultiEncoderHandlerTestAccess::rotateAf(*f.encoder, 1);
    TEST_ASSERT_EQUAL(0, f.rrmSent());
}
} // namespace

extern "C" void run_multi_encoder_openrrc_tests(void)
{
    RUN_TEST(test_af_switch_opt_in_off_keeps_ag_mute_only);
    RUN_TEST(test_af_switch_sends_latch_target);
    RUN_TEST(test_af_rotation_releases_openrrc_mute);
}
