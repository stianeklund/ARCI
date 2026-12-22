/**
 * @file test_extended_menu_values.cpp
 * @brief EX set values: P5 is the setting's zero-based position in the radio's list
 *        (Kenwood PC command reference, TS-590SG EX parameter list).
 */

#include <algorithm>
#include <memory>
#include "unity.h"
#include "test_hooks.h"
#include "../../SerialHandler/mock/include/MockSerialHandler.h"
#include "RadioManager.h"

namespace {
// True when a CAT client's set reaches the radio.
bool forwardedToRadio(const char *frame)
{
    auto radioSerial = std::make_unique<MockSerialHandler>();
    auto usbSerial = std::make_unique<MockSerialHandler>();
    auto rm = std::make_unique<radio::RadioManager>(*radioSerial, *usbSerial);
    rm->getState().powerOn.store(true);
    rm->getState().keepAlive.store(true);

    rm->getLocalCATHandler().parseMessage(frame);

    const auto &sent = radioSerial->sentMessages;
    return std::find(sent.begin(), sent.end(), frame) != sent.end();
}

void test_ex_accepts_radio_values()
{
    constexpr const char *ACCEPTED[] = {
        "EX00200006;",    // display brightness
        "EX005000020;",   // beep volume, top step
        "EX007000020;",   // message playback volume
        "EX008000020;",   // voice guide volume
        "EX01600006;",    // SSB step: 10 kHz
        "EX018000010;",   // AM step: 100 kHz
        "EX02100000;",    // 3 quick memory channels
        "EX02600001;",    // scan resume: CO
        "EX02800000;",    // HI/LO, shown as "1" on the radio
        "EX02900001;",    // WIDTH/SHIFT, shown as "2"
        "EX03500001;",    // speech processor: HARD
        "EX04100003;",    // CW clipping: 6 ms
        "EX042000016;",   // keying weight 4.0
        "EX063000060;",   // repeat duration 60 s
        "EX06400003;",    // split transfer: B
        "EX08500001;",    // DRV connector: ANT
        "EX0990000255;"   // key assignment
    };
    for (const char *frame : ACCEPTED) {
        TEST_ASSERT_TRUE_MESSAGE(forwardedToRadio(frame), frame);
    }
}

void test_ex_rejects_values_outside_the_menu()
{
    constexpr const char *REJECTED[] = {
        "EX00000001;",    // firmware version is read-only
        "EX003000010;",   // 10 back light colors, 0-9
        "EX018000011;",   // AM step stops at 100 kHz, value 10
        "EX02100003;",    // quick memory channels: 0-2
        "EX02800002;",    // the radio's label, not its value
        "EX0050000-0;",   // no sign, not even on zero
        "EX0350000SOFT;", // label text
        "EX03600008;",    // equalizer has 8 settings
        "EX0990000256;"};
    for (const char *frame : REJECTED) {
        TEST_ASSERT_FALSE_MESSAGE(forwardedToRadio(frame), frame);
    }
}

void test_ex_power_on_message_takes_text() { TEST_ASSERT_TRUE(forwardedToRadio("EX0010000HELLO;")); }
} // namespace

extern "C" void run_extended_menu_value_tests(void)
{
    RUN_TEST(test_ex_accepts_radio_values);
    RUN_TEST(test_ex_rejects_values_outside_the_menu);
    RUN_TEST(test_ex_power_on_message_takes_text);
}
