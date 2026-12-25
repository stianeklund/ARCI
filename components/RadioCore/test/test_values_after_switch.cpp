/**
 * @file test_values_after_switch.cpp
 * @brief After an IF filter, band or VFO change, reads reach the radio instead of the other side's cached values.
 */

#include <algorithm>
#include <memory>
#include <string>
#include <string_view>
#include <vector>
#include "unity.h"
#include "test_hooks.h"
#include "esp_timer.h"
#include "../../SerialHandler/mock/include/MockSerialHandler.h"
#include "CATHandler.h"
#include "RadioManager.h"

using radio::CATHandler;
using radio::CommandSource;
using Frames = std::vector<std::string>;

namespace {
// One radio in AI2 (ARCI keeps it there), the display in AI2 and a PC on USB in AI0.
struct SwitchFixture {
    SwitchFixture()
        : radioSerial(std::make_unique<MockSerialHandler>()), usbSerial(std::make_unique<MockSerialHandler>()),
          displaySerial(std::make_unique<MockSerialHandler>()),
          rm(std::make_unique<radio::RadioManager>(*radioSerial, *usbSerial))
    {
        auto &state = rm->getState();
        state.powerOn.store(true);
        state.keepAlive.store(true);
        state.aiMode.store(2);
        rm->setDisplaySerial(displaySerial.get());
        displayHandler = std::make_unique<CATHandler>(rm->getCommandDispatcher(), *rm, *radioSerial,
                                                      rm->displayChannel(), CommandSource::Display);
    }
    ~SwitchFixture() { rm->setDisplaySerial(nullptr); }

    // Every value read from the radio: VFO A, given mode, DATA off, filter A.
    void prime(const int mode)
    {
        fromRadio("FR0;FT0;MD" + std::to_string(mode) + ";DA0;FL1;SH05;SL03;FW0500;IS 0600;");
        clear();
    }

    void clear()
    {
        radioSerial->sentMessages.clear();
        usbSerial->sentMessages.clear();
        displaySerial->sentMessages.clear();
    }

    void fromRadio(const std::string_view frames) { rm->getRemoteCATHandler().parseMessage(frames); }
    void fromDisplay(const std::string_view frames) { displayHandler->parseMessage(frames); }
    void fromUsb(const std::string_view frames) { rm->getLocalCATHandler().parseMessage(frames); }
    void fromPanel(const std::string_view frames) { rm->getPanelCATHandler().parseMessage(frames); }

    // True when the display's read reaches the radio, false when the cache answers it.
    bool readReachesRadio(const std::string &read)
    {
        clear();
        fromDisplay(read);
        const bool asked = radioSerial->sentMessages == Frames{read};
        const bool answered = displaySerial->sentMessages.size() == 1;
        TEST_ASSERT_TRUE_MESSAGE(asked != answered, (read + " is either asked or answered, never both").c_str());
        return asked;
    }

    // A cached value older than every freshness window: answered from the cache, and asked again.
    void expire(const std::string_view command) const
    {
        constexpr uint64_t ONE_MINUTE_US = 60'000'000;
        rm->getState().commandCache.record(command, esp_timer_get_time() - ONE_MINUTE_US);
    }

    void assertUnread(const std::initializer_list<const char *> reads, const char *when)
    {
        for (const char *read : reads) {
            TEST_ASSERT_TRUE_MESSAGE(readReachesRadio(read), (std::string(read) + " after " + when).c_str());
        }
    }

    void assertCached(const std::initializer_list<const char *> reads, const char *when)
    {
        for (const char *read : reads) {
            TEST_ASSERT_FALSE_MESSAGE(readReachesRadio(read), (std::string(read) + " after " + when).c_str());
        }
    }

    std::unique_ptr<MockSerialHandler> radioSerial;
    std::unique_ptr<MockSerialHandler> usbSerial;
    std::unique_ptr<MockSerialHandler> displaySerial;
    std::unique_ptr<radio::RadioManager> rm;
    std::unique_ptr<CATHandler> displayHandler;
};

using Send = void (SwitchFixture::*)(std::string_view);
struct Origin {
    const char *name;
    Send send;
};
constexpr Origin LOCAL_ORIGINS[] = {
    {"the display", &SwitchFixture::fromDisplay},
    {"USB", &SwitchFixture::fromUsb},
    {"the panel", &SwitchFixture::fromPanel},
};
constexpr Origin ALL_ORIGINS[] = {
    {"the display", &SwitchFixture::fromDisplay},
    {"USB", &SwitchFixture::fromUsb},
    {"the panel", &SwitchFixture::fromPanel},
    {"the radio", &SwitchFixture::fromRadio},
};

void assertFrames(const Frames &expected, const Frames &actual, const char *what)
{
    std::string text = what;
    text += ":";
    for (const auto &frame : actual) {
        text += " " + frame;
    }
    TEST_ASSERT_TRUE_MESSAGE(expected == actual, text.c_str());
}

int count(const Frames &frames, const std::string &frame)
{
    return static_cast<int>(std::ranges::count(frames, frame));
}

std::string ifAnswer(const int mode, const int vfo)
{
    // P1 frequency, P2 spaces, P3 offset, P4-P8 RIT/XIT/channel/RX, P9 mode, P10 VFO, P11-P15
    return "IF00014150000      0000000000" + std::to_string(mode) + std::to_string(vfo) + "0000000;";
}

// The frames the display sends for its filter key, per mode group.
void test_display_filter_key_reads_the_new_filter()
{
    struct Case {
        int mode;
        const char *request;
        Frames toRadio;
    };
    const Case cases[] = {
        {1, "FL2;FL;SH;SL;", {"FL2;", "SH;", "SL;"}}, // LSB
        {2, "FL2;FL;SH;SL;", {"FL2;", "SH;", "SL;"}}, // USB
        {4, "FL2;FL;SH;SL;", {"FL2;", "SH;", "SL;"}}, // FM
        {5, "FL2;FL;SH;SL;", {"FL2;", "SH;", "SL;"}}, // AM
        {3, "FL2;FL;FW;IS;", {"FL2;", "FW;", "IS;"}}, // CW
        {7, "FL2;FL;FW;IS;", {"FL2;", "FW;", "IS;"}}, // CW-R
        {6, "FL2;FL;FW;", {"FL2;", "FW;"}},           // FSK
        {9, "FL2;FL;FW;", {"FL2;", "FW;"}},           // FSK-R
    };
    for (const auto &c : cases) {
        SwitchFixture f;
        f.prime(c.mode);
        f.fromDisplay(c.request);
        assertFrames(c.toRadio, f.radioSerial->sentMessages, "to the radio");
        assertFrames({"FL2;"}, f.displaySerial->sentMessages, "to the display before the radio answers");
    }
}

void test_display_gets_one_answer_per_read_after_the_filter_key()
{
    SwitchFixture f;
    f.prime(2); // USB
    f.fromDisplay("FL2;FL;SH;SL;");
    f.fromRadio("SH07;SL01;");
    assertFrames({"FL2;", "SH07;", "SL01;"}, f.displaySerial->sentMessages, "to the display");
    TEST_ASSERT_TRUE_MESSAGE(f.usbSerial->sentMessages.empty(), "an AI0 client that asked nothing gets nothing");
}

void test_filter_change_from_every_source_marks_filter_values_unread()
{
    for (const auto &origin : ALL_ORIGINS) {
        SwitchFixture f;
        f.prime(3); // CW
        (f.*origin.send)("FL2;");
        f.assertUnread({"SH;", "SL;", "FW;", "IS;"}, origin.name);
        f.assertCached({"MD;", "DA;"}, origin.name);
    }
}

// The radio reports its own key as FL, then the values of the new filter. A repeat of
// the same FL (an answer, or the echo of a local set) must not drop them again.
void test_values_reported_after_the_filter_stay_cached()
{
    SwitchFixture f;
    f.prime(2); // USB
    f.fromRadio("FL2;SH07;SL01;FW0300;IS 0700;");
    f.assertCached({"SH;", "SL;", "FW;", "IS;"}, "FL2 from the radio and its values");
    f.fromRadio("FL2;");
    f.assertCached({"SH;", "SL;", "FW;", "IS;"}, "the same FL again");
}

// Within the 200 ms resend guard the second read must still go out: the first
// answer belongs to the other filter.
void test_two_quick_filter_changes_answer_every_read()
{
    SwitchFixture f;
    f.prime(2); // USB
    f.fromDisplay("FL2;SH;");
    f.fromRadio("SH07;");
    f.fromDisplay("FL1;SH;");
    f.fromRadio("SH05;");
    assertFrames({"FL2;", "SH;", "FL1;", "SH;"}, f.radioSerial->sentMessages, "to the radio");
    assertFrames({"SH07;", "SH05;"}, f.displaySerial->sentMessages, "to the display");
}

// The answer to a read sent before the change arrives after it.
void test_late_answer_of_the_old_filter_is_replaced_by_the_new_one()
{
    SwitchFixture f;
    f.prime(2); // USB
    f.rm->getState().commandCache.invalidate("SH");
    f.fromDisplay("SH;FL2;SH;");
    f.fromRadio("SH05;SH07;");
    assertFrames({"SH;", "FL2;", "SH;"}, f.radioSerial->sentMessages, "to the radio");
    assertFrames({"SH05;", "SH07;"}, f.displaySerial->sentMessages, "to the display");
    TEST_ASSERT_EQUAL(7, f.rm->getState().rx.receiveHighCut.load());
}

// An expired value is answered from the cache and refreshed. That refresh is still open at the
// switch, and its answer counts as given; the read after the switch still needs its own.
void test_read_after_the_switch_is_answered_while_a_refresh_is_open()
{
    SwitchFixture f;
    f.prime(2); // USB
    f.expire("SH");
    f.fromDisplay("SH;FL2;SH;");
    assertFrames({"SH;", "FL2;", "SH;"}, f.radioSerial->sentMessages, "to the radio");
    f.fromRadio("SH05;SH07;");
    assertFrames({"SH05;", "SH05;", "SH07;"}, f.displaySerial->sentMessages, "to the display");

    f.prime(2);
    f.expire("DA");
    f.fromDisplay("DA;BU02;DA;");
    f.fromRadio("DA1;"); // the refresh got no answer
    assertFrames({"DA0;", "DA1;"}, f.displaySerial->sentMessages, "to the display after a lost refresh");

    f.prime(2);
    f.expire("IS");
    f.fromUsb("IS;MD3;IS;"); // the radio refuses the first IS; in USB mode
    f.fromRadio("IS 0700;");
    assertFrames({"IS 0600;", "IS 0700;"}, f.usbSerial->sentMessages, "to an AI0 client after a refused refresh");
}

void test_if_shift_is_unread_after_a_mode_change()
{
    SwitchFixture f;
    f.prime(3); // CW
    f.fromRadio("MD2;MD3;");
    f.assertUnread({"IS;"}, "a visit to USB");
}

void test_display_band_key_reads_the_new_band()
{
    for (const char *vfo : {"FA;", "FB;"}) {
        SwitchFixture f;
        f.prime(2); // USB
        f.fromDisplay(std::string("BU02;MD;DA;") + vfo);
        assertFrames({"BU02;", "MD;", "DA;", vfo}, f.radioSerial->sentMessages, "to the radio");
        TEST_ASSERT_TRUE_MESSAGE(f.displaySerial->sentMessages.empty(), "no value of the old band is answered");
        f.fromRadio("MD2;DA1;");
        assertFrames({"MD2;", "DA1;"}, f.displaySerial->sentMessages, "to the display");
    }
}

// BU with the band in use steps to another stored place, so the same number counts too.
void test_band_change_from_every_source_marks_the_band_memory_unread()
{
    for (const auto &origin : LOCAL_ORIGINS) {
        for (const char *command : {"BU02;", "BD02;"}) {
            SwitchFixture f;
            f.rm->getState().vfo.bandNumber.store(2);
            f.prime(3); // CW
            (f.*origin.send)(command);
            assertFrames({command}, f.radioSerial->sentMessages, "the band change alone asks nothing");
            f.assertUnread({"MD;", "DA;", "FL;", "SH;", "SL;", "FW;", "IS;"}, origin.name);
        }
    }
}

void test_vfo_change_from_every_source_marks_the_band_memory_unread()
{
    for (const auto &origin : ALL_ORIGINS) {
        SwitchFixture f;
        f.prime(3); // CW
        (f.*origin.send)("FR1;");
        f.assertUnread({"MD;", "DA;", "FL;", "SH;", "SL;", "FW;", "IS;"}, origin.name);
    }
}

// IF; is answered from state, so it would carry the mode of the old band or VFO.
void test_if_is_unread_after_a_band_or_vfo_change()
{
    for (const char *command : {"BU02;", "BD02;", "FR1;"}) {
        SwitchFixture f;
        f.prime(2); // USB
        f.fromRadio(ifAnswer(2, 0));
        f.assertCached({"IF;"}, "an IF answer");
        f.fromDisplay(command);
        f.assertUnread({"IF;"}, command);
    }
}

void test_values_reported_after_the_vfo_stay_cached()
{
    SwitchFixture f;
    f.prime(2); // USB
    f.fromRadio("FR1;MD2;DA1;FL1;SH07;SL01;");
    f.assertCached({"MD;", "DA;", "FL;", "SH;", "SL;"}, "FR1 from the radio and its values");
    f.fromRadio("FR1;");
    f.fromDisplay("FR1;");
    f.assertCached({"MD;", "DA;", "FL;", "SH;", "SL;"}, "the same FR again");
}

// IF carries the VFO and its mode, but not DATA or the filter.
void test_if_answer_with_the_other_vfo_keeps_its_own_mode()
{
    SwitchFixture f;
    f.prime(2);            // USB
    f.fromRadio("AC000;"); // the saved tuner setting of the band is already in force
    f.fromRadio(ifAnswer(2, 1));
    TEST_ASSERT_TRUE_MESSAGE(f.radioSerial->sentMessages.empty(), "IF alone asks nothing");
    TEST_ASSERT_EQUAL(1, f.rm->getRxVfo());
    f.assertCached({"IF;", "MD;"}, "IF with VFO B");
    f.assertUnread({"DA;", "FL;", "SH;", "SL;"}, "IF with VFO B");

    f.fromRadio("DA1;FL1;SH07;SL01;");
    f.fromRadio(ifAnswer(2, 1));
    f.assertCached({"MD;", "DA;", "FL;", "SH;", "SL;"}, "a repeated IF");
}

// The new band can be on the other filter while ARCI still holds the old band's number.
void test_filter_key_with_the_old_bands_filter_marks_values_unread()
{
    SwitchFixture f;
    f.prime(2); // USB, filter A
    f.fromDisplay("BU02;SH;");
    f.fromRadio("SH07;");
    f.fromDisplay("FL1;");
    f.assertUnread({"SH;"}, "FL1 in the new band");
}

// The display leaves a memory channel for a band key.
void test_display_band_key_from_a_memory_channel()
{
    SwitchFixture f;
    f.prime(2); // USB
    f.fromRadio("FR2;");
    f.fromRadio("MD2;DA0;");
    f.clear();
    f.fromDisplay("FR0;BU04;FR;FT;MD;DA;FA;");
    assertFrames({"FR0;", "BU04;", "MD;", "DA;", "FA;"}, f.radioSerial->sentMessages, "to the radio");
    assertFrames({"FR0;", "FT0;"}, f.displaySerial->sentMessages, "to the display");
}

// The radio reports DATA by itself and also answers the read: an AI0 client that asked
// gets one of the two. A second client's read inside the resend guard shares the question.
void test_each_client_gets_one_answer_after_a_band_change()
{
    SwitchFixture f;
    f.prime(2); // USB
    f.fromUsb("BU02;DA;");
    f.fromRadio("DA1;DA1;");
    TEST_ASSERT_EQUAL(1, count(f.usbSerial->sentMessages, "DA1;"));
    TEST_ASSERT_EQUAL(0, count(f.usbSerial->sentMessages, "DA0;"));

    f.prime(2);
    f.fromUsb("BU03;DA;");
    f.fromDisplay("DA;");
    f.fromRadio("DA1;");
    TEST_ASSERT_EQUAL(1, count(f.radioSerial->sentMessages, "DA;"));
    TEST_ASSERT_EQUAL(1, count(f.usbSerial->sentMessages, "DA1;"));
    TEST_ASSERT_EQUAL(1, count(f.displaySerial->sentMessages, "DA1;"));
}

// On air the cache answers what it knows. A change adds no question of its own, and
// each forgotten value costs one read, sent when a client asks for it.
void test_change_on_air_asks_only_for_forgotten_values()
{
    SwitchFixture f;
    f.prime(3); // CW
    f.rm->getState().transmitOwnership.onRadioReportedTx(esp_timer_get_time());

    f.fromDisplay("FW;IS;MD;DA;");
    TEST_ASSERT_TRUE(f.radioSerial->sentMessages.empty());

    f.fromDisplay("FL2;");
    assertFrames({"FL2;"}, f.radioSerial->sentMessages, "the filter change alone asks nothing");
    f.assertCached({"FL;", "MD;", "DA;"}, "FL2 on air");
    f.assertUnread({"FW;"}, "FL2 on air");
    f.fromRadio("FW0300;");
    f.assertCached({"FW;"}, "its answer on air");
}

// After PS0 no change reaches the radio, and an unread value would get no answer at all.
void test_change_after_power_off_keeps_the_values()
{
    SwitchFixture f;
    f.prime(3); // CW
    f.rm->getState().powerOffRequestTime.store(esp_timer_get_time());
    f.fromUsb("FL2;BU02;FR1;");
    f.clear();
    f.fromUsb("MD;DA;FW;");
    assertFrames({"MD3;", "DA0;", "FW0500;"}, f.usbSerial->sentMessages, "to USB");
    TEST_ASSERT_TRUE_MESSAGE(f.radioSerial->sentMessages.empty(), "nothing goes to the radio");
}
} // namespace

extern "C" void run_values_after_switch_tests(void)
{
    RUN_TEST(test_display_filter_key_reads_the_new_filter);
    RUN_TEST(test_display_gets_one_answer_per_read_after_the_filter_key);
    RUN_TEST(test_filter_change_from_every_source_marks_filter_values_unread);
    RUN_TEST(test_values_reported_after_the_filter_stay_cached);
    RUN_TEST(test_two_quick_filter_changes_answer_every_read);
    RUN_TEST(test_late_answer_of_the_old_filter_is_replaced_by_the_new_one);
    RUN_TEST(test_read_after_the_switch_is_answered_while_a_refresh_is_open);
    RUN_TEST(test_if_shift_is_unread_after_a_mode_change);
    RUN_TEST(test_display_band_key_reads_the_new_band);
    RUN_TEST(test_band_change_from_every_source_marks_the_band_memory_unread);
    RUN_TEST(test_vfo_change_from_every_source_marks_the_band_memory_unread);
    RUN_TEST(test_if_is_unread_after_a_band_or_vfo_change);
    RUN_TEST(test_values_reported_after_the_vfo_stay_cached);
    RUN_TEST(test_if_answer_with_the_other_vfo_keeps_its_own_mode);
    RUN_TEST(test_filter_key_with_the_old_bands_filter_marks_values_unread);
    RUN_TEST(test_display_band_key_from_a_memory_channel);
    RUN_TEST(test_each_client_gets_one_answer_after_a_band_change);
    RUN_TEST(test_change_on_air_asks_only_for_forgotten_values);
    RUN_TEST(test_change_after_power_off_keeps_the_values);
}
