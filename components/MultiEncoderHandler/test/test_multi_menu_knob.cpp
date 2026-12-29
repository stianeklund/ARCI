/**
 * @file test_multi_menu_knob.cpp
 * @brief The MULTI menu on the SHIFT/WIDTH knob: SHIFT changes the value, WIDTH picks the
 *        item, a push opens and closes. Also SHIFT as the RIT/XIT control, and the
 *        knob in the settings and the strips of the display.
 *
 * Drives the real default callbacks (configureDefaultCallbacks).
 */

#include <algorithm>
#include <memory>
#include <string>
#include "unity.h"
#include "test_hooks.h"
#include "../../SerialHandler/mock/include/MockSerialHandler.h"
#include "CATHandler.h"
#include "MultiEncoderHandler.h"
#include "MultiEncoderHandlerTestAccess.h"
#include "MultiMenu.h"
#include "PanelUiController.h"
#include "RadioManager.h"
#include "esp_timer.h"

using radio::UIControl;
using radio::UIState;
using EncoderId = MultiEncoderHandler::EncoderId;
using Access = MultiEncoderHandlerTestAccess;

namespace {
constexpr int8_t USB_MODE = 2;
constexpr int8_t CW_MODE = 3;
constexpr int8_t FM_MODE = 4;
constexpr int8_t AM_MODE = 5;
constexpr EncoderId SHIFT = EncoderId::EC11E2_ENC1;
constexpr EncoderId WIDTH = EncoderId::EC11E2_ENC2;

// Powered on, with every value the knobs start from already read from the radio.
struct KnobFixture {
    explicit KnobFixture(const int8_t mode)
        : radioSerial(std::make_unique<MockSerialHandler>()), usbSerial(std::make_unique<MockSerialHandler>()),
          display(std::make_unique<MockSerialHandler>()),
          rm(std::make_unique<radio::RadioManager>(*radioSerial, *usbSerial)),
          encoder(std::make_unique<MultiEncoderHandler>(rm.get()))
    {
        auto &state = rm->getState();
        state.powerOn.store(true);
        state.keepAlive.store(true);
        state.vfo.mode.store(mode);
        state.rx.receiveHighCut.store(5);
        state.rx.receiveLowCut.store(5);
        state.rx.dspFilterBandwidth.store(500);
        state.rx.ifShiftValue.store(600);
        state.rx.afGain.store(100);
        state.tx.transmitPower.store(50);
        state.tx.txMonitorLevel.store(7);
        state.cw.keyingSpeed.store(20);
        for (const char *key : {"SH", "SL", "FW", "AG"}) {
            state.commandCache.record(key, esp_timer_get_time());
        }
        rm->getExtendedMenuState().setValue("054", "1"); // Power Fine
        rm->setDisplaySerial(display.get());
        encoder->configureDefaultCallbacks();
    }
    ~KnobFixture() { rm->setDisplaySerial(nullptr); }

    // One click long after the last one.
    void click(const EncoderId id, const int direction) const
    {
        Access::forgetLastMultiClick(*encoder);
        clickAfter(id, direction, 1'000'000);
    }
    // One click sinceLastUs after the last change of the open value.
    void clickAfter(const EncoderId id, const int direction, const int64_t sinceLastUs) const
    {
        if (rm->isUIModeActive()) {
            rm->uiState().lastUpdateTime.store(esp_timer_get_time() - sinceLastUs);
        }
        Access::rotate(*encoder, id, direction);
    }
    void push() const { Access::tapFilterKnob(*encoder); }
    void openAt(const UIControl item) const
    {
        rm->openPopup(item);
        clear();
    }
    void clear() const
    {
        radioSerial->sentMessages.clear();
        display->sentMessages.clear();
    }

    UIControl open() const { return rm->uiState().isActive() ? rm->uiState().getActiveControl() : UIControl::None; }
    void expectOpen(const UIControl control, const char *why) const
    {
        TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(control), static_cast<int>(open()), why);
    }
    int value() const { return rm->uiState().currentValue.load(); }

    static bool contains(const MockSerialHandler &serial, const char *frame)
    {
        const auto &frames = serial.sentMessages;
        return std::find(frames.begin(), frames.end(), std::string(frame)) != frames.end();
    }
    bool sent(const char *frame) const { return contains(*radioSerial, frame); }
    bool shown(const char *frame) const { return contains(*display, frame); }
    bool sentPrefix(const char *prefix) const
    {
        const auto &frames = radioSerial->sentMessages;
        return std::any_of(frames.begin(), frames.end(),
                           [prefix](const std::string &frame) { return frame.starts_with(prefix); });
    }
    void answer(const char *frame) const { rm->getRemoteCATHandler().parseMessage(frame); }

    std::unique_ptr<MockSerialHandler> radioSerial;
    std::unique_ptr<MockSerialHandler> usbSerial;
    std::unique_ptr<MockSerialHandler> display;
    std::unique_ptr<radio::RadioManager> rm;
    std::unique_ptr<MultiEncoderHandler> encoder;
};

// === The menu's items ===

void test_menu_offers_only_what_applies()
{
    KnobFixture f(USB_MODE);
    auto &state = f.rm->getState();
    using radio::multi_menu::step;
    const auto expectItem = [](const UIControl expected, const UIControl actual) {
        TEST_ASSERT_EQUAL(static_cast<int>(expected), static_cast<int>(actual));
    };

    // SSB, everything off: power and TX monitor.
    expectItem(UIControl::CarrierLevel, step(UIControl::Power, 1, state));
    expectItem(UIControl::CarrierLevel, step(UIControl::CarrierLevel, 1, state));
    expectItem(UIControl::Power, step(UIControl::CarrierLevel, -1, state));
    expectItem(UIControl::Power, step(UIControl::Power, -5, state));

    state.rx.noiseReductionMode.store(2);
    state.rx.noiseBlanker.store(1);
    state.rx.notchFilterMode.store(1); // Auto Notch has no level
    state.tx.processor.store(1);
    expectItem(UIControl::Nr2Speed, step(UIControl::CarrierLevel, 1, state));
    expectItem(UIControl::NbLevel, step(UIControl::Nr2Speed, 1, state));
    expectItem(UIControl::ProcInputLevel, step(UIControl::NbLevel, 1, state));
    expectItem(UIControl::ProcOutputLevel, step(UIControl::Power, 99, state));
    state.rx.notchFilterMode.store(2);
    expectItem(UIControl::NotchFrequency, step(UIControl::NbLevel, 1, state));

    state.vfo.mode.store(CW_MODE);
    expectItem(UIControl::KeyingSpeed, step(UIControl::Power, 1, state));
    expectItem(UIControl::CwCarrierLevel, step(UIControl::KeyingSpeed, 1, state));
    expectItem(UIControl::NotchFrequency, step(UIControl::Power, 99, state));
}

// === Knob roles ===

void test_push_opens_and_closes_the_menu()
{
    KnobFixture f(USB_MODE);
    f.push();
    f.expectOpen(UIControl::Power, "first push opens on output power");
    TEST_ASSERT_TRUE(f.shown("UIPC050;"));
    TEST_ASSERT_TRUE_MESSAGE(f.sent("PC;"), "opening reads the value");
    f.push();
    f.expectOpen(UIControl::None, "second push closes");
    TEST_ASSERT_TRUE(f.shown("UIMN0;"));
    TEST_ASSERT_FALSE(f.sentPrefix("SH"));
}

void test_shift_changes_the_value_and_width_picks_the_item()
{
    KnobFixture f(USB_MODE);
    f.openAt(UIControl::Power);
    f.click(SHIFT, 1);
    TEST_ASSERT_TRUE(f.sent("PC051;"));

    f.clear();
    f.click(WIDTH, 1);
    f.expectOpen(UIControl::CarrierLevel, "WIDTH moves to the next item");
    TEST_ASSERT_TRUE(f.shown("UIML007;"));
    TEST_ASSERT_FALSE_MESSAGE(f.sentPrefix("PC"), "picking an item changes no value");
    TEST_ASSERT_FALSE(f.sent("ML008;"));

    f.click(SHIFT, 1);
    TEST_ASSERT_TRUE_MESSAGE(f.sent("ML008;"), "the TX monitor follows the knob");
    TEST_ASSERT_FALSE_MESSAGE(f.sentPrefix("SH") || f.sentPrefix("SL"), "the filter never moves");
}

void test_menu_opens_on_the_last_item()
{
    KnobFixture f(USB_MODE);
    f.rm->getState().rx.noiseBlanker.store(1);
    f.openAt(UIControl::NbLevel); // as the NB key does
    f.push();
    f.push();
    f.expectOpen(UIControl::NbLevel, "the last item, also when a key opened it");

    f.push();
    f.rm->getState().rx.noiseBlanker.store(0);
    f.push();
    f.expectOpen(UIControl::Power, "NB is off: output power");
}

void test_cw_keeps_its_own_last_item()
{
    KnobFixture f(CW_MODE);
    f.push();
    f.expectOpen(UIControl::KeyingSpeed, "CW starts at the keying speed");
    f.openAt(UIControl::CwCarrierLevel);
    f.push();

    auto &mode = f.rm->getState().vfo.mode;
    mode.store(USB_MODE);
    f.push();
    f.expectOpen(UIControl::Power, "voice starts at the output power");
    f.openAt(UIControl::CarrierLevel);
    f.push();

    mode.store(CW_MODE);
    f.push();
    f.expectOpen(UIControl::CwCarrierLevel, "CW: its own last item");
    f.push();
    mode.store(USB_MODE);
    f.push();
    f.expectOpen(UIControl::CarrierLevel, "voice: its own last item");
}

void test_knobs_are_the_filter_while_the_menu_is_closed()
{
    KnobFixture f(USB_MODE);
    f.push();
    f.push();
    f.clear();
    f.click(SHIFT, 1);
    f.click(WIDTH, 1);
    TEST_ASSERT_TRUE(f.sent("SH06;"));
    TEST_ASSERT_TRUE(f.sent("SL06;"));
    TEST_ASSERT_FALSE(f.sentPrefix("PC"));
}

void test_menu_leaves_af_gain_alone()
{
    KnobFixture f(USB_MODE);
    f.openAt(UIControl::Power);
    Access::rotateAf(*f.encoder, 1);
    TEST_ASSERT_TRUE(f.sent("AG0101;"));
    TEST_ASSERT_EQUAL(50, f.value());
}

void test_push_is_ignored_when_off_or_locked()
{
    KnobFixture f(USB_MODE);
    f.rm->getState().panelLock.store(true);
    f.push();
    f.expectOpen(UIControl::None, "panel locked");
    f.rm->getState().panelLock.store(false);
    f.rm->getState().powerOn.store(false);
    f.push();
    f.expectOpen(UIControl::None, "radio off");
}

// The halves can drag each other along.
void test_the_other_half_is_ignored_right_after_a_click()
{
    KnobFixture f(USB_MODE);
    f.openAt(UIControl::Power);
    f.click(SHIFT, 1);
    Access::rotate(*f.encoder, WIDTH, 1);
    f.expectOpen(UIControl::Power, "WIDTH dragged along with SHIFT");

    f.click(WIDTH, 1);
    f.expectOpen(UIControl::CarrierLevel, "WIDTH after a pause");
    f.clear();
    Access::rotate(*f.encoder, SHIFT, 1);
    TEST_ASSERT_EQUAL_MESSAGE(7, f.value(), "SHIFT dragged along with WIDTH");
}

// === Hold ===

void test_hold_keeps_the_former_push_functions()
{
    KnobFixture cw(CW_MODE);
    Access::holdFilterKnob(*cw.encoder);
    TEST_ASSERT_TRUE_MESSAGE(cw.sent("IS 0650;"), "CW: centres the IF shift");
    cw.expectOpen(UIControl::None, "a hold does not open the menu");

    KnobFixture fm(FM_MODE);
    fm.rm->getState().rx.dspFilterBandwidth.store(0);
    Access::holdFilterKnob(*fm.encoder);
    TEST_ASSERT_TRUE_MESSAGE(fm.sent("FW0001;"), "FM: narrow");

    cw.openAt(UIControl::Power);
    Access::holdFilterKnob(*cw.encoder);
    cw.expectOpen(UIControl::None, "a hold closes an open menu");
    TEST_ASSERT_FALSE_MESSAGE(cw.sentPrefix("IS"), "the filter does not move from the menu");
}

void test_hold_resets_the_filter_in_ssb_and_am()
{
    KnobFixture f(USB_MODE);
    auto &menus = f.rm->getExtendedMenuState();
    Access::holdFilterKnob(*f.encoder);
    TEST_ASSERT_FALSE_MESSAGE(f.sentPrefix("SH") || f.sentPrefix("SL"), "filter menu not read yet");

    menus.setValue("028", "0");
    Access::holdFilterKnob(*f.encoder);
    TEST_ASSERT_TRUE_MESSAGE(f.sent("SH08;") && f.sent("SL04;"), "SSB: 300-2600 Hz");
    f.expectOpen(UIControl::None, "a hold does not open the menu");

    f.clear();
    menus.setValue("029", "1");
    f.rm->getState().vfo.dataMode.store(1);
    Access::holdFilterKnob(*f.encoder);
    TEST_ASSERT_TRUE_MESSAGE(f.sent("SH05;") && f.sent("SL13;"), "SSB-DATA: shift 1500 Hz, width 2500 Hz");

    KnobFixture am(AM_MODE);
    Access::holdFilterKnob(*am.encoder);
    TEST_ASSERT_TRUE_MESSAGE(am.sent("SH03;") && am.sent("SL01;"), "AM: 100-5000 Hz");
}

// === Step sizes ===

void test_power_steps_follow_the_power_fine_menu()
{
    KnobFixture f(USB_MODE);
    f.rm->getExtendedMenuState().setValue("054", "0");
    f.openAt(UIControl::Power);
    f.click(SHIFT, 1);
    TEST_ASSERT_TRUE_MESSAGE(f.sent("PC055;"), "the radio rounds to 5 W");
    f.clickAfter(SHIFT, 1, 50'000);
    TEST_ASSERT_TRUE_MESSAGE(f.sent("PC060;"), "5 W steps do not speed up");
}

void test_fast_turning_takes_larger_steps()
{
    KnobFixture f(USB_MODE);
    f.openAt(UIControl::Power);
    f.click(SHIFT, 1); // 51
    f.clickAfter(SHIFT, 1, 100'000);
    TEST_ASSERT_EQUAL(53, f.value());
    f.clickAfter(SHIFT, 1, 50'000);
    TEST_ASSERT_EQUAL(58, f.value());
    f.clickAfter(SHIFT, -1, 300'000);
    TEST_ASSERT_EQUAL(57, f.value());

    // Opened a moment ago: the first click is a single step.
    f.openAt(UIControl::Power);
    Access::rotate(*f.encoder, SHIFT, 1);
    TEST_ASSERT_EQUAL(58, f.value());

    f.openAt(UIControl::CarrierLevel);
    f.click(SHIFT, 1);
    f.clickAfter(SHIFT, 1, 50'000);
    TEST_ASSERT_EQUAL_MESSAGE(9, f.value(), "a short range does not speed up");
}

// A key opens the same popup; the MULTI knob keeps its coarse step.
void test_multi_knob_still_adjusts_and_confirms()
{
    KnobFixture f(USB_MODE);
    f.openAt(UIControl::Power);
    f.click(EncoderId::MULTI_KNOB, 1);
    TEST_ASSERT_TRUE(f.sent("PC055;"));
    TEST_ASSERT_FALSE(f.sentPrefix("CH"));
    Access::press(*f.encoder, EncoderId::MULTI_KNOB);
    f.expectOpen(UIControl::None, "a press closes it");
    f.click(EncoderId::MULTI_KNOB, 1);
    TEST_ASSERT_TRUE(f.sent("CH0;"));
}

// === Fresh values ===

void test_opening_corrects_a_stale_value_until_it_is_turned()
{
    struct Case {
        UIControl item;
        const char *read;
        const char *answer;
        const char *corrected;
        int value;
    };
    constexpr Case cases[] = {
        {UIControl::Power, "PC;", "PC080;", "UIPC080;", 80},
        {UIControl::CarrierLevel, "ML;", "ML012;", "UIML012;", 12},
        {UIControl::CwCarrierLevel, "CG;", "CG065;", "UICG065;", 65},
        {UIControl::KeyingSpeed, "KS;", "KS028;", "UIKS028;", 28},
        {UIControl::ProcInputLevel, "PL;", "PL030040;", "UIPI030;", 30},
        {UIControl::ProcOutputLevel, "PL;", "PL030040;", "UIPO040;", 40},
    };
    for (const auto &c : cases) {
        KnobFixture f(USB_MODE);
        TEST_ASSERT_TRUE_MESSAGE(f.rm->openPopup(c.item), c.read);
        TEST_ASSERT_TRUE_MESSAGE(f.sent(c.read), c.read);
        f.answer(c.answer);
        TEST_ASSERT_TRUE_MESSAGE(f.shown(c.corrected), c.corrected);
        TEST_ASSERT_EQUAL_MESSAGE(c.value, f.value(), c.answer);

        f.click(SHIFT, 1);
        f.answer(c.answer);
        TEST_ASSERT_EQUAL_MESSAGE(c.value + 1, f.value(), "a late answer does not pull a turned value back");
    }
}

// === Timeout ===

void test_a_turn_restarts_the_same_timeout()
{
    KnobFixture f(USB_MODE);
    f.push();
    const auto &ui = f.rm->uiState();
    const uint64_t opened = ui.lastUpdateTime.load();
    f.clickAfter(SHIFT, 1, 1'000'000);
    TEST_ASSERT_TRUE(ui.lastUpdateTime.load() >= opened);
    TEST_ASSERT_TRUE(ui.timeoutUs.load() == UIState::UI_TIMEOUT_DEFAULT_US);
}

// A menu that closed while the knob still turns would hand the next click to the filter.
void test_turning_at_the_end_of_the_range_keeps_the_menu_open()
{
    KnobFixture f(USB_MODE);
    f.rm->getState().tx.transmitPower.store(100);
    f.openAt(UIControl::Power);
    auto &ui = f.rm->uiState();
    ui.lastUpdateTime.store(1);
    Access::rotate(*f.encoder, SHIFT, 1);
    TEST_ASSERT_TRUE_MESSAGE(ui.lastUpdateTime.load() > 1, "a click at 100 W restarts the timeout");
    TEST_ASSERT_EQUAL(100, f.value());
}

// === Readouts: IF shift and RIT/XIT ===

void test_if_shift_readout_does_not_take_the_knobs()
{
    KnobFixture f(CW_MODE);
    f.click(SHIFT, 1);
    TEST_ASSERT_TRUE(f.sent("IS 0650;"));
    TEST_ASSERT_TRUE(f.rm->isUIModeActive());
    TEST_ASSERT_FALSE(f.rm->isMultiOpen());
    f.clear();
    f.click(WIDTH, 1);
    TEST_ASSERT_TRUE(f.sent("FW0600;"));
    TEST_ASSERT_FALSE(f.sentPrefix("IS"));
}

void test_shift_tunes_the_offset_while_rit_or_xit_is_on()
{
    for (const bool rit : {true, false}) {
        KnobFixture f(USB_MODE);
        auto &vfo = f.rm->getState().vfo;
        (rit ? vfo.ritOn : vfo.xitOn).store(true);
        vfo.ritXitOffset.store(120);

        f.click(SHIFT, 1);
        TEST_ASSERT_TRUE(f.sent("RU00010;"));
        TEST_ASSERT_TRUE(f.shown("UIRI+0130;"));
        f.click(SHIFT, -1);
        f.click(SHIFT, -1);
        TEST_ASSERT_TRUE(f.sent("RD00010;"));
        TEST_ASSERT_EQUAL(110, vfo.ritXitOffset.load());
        TEST_ASSERT_FALSE(f.sentPrefix("SH"));

        // The readout is still up: WIDTH stays the filter.
        f.expectOpen(UIControl::RitXitOffset, "offset readout");
        f.click(WIDTH, 1);
        TEST_ASSERT_TRUE(f.sent("SL06;"));

        f.push();
        f.expectOpen(UIControl::Power, "a push opens the menu over the readout");
        f.click(SHIFT, 1);
        TEST_ASSERT_EQUAL_MESSAGE(110, vfo.ritXitOffset.load(), "in the menu SHIFT changes the item");
        f.push();

        vfo.ritOn.store(false);
        vfo.xitOn.store(false);
        f.clear();
        f.click(SHIFT, 1);
        TEST_ASSERT_TRUE_MESSAGE(f.sent("SH06;"), "both off: the filter again");
    }
}

// The offset can be cleared at the radio while the readout is up.
void test_offset_readout_follows_a_change_from_elsewhere()
{
    KnobFixture f(USB_MODE);
    auto &vfo = f.rm->getState().vfo;
    vfo.ritOn.store(true);
    vfo.ritXitOffset.store(300);
    f.click(SHIFT, 1);
    vfo.ritXitOffset.store(0);
    f.click(SHIFT, 1);
    TEST_ASSERT_EQUAL(10, f.value());
    TEST_ASSERT_EQUAL(10, vfo.ritXitOffset.load());
}

// During a scan RU/RD set the scan speed.
void test_shift_stays_the_filter_during_a_scan()
{
    KnobFixture f(USB_MODE);
    f.rm->getState().vfo.ritOn.store(true);
    f.rm->getState().memory.scanStatus.store(1);
    f.click(SHIFT, 1);
    TEST_ASSERT_FALSE(f.sentPrefix("RU"));
    TEST_ASSERT_TRUE(f.sent("SH06;"));
}

// === The settings and the strips of the display ===

using KnobUse = radio::DisplaySink::KnobUse;

// A frame from the display, through its own CAT handler as in the firmware.
void fromDisplay(const KnobFixture &f, const char *frame)
{
    radio::CATHandler cat(f.rm->getCommandDispatcher(), *f.rm, *f.radioSerial, f.rm->displayChannel(),
                          radio::CommandSource::Display);
    cat.parseMessage(frame);
}

void expectOnlyShown(const KnobFixture &f, const char *frame)
{
    TEST_ASSERT_EQUAL_MESSAGE(1, f.display->sentMessages.size(), frame);
    TEST_ASSERT_EQUAL_STRING(frame, f.display->sentMessages.back().c_str());
    TEST_ASSERT_TRUE_MESSAGE(f.radioSerial->sentMessages.empty(), "nothing goes to the radio");
    f.clear();
}

void test_knob_works_in_the_open_settings_of_the_display()
{
    KnobFixture f(USB_MODE);
    fromDisplay(f, "UISN1;");
    TEST_ASSERT_TRUE_MESSAGE(f.display->sentMessages.empty() && f.radioSerial->sentMessages.empty(), "no answer");

    f.click(WIDTH, 1);
    expectOnlyShown(f, "UIKNW+1;");
    f.click(WIDTH, -1);
    expectOnlyShown(f, "UIKNW-1;");
    f.click(SHIFT, 2);
    expectOnlyShown(f, "UIKNS+2;");
    f.click(SHIFT, -30);
    expectOnlyShown(f, "UIKNS-9;");
    f.push();
    expectOnlyShown(f, "UIKNP;");
    Access::holdFilterKnob(*f.encoder);
    expectOnlyShown(f, "UIKNH;");
    f.expectOpen(UIControl::None, "a push opens no menu");

    f.click(SHIFT, 1);
    f.clear();
    Access::rotate(*f.encoder, WIDTH, 1);
    TEST_ASSERT_TRUE_MESSAGE(f.display->sentMessages.empty(), "WIDTH dragged along with SHIFT");

    fromDisplay(f, "UISN0;");
    f.click(SHIFT, 1);
    TEST_ASSERT_TRUE_MESSAGE(f.sent("SH06;"), "closed: the filter again");
    TEST_ASSERT_FALSE(f.shown("UIKNS+1;"));
}

void test_settings_take_the_knob_from_an_open_menu()
{
    KnobFixture f(USB_MODE);
    f.openAt(UIControl::Power);
    fromDisplay(f, "UISN1;");
    f.click(SHIFT, 1);
    expectOnlyShown(f, "UIKNS+1;");
    TEST_ASSERT_EQUAL(50, f.value());
}

void test_settings_leave_the_other_knobs_alone()
{
    KnobFixture f(USB_MODE);
    fromDisplay(f, "UISN1;");
    Access::rotateAf(*f.encoder, 1);
    TEST_ASSERT_TRUE(f.sent("AG0101;"));
    f.click(EncoderId::MULTI_KNOB, 1);
    TEST_ASSERT_TRUE(f.sent("CH0;"));
}

void test_settings_knob_without_radio_or_updates()
{
    KnobFixture f(USB_MODE);
    fromDisplay(f, "UISN1;");
    f.rm->getState().powerOn.store(false);
    f.click(WIDTH, 1);
    expectOnlyShown(f, "UIKNW+1;");
    f.push();
    expectOnlyShown(f, "UIKNP;");

    fromDisplay(f, "UIDE0;"); // ARCI updates off in the settings
    f.clear();
    f.click(SHIFT, 1);
    expectOnlyShown(f, "UIKNS+1;");
}

void test_settings_knob_respects_the_panel_lock()
{
    KnobFixture f(USB_MODE);
    fromDisplay(f, "UISN1;");
    f.rm->getState().panelLock.store(true);
    f.click(WIDTH, 1);
    f.push();
    Access::holdFilterKnob(*f.encoder);
    TEST_ASSERT_TRUE(f.display->sentMessages.empty() && f.radioSerial->sentMessages.empty());
}

// NR, NB and so on opened by touch. WIDTH chooses there, SHIFT turns the level that ARCI has open.
void test_knob_works_in_an_open_strip_of_the_display()
{
    KnobFixture f(USB_MODE);
    f.openAt(UIControl::Power);
    fromDisplay(f, "UISN2;");
    TEST_ASSERT_TRUE_MESSAGE(f.display->sentMessages.empty() && f.radioSerial->sentMessages.empty(), "no answer");
    f.click(WIDTH, 1);
    expectOnlyShown(f, "UIKNW+1;");
    f.expectOpen(UIControl::Power, "WIDTH takes no other item");
    f.click(SHIFT, 1);
    TEST_ASSERT_EQUAL_MESSAGE(51, f.value(), "SHIFT turns the level");
    TEST_ASSERT_FALSE(f.shown("UIKNS+1;"));
    f.clear();
    Access::rotate(*f.encoder, WIDTH, 1);
    TEST_ASSERT_TRUE_MESSAGE(f.display->sentMessages.empty(), "WIDTH dragged along with SHIFT");
    f.push();
    expectOnlyShown(f, "UIKNP;");
    f.expectOpen(UIControl::Power, "the display closes it");
    Access::holdFilterKnob(*f.encoder);
    expectOnlyShown(f, "UIKNH;");

    f.rm->exitUIMode(false);
    f.clear();
    f.click(SHIFT, 1);
    expectOnlyShown(f, "UIKNS+1;"); // Without a level the display decides, and the filter stays as it is

    fromDisplay(f, "UISN0;");
    f.click(WIDTH, 1);
    TEST_ASSERT_FALSE(f.shown("UIKNW+1;"));
    TEST_ASSERT_TRUE_MESSAGE(f.sentPrefix("SL"), "closed: the filter again");
}

void test_strip_knob_respects_the_panel_lock()
{
    KnobFixture f(USB_MODE);
    f.openAt(UIControl::Power);
    fromDisplay(f, "UISN2;");
    f.rm->getState().panelLock.store(true);
    f.click(WIDTH, 1);
    f.click(SHIFT, 1);
    f.push();
    TEST_ASSERT_TRUE(f.display->sentMessages.empty() && f.radioSerial->sentMessages.empty());
    TEST_ASSERT_EQUAL(50, f.value());
}

// The display restarted or its cable came loose.
void test_a_silent_display_loses_the_knob()
{
    KnobFixture f(USB_MODE);
    const uint64_t now = esp_timer_get_time();
    for (const KnobUse use : {KnobUse::Settings, KnobUse::Strip}) {
        f.rm->setDisplayKnobUse(use, now);
        TEST_ASSERT_TRUE(f.rm->displayKnobUse(now + radio::DisplaySink::KNOB_LEASE_US - 1) == use);
        TEST_ASSERT_TRUE(f.rm->displayKnobUse(now + radio::DisplaySink::KNOB_LEASE_US) == KnobUse::None);
        f.rm->setDisplayKnobUse(use, now + 4'000'000);
        TEST_ASSERT_TRUE_MESSAGE(f.rm->displayKnobUse(now + 8'000'000) == use, "each UISN extends it");
    }
}

void test_only_a_valid_uisn_of_the_display_counts()
{
    KnobFixture f(USB_MODE);
    f.rm->getLocalCATHandler().parseMessage("UISN1;");
    f.rm->getLocalCATHandler().parseMessage("UISN2;");
    TEST_ASSERT_TRUE_MESSAGE(f.rm->displayKnobUse() == KnobUse::None, "from USB");
    for (const char *frame : {"UISN;", "UISN3;", "UISN01;", "UISN+1;"}) {
        fromDisplay(f, frame);
        TEST_ASSERT_TRUE_MESSAGE(f.rm->displayKnobUse() == KnobUse::None, frame);
    }
    TEST_ASSERT_TRUE_MESSAGE(f.radioSerial->sentMessages.empty(), "never forwarded to the radio");
}
} // namespace

extern "C" void run_multi_menu_knob_tests(void)
{
    RUN_TEST(test_menu_offers_only_what_applies);
    RUN_TEST(test_push_opens_and_closes_the_menu);
    RUN_TEST(test_shift_changes_the_value_and_width_picks_the_item);
    RUN_TEST(test_menu_opens_on_the_last_item);
    RUN_TEST(test_cw_keeps_its_own_last_item);
    RUN_TEST(test_knobs_are_the_filter_while_the_menu_is_closed);
    RUN_TEST(test_menu_leaves_af_gain_alone);
    RUN_TEST(test_push_is_ignored_when_off_or_locked);
    RUN_TEST(test_the_other_half_is_ignored_right_after_a_click);
    RUN_TEST(test_hold_keeps_the_former_push_functions);
    RUN_TEST(test_hold_resets_the_filter_in_ssb_and_am);
    RUN_TEST(test_power_steps_follow_the_power_fine_menu);
    RUN_TEST(test_fast_turning_takes_larger_steps);
    RUN_TEST(test_multi_knob_still_adjusts_and_confirms);
    RUN_TEST(test_opening_corrects_a_stale_value_until_it_is_turned);
    RUN_TEST(test_a_turn_restarts_the_same_timeout);
    RUN_TEST(test_turning_at_the_end_of_the_range_keeps_the_menu_open);
    RUN_TEST(test_if_shift_readout_does_not_take_the_knobs);
    RUN_TEST(test_shift_tunes_the_offset_while_rit_or_xit_is_on);
    RUN_TEST(test_offset_readout_follows_a_change_from_elsewhere);
    RUN_TEST(test_shift_stays_the_filter_during_a_scan);
    RUN_TEST(test_knob_works_in_the_open_settings_of_the_display);
    RUN_TEST(test_settings_take_the_knob_from_an_open_menu);
    RUN_TEST(test_settings_leave_the_other_knobs_alone);
    RUN_TEST(test_settings_knob_without_radio_or_updates);
    RUN_TEST(test_settings_knob_respects_the_panel_lock);
    RUN_TEST(test_knob_works_in_an_open_strip_of_the_display);
    RUN_TEST(test_strip_knob_respects_the_panel_lock);
    RUN_TEST(test_a_silent_display_loses_the_knob);
    RUN_TEST(test_only_a_valid_uisn_of_the_display_counts);
}
