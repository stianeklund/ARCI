/**
 * @file test_panel_ui_controller.cpp
 * @brief PanelUiController: pure popup/filter helpers and the UIState lock (R6).
 */

#include <algorithm>
#include <atomic>
#include <memory>
#include <string>
#include "unity.h"
#include "test_hooks.h"
#include "esp_timer.h"
#include "../../SerialHandler/mock/include/MockSerialHandler.h"
#include "CATHandler.h"
#include "PanelUiController.h"
#include "RadioManager.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

using radio::PanelUiController;
using radio::UIControl;

namespace {
struct UiFixture {
    UiFixture()
        : radioSerial(std::make_unique<MockSerialHandler>()), usbSerial(std::make_unique<MockSerialHandler>()),
          rm(std::make_unique<radio::RadioManager>(*radioSerial, *usbSerial))
    {
        auto &state = rm->getState();
        state.powerOn.store(true);
        state.keepAlive.store(true);
    }

    bool radioSent(const char *frame) const
    {
        for (const auto &msg : radioSerial->sentMessages) {
            if (msg == frame) {
                return true;
            }
        }
        return false;
    }

    std::unique_ptr<MockSerialHandler> radioSerial;
    std::unique_ptr<MockSerialHandler> usbSerial;
    std::unique_ptr<radio::RadioManager> rm;
};

void test_stepped_value_clamps_to_range()
{
    TEST_ASSERT_EQUAL(55, PanelUiController::steppedValue(50, 1, 5, 5, 100));
    TEST_ASSERT_EQUAL(100, PanelUiController::steppedValue(98, 1, 5, 5, 100));
    TEST_ASSERT_EQUAL(5, PanelUiController::steppedValue(10, -3, 5, 5, 100));
    TEST_ASSERT_EQUAL(-9999, PanelUiController::steppedValue(-9990, -5, 10, -9999, 9999));
}

void test_bandwidth_tables_step_and_clamp()
{
    TEST_ASSERT_EQUAL(600, PanelUiController::stepCwBandwidthHz(500, 1));
    TEST_ASSERT_EQUAL(2500, PanelUiController::stepCwBandwidthHz(2000, 5));
    TEST_ASSERT_EQUAL(50, PanelUiController::stepCwBandwidthHz(80, -4));
    TEST_ASSERT_EQUAL_MESSAGE(80, PanelUiController::stepCwBandwidthHz(0, 1),
                              "unknown width counts as the first entry");
    TEST_ASSERT_EQUAL(1000, PanelUiController::stepFskBandwidthHz(500, 1));
    TEST_ASSERT_EQUAL(250, PanelUiController::stepFskBandwidthHz(1500, -9));
}

void test_popup_frames()
{
    TEST_ASSERT_EQUAL_STRING("UIPC050;", PanelUiController::popupFrame(UIControl::Power, 50).c_str());
    TEST_ASSERT_EQUAL_STRING("UIML007;", PanelUiController::popupFrame(UIControl::CarrierLevel, 7).c_str());
    TEST_ASSERT_TRUE(PanelUiController::popupFrame(UIControl::AfGain, 10).empty());
}

// PL carries both processor levels: adjusting one sends the other's cached value,
// read in the same critical section.
void test_proc_level_adjust_sends_both_levels()
{
    UiFixture f;
    auto &state = f.rm->getState();
    state.tx.speechProcessorOutLevel.store(40);
    f.rm->enterUIMode(UIControl::ProcInputLevel, 50, 0, 100, 1);
    f.radioSerial->sentMessages.clear();
    TEST_ASSERT_EQUAL(51, f.rm->adjustUIValue(1));
    TEST_ASSERT_TRUE(f.radioSent("PL051040;"));
    f.rm->exitUIMode(false);
}

// R6: a writer that holds the dispatch lock (as UICommandHandler does when the
// display changes the popup) switches the popup from CarrierLevel 0-20 step 1 to
// Power 5-100 step 5, one field at a time. A detent during that switch must wait
// for it. Before R6 adjustUIValue read the new control with the old value, range
// and step and sent PC006;.
struct SwitchArgs {
    radio::RadioManager *rm;
    SemaphoreHandle_t locked;
    SemaphoreHandle_t done;
};

void switchPopupUnderLock(void *arg)
{
    auto *args = static_cast<SwitchArgs *>(arg);
    {
        const auto lock = args->rm->lockDispatch();
        auto &ui = args->rm->uiState();
        ui.activeControl.store(static_cast<uint8_t>(UIControl::Power));
        xSemaphoreGive(args->locked);
        vTaskDelay(pdMS_TO_TICKS(100));
        ui.currentValue.store(50);
        ui.minValue.store(5);
        ui.maxValue.store(100);
        ui.stepSize.store(5);
    }
    xSemaphoreGive(args->done);
    vTaskDelete(nullptr);
}

void test_detent_waits_for_a_popup_switch_under_the_lock()
{
    UiFixture f;
    f.rm->enterUIMode(UIControl::CarrierLevel, 5, 0, 20, 1);
    f.radioSerial->sentMessages.clear();

    SwitchArgs args{f.rm.get(), xSemaphoreCreateBinary(), xSemaphoreCreateBinary()};
    TEST_ASSERT_NOT_NULL(args.locked);
    TEST_ASSERT_NOT_NULL(args.done);
    TEST_ASSERT_EQUAL(
        pdPASS, xTaskCreate(switchPopupUnderLock, "ui_switch", 4096, &args, uxTaskPriorityGet(nullptr) + 1, nullptr));
    TEST_ASSERT_EQUAL(pdTRUE, xSemaphoreTake(args.locked, pdMS_TO_TICKS(1000)));

    const int value = f.rm->adjustUIValue(1);

    TEST_ASSERT_EQUAL(pdTRUE, xSemaphoreTake(args.done, pdMS_TO_TICKS(3000)));
    TEST_ASSERT_EQUAL_MESSAGE(55, value, "the detent must see the whole Power popup, not a mix");
    TEST_ASSERT_TRUE(f.radioSent("PC055;"));
    TEST_ASSERT_FALSE(f.radioSent("PC006;"));

    f.rm->exitUIMode(false);
    vSemaphoreDelete(args.locked);
    vSemaphoreDelete(args.done);
}

void test_ui_timeout_dismisses_without_applying()
{
    UiFixture f;
    f.rm->enterUIMode(UIControl::CarrierLevel, 5, 0, 20, 1, 1000); // 1 ms timeout
    f.radioSerial->sentMessages.clear();
    // A 1-tick delay can end just after the next tick boundary (microseconds
    // later); two ticks always cover at least one full tick, well past 1 ms.
    vTaskDelay(2);
    f.rm->checkUITimeout();
    TEST_ASSERT_FALSE(f.rm->isUIModeActive());
    TEST_ASSERT_TRUE_MESSAGE(f.radioSerial->sentMessages.empty(), "a timed-out popup applies nothing");
}
// IF shift in CW: the radio applies 300-1000 Hz in 50 Hz steps (manual, IS).
void test_if_shift_follows_radio_range()
{
    UiFixture f;
    f.rm->getState().vfo.mode.store(3); // CW
    f.rm->setIfShift(633);
    TEST_ASSERT_TRUE_MESSAGE(f.radioSent("IS 0600;"), "633 Hz is applied as the lower step, 600");
    f.rm->setIfShift(5000);
    TEST_ASSERT_TRUE_MESSAGE(f.radioSent("IS 1000;"), "the shift clamps to 1000 Hz");
    f.rm->setIfShift(0);
    TEST_ASSERT_TRUE_MESSAGE(f.radioSent("IS 0300;"), "the shift clamps to 300 Hz");
    f.rm->exitUIMode(false);
}

// Reset centres the passband on the CW pitch (EX040 setting 10 = 800 Hz), or on
// the middle of the range while the pitch is unknown. It never sends IS 0000;.
void test_if_shift_reset_centres_on_cw_pitch()
{
    UiFixture f;
    f.rm->getState().vfo.mode.store(7); // CW-R
    f.rm->resetIfShift();
    TEST_ASSERT_TRUE_MESSAGE(f.radioSent("IS 0650;"), "unknown pitch: middle of 300-1000");

    f.radioSerial->sentMessages.clear();
    f.rm->getExtendedMenuState().setValue("040", "10");
    f.rm->resetIfShift();
    TEST_ASSERT_TRUE_MESSAGE(f.radioSent("IS 0800;"), "EX040 setting 10 is an 800 Hz pitch");
    TEST_ASSERT_FALSE(f.radioSent("IS 0000;"));
}
// The four receiver levels: the radio function each one needs, its cached value, the
// popup frame that shows the value, and the frames of one detent up.
struct ReceiverLevelCase {
    UIControl control;
    const char *enable;
    const char *disable;
    std::atomic<int> radio::RxMirror::*level;
    int value;
    int belowMin;
    int aboveMax;
    const char *query;
    const char *shown;
    const char *shownUp;
    const char *radioUp;
    const char *shownMin;
    const char *shownMax;
};

const ReceiverLevelCase kReceiverLevels[] = {
    {UIControl::NrLevel, "NR1;", "NR0;", &radio::RxMirror::nr1Level, 4, 0, 11, "UIRL;", "UIRL004;", "UIRL005;", "RL05;",
     "UIRL001;", "UIRL010;"},
    {UIControl::Nr2Speed, "NR2;", "NR0;", &radio::RxMirror::nr2Speed, 7, -1, 10, "UIRS;", "UIRS007;", "UIRS008;",
     "RL08;", "UIRS000;", "UIRS009;"},
    {UIControl::NbLevel, "NB2;", "NB0;", &radio::RxMirror::noiseBlankerLevel, 3, 0, 11, "UINL;", "UINL003;", "UINL004;",
     "NL004;", "UINL001;", "UINL010;"},
    {UIControl::NotchFrequency, "NT21;", "NT00;", &radio::RxMirror::manualNotchFrequency, 64, -1, 128, "UINF;",
     "UINF064;", "UINF065;", "BP065;", "UINF000;", "UINF127;"},
};

// A fixture with a display attached.
struct DisplayFixture : UiFixture {
    DisplayFixture()
        : fromDisplay(rm->getCommandDispatcher(), *rm, *radioSerial, rm->displayChannel(),
                      radio::CommandSource::Display)
    {
        rm->setDisplaySerial(&display);
    }
    ~DisplayFixture() { rm->setDisplaySerial(nullptr); }

    bool isOpen(const UIControl control) const
    {
        return rm->isUIModeActive() && rm->uiState().getActiveControl() == control;
    }

    bool shown(const std::string_view frame) const
    {
        return std::find(display.sentMessages.begin(), display.sentMessages.end(), frame) != display.sentMessages.end();
    }

    void prime(const ReceiverLevelCase &c, const int value, const char *function) const
    {
        (rm->getState().rx.*c.level).store(value);
        rm->dispatchMessage(rm->getPanelCATHandler(), function);
    }

    // One UART read from the display, which can hold several frames.
    void displaySends(const std::string_view frames)
    {
        display.clearSentMessages();
        fromDisplay.parseMessage(frames);
    }

    MockSerialHandler display;
    radio::CATHandler fromDisplay;
};

// One detent starts from the cached value and stays in the control's range.
void test_receiver_level_opens_at_the_cached_value()
{
    for (const auto &c : kReceiverLevels) {
        DisplayFixture f;
        f.prime(c, c.value, c.enable);
        f.display.clearSentMessages();
        TEST_ASSERT_TRUE_MESSAGE(f.rm->openReceiverLevel(c.control), c.query);
        TEST_ASSERT_TRUE_MESSAGE(f.isOpen(c.control), c.query);
        TEST_ASSERT_EQUAL_STRING(c.shown, f.display.sentMessages.back().c_str());

        f.rm->adjustUIValue(1);
        TEST_ASSERT_TRUE_MESSAGE(f.shown(c.shownUp), c.shownUp);
        TEST_ASSERT_TRUE_MESSAGE(f.radioSent(c.radioUp), c.radioUp);
    }
}

void test_receiver_level_clamps_the_cached_value()
{
    for (const auto &c : kReceiverLevels) {
        DisplayFixture f;
        f.prime(c, c.belowMin, c.enable);
        TEST_ASSERT_TRUE(f.rm->openReceiverLevel(c.control));
        TEST_ASSERT_EQUAL_STRING(c.shownMin, f.display.sentMessages.back().c_str());
        f.rm->adjustUIValue(-1);
        TEST_ASSERT_EQUAL_STRING_MESSAGE(c.shownMin, f.display.sentMessages.back().c_str(), "at the bottom");

        f.prime(c, c.aboveMax, c.enable);
        TEST_ASSERT_TRUE(f.rm->openReceiverLevel(c.control));
        TEST_ASSERT_EQUAL_STRING(c.shownMax, f.display.sentMessages.back().c_str());
        f.rm->adjustUIValue(1);
        TEST_ASSERT_EQUAL_STRING_MESSAGE(c.shownMax, f.display.sentMessages.back().c_str(), "at the top");
    }
}

// RL is an error with NR off and means something else in the other NR mode; BP only
// acts in Manual Notch.
void test_receiver_level_needs_its_function()
{
    struct Refused {
        UIControl control;
        const char *function;
    };
    constexpr Refused cases[] = {
        {UIControl::NrLevel, "NR0;"},         {UIControl::NrLevel, "NR2;"},        {UIControl::Nr2Speed, "NR0;"},
        {UIControl::Nr2Speed, "NR1;"},        {UIControl::NbLevel, "NB0;"},        {UIControl::NotchFrequency, "NT00;"},
        {UIControl::NotchFrequency, "NT10;"}, {UIControl::Power, "NR1;NB1;NT20;"},
    };
    for (const auto &c : cases) {
        DisplayFixture f;
        f.rm->dispatchMessage(f.rm->getPanelCATHandler(), c.function);
        f.display.clearSentMessages();
        f.radioSerial->clearSentMessages();
        TEST_ASSERT_FALSE_MESSAGE(f.rm->openReceiverLevel(c.control), c.function);
        TEST_ASSERT_FALSE(f.rm->isUIModeActive());
        TEST_ASSERT_TRUE(f.display.sentMessages.empty());
        TEST_ASSERT_TRUE(f.radioSerial->sentMessages.empty());
    }
}

// The display switches the function on and asks for the value in one write: the popup
// opens before the radio has answered, and MULTI then sets the level.
void test_display_query_opens_the_receiver_level()
{
    for (const auto &c : kReceiverLevels) {
        DisplayFixture f;
        (f.rm->getState().rx.*c.level).store(c.value);
        f.displaySends(std::string(c.enable) + c.query);
        TEST_ASSERT_TRUE_MESSAGE(f.radioSent(c.enable), c.enable);
        TEST_ASSERT_TRUE_MESSAGE(f.isOpen(c.control), c.query);
        TEST_ASSERT_TRUE_MESSAGE(f.shown(c.shown), c.shown);
        TEST_ASSERT_FALSE_MESSAGE(f.radioSent(c.query), "UI frames stay off the radio");

        f.rm->adjustUIValue(1);
        TEST_ASSERT_TRUE_MESSAGE(f.shown(c.shownUp), c.shownUp);
        TEST_ASSERT_TRUE_MESSAGE(f.radioSent(c.radioUp), c.radioUp);
    }
}

// Every refused query still answers with the cached value and opens nothing.
void test_display_query_refused_answers_the_value()
{
    for (const auto &c : kReceiverLevels) {
        const auto expectValueOnly = [&c](DisplayFixture &f, const char *why) {
            TEST_ASSERT_FALSE_MESSAGE(f.rm->isUIModeActive(), why);
            TEST_ASSERT_EQUAL_MESSAGE(1, f.display.sentMessages.size(), why);
            TEST_ASSERT_EQUAL_STRING_MESSAGE(c.shown, f.display.sentMessages.back().c_str(), why);
        };

        DisplayFixture f;
        f.prime(c, c.value, c.disable);
        f.displaySends(c.query);
        expectValueOnly(f, "function off");

        f.prime(c, c.value, c.enable);
        f.rm->getState().panelLock.store(true);
        f.displaySends(c.query);
        expectValueOnly(f, "panel locked");
        f.rm->getState().panelLock.store(false);

        f.rm->getState().keepAlive.store(false);
        f.displaySends(c.query);
        expectValueOnly(f, "no contact with the radio");
        f.rm->getState().keepAlive.store(true);

        f.display.clearSentMessages();
        f.rm->dispatchMessage(f.rm->getLocalCATHandler(), c.query);
        expectValueOnly(f, "asked by a CAT port");
    }
}

// Asking again must not restart the popup: the value stays and it still times out.
void test_display_query_keeps_an_open_receiver_level()
{
    for (const auto &c : kReceiverLevels) {
        DisplayFixture f;
        f.prime(c, c.value, c.enable);
        f.displaySends(c.query);
        f.rm->adjustUIValue(1);
        auto &ui = f.rm->uiState();
        ui.activationTime.store(1);
        ui.lastUpdateTime.store(2);

        f.displaySends(c.query);
        TEST_ASSERT_EQUAL(1, f.display.sentMessages.size());
        TEST_ASSERT_EQUAL_STRING(c.shownUp, f.display.sentMessages.back().c_str());
        TEST_ASSERT_TRUE(f.isOpen(c.control));
        TEST_ASSERT_TRUE_MESSAGE(ui.activationTime.load() == 1 && ui.lastUpdateTime.load() == 2, c.query);
    }
}

// Another control's popup is replaced, as with the panel keys.
void test_display_query_replaces_another_popup()
{
    for (const auto &c : kReceiverLevels) {
        DisplayFixture f;
        f.prime(c, c.value, c.enable);
        f.rm->enterUIMode(UIControl::Power, 50, 5, 100, 5);
        f.displaySends(c.query);
        TEST_ASSERT_TRUE_MESSAGE(f.isOpen(c.control), c.query);
        TEST_ASSERT_EQUAL_STRING(c.shown, f.display.sentMessages.back().c_str());
        TEST_ASSERT_FALSE_MESSAGE(f.radioSent("PC050;"), "the replaced popup sends nothing");
    }
}

// The cached value is unknown when the boot read got no answer, and for RL also after NR is
// switched on: opening reads it, and the answer corrects a popup nobody has turned yet.
void test_popup_reads_an_unknown_level()
{
    struct Case {
        UIControl control;
        const char *frames;
        const char *read;
        const char *answer;
        const char *corrected;
        const char *next;
    };
    constexpr Case cases[] = {
        {UIControl::NrLevel, "NR1;UIRL;", "RL;", "RL03;", "UIRL003;", "RL04;"},
        {UIControl::Nr2Speed, "NR2;UIRS;", "RL;", "RL02;", "UIRS002;", "RL03;"},
        {UIControl::NbLevel, "NB1;UINL;", "NL;", "NL007;", "UINL007;", "NL008;"},
        {UIControl::NotchFrequency, "NT20;UINF;", "BP;", "BP064;", "UINF064;", "BP065;"},
    };
    for (const auto &c : cases) {
        DisplayFixture f;
        f.displaySends(c.frames);
        TEST_ASSERT_TRUE_MESSAGE(f.isOpen(c.control), c.frames);
        TEST_ASSERT_TRUE_MESSAGE(f.radioSent(c.read), c.read);

        f.rm->dispatchMessage(f.rm->getRemoteCATHandler(), c.answer);
        TEST_ASSERT_TRUE_MESSAGE(f.shown(c.corrected), c.corrected);
        f.rm->adjustUIValue(1);
        TEST_ASSERT_TRUE_MESSAGE(f.radioSent(c.next), c.next);

        // The value is known now: opening again reads nothing.
        f.rm->exitUIMode(false);
        f.radioSerial->clearSentMessages();
        TEST_ASSERT_TRUE(f.rm->openReceiverLevel(c.control));
        TEST_ASSERT_FALSE_MESSAGE(f.radioSent(c.read), "read once");
    }
}

// An answer that arrives after the first detent must not pull the value back, and an
// answer for the NR level must not touch another control's popup.
void test_nr_level_answer_leaves_a_turned_or_other_popup()
{
    DisplayFixture f;
    f.displaySends("NR1;UIRL;");
    f.rm->uiState().activationTime.store(1); // opened well before the detent
    f.rm->adjustUIValue(1);
    const int turned = f.rm->uiState().currentValue.load();
    f.rm->dispatchMessage(f.rm->getRemoteCATHandler(), "RL02;");
    TEST_ASSERT_EQUAL(turned, f.rm->uiState().currentValue.load());

    f.rm->enterUIMode(UIControl::Power, 50, 5, 100, 5);
    f.rm->dispatchMessage(f.rm->getRemoteCATHandler(), "RL07;");
    TEST_ASSERT_EQUAL(50, f.rm->uiState().currentValue.load());
}

// SH/SL table sizes per mode (TS-590SG command reference).
void test_cut_index_maxima_per_mode()
{
    using Cut = PanelUiController::FilterCut;
    constexpr int LSB = 1, USB = 2, FM = 4, AM = 5;
    for (const bool widthShift : {false, true}) {
        TEST_ASSERT_EQUAL(3, PanelUiController::maxCutIndex(Cut::High, AM, widthShift));
        TEST_ASSERT_EQUAL(3, PanelUiController::maxCutIndex(Cut::Low, AM, widthShift));
        TEST_ASSERT_EQUAL(13, PanelUiController::maxCutIndex(Cut::High, FM, widthShift));
        TEST_ASSERT_EQUAL(11, PanelUiController::maxCutIndex(Cut::Low, FM, widthShift));
        TEST_ASSERT_EQUAL(13, PanelUiController::maxCutIndex(Cut::High, USB, widthShift));
    }
    TEST_ASSERT_EQUAL(11, PanelUiController::maxCutIndex(Cut::Low, LSB, false));
    TEST_ASSERT_EQUAL(13, PanelUiController::maxCutIndex(Cut::Low, USB, true));
}

// Fixture with SH and SL already read from the radio.
void primeCuts(UiFixture &f, const int mode, const int high, const int low)
{
    auto &state = f.rm->getState();
    state.vfo.mode.store(static_cast<int8_t>(mode));
    state.rx.receiveHighCut.store(high);
    state.rx.receiveLowCut.store(low);
    state.commandCache.record("SH", esp_timer_get_time());
    state.commandCache.record("SL", esp_timer_get_time());
}

// A sweep past the top of the table must not count beyond it, or turning back has dead clicks.
void test_cut_steps_stop_at_the_mode_maximum()
{
    UiFixture f;
    primeCuts(f, 5, 2, 2); // AM
    f.rm->setHighCut(7);
    f.rm->setLowCut(7);
    TEST_ASSERT_TRUE(f.radioSent("SH03;"));
    TEST_ASSERT_TRUE(f.radioSent("SL03;"));
    f.rm->setHighCut(-1);
    TEST_ASSERT_TRUE_MESSAGE(f.radioSent("SH02;"), "first click back moves");
}

// A CAT client's set can cache an index above the mode's table.
void test_cut_step_from_above_the_maximum_starts_at_the_maximum()
{
    UiFixture f;
    primeCuts(f, 5, 8, 8); // AM, SSB-sized indices
    f.rm->setHighCut(-1);
    TEST_ASSERT_TRUE(f.radioSent("SH02;"));
}

// EX028 (SSB) or EX029 (SSB-DATA) decides whether SL is low cut or width.
void test_ssb_low_cut_maximum_follows_the_filter_menu()
{
    UiFixture f;
    auto &menu = f.rm->getExtendedMenuState();
    menu.setValue("028", "0"); // SSB: high/low cut
    menu.setValue("029", "1"); // SSB-DATA: width/shift
    primeCuts(f, 2, 5, 11); // USB
    f.rm->setLowCut(1);
    TEST_ASSERT_TRUE(f.radioSent("SL11;"));

    f.rm->getState().vfo.dataMode.store(1);
    f.rm->setLowCut(1);
    TEST_ASSERT_TRUE(f.radioSent("SL12;"));
}

void test_fm_narrow_toggles_only_in_fm()
{
    UiFixture f;
    f.rm->getState().vfo.mode.store(2); // USB
    f.rm->toggleFmNarrow();
    TEST_ASSERT_TRUE(f.radioSerial->sentMessages.empty());

    f.rm->getState().vfo.mode.store(4); // FM
    f.rm->getState().commandCache.record("FW", esp_timer_get_time());
    f.rm->toggleFmNarrow();
    TEST_ASSERT_TRUE(f.radioSent("FW0001;"));
    f.rm->toggleFmNarrow();
    TEST_ASSERT_TRUE(f.radioSent("FW0000;"));
}

// Without a reading the toggle cannot know which way to go.
void test_fm_narrow_reads_the_radio_before_the_first_toggle()
{
    UiFixture f;
    f.rm->getState().vfo.mode.store(4); // FM
    f.rm->toggleFmNarrow();
    TEST_ASSERT_TRUE(f.radioSent("FW;"));
    TEST_ASSERT_FALSE(f.radioSent("FW0001;"));
}

// SH/SL differ per mode: a step after a mode change must not start from the old mode's index.
void test_mode_change_drops_cached_cuts()
{
    UiFixture f;
    primeCuts(f, 5, 3, 3); // AM
    f.rm->updateMode(2);   // USB
    f.rm->setHighCut(-1);
    TEST_ASSERT_TRUE(f.radioSent("SH;"));
    TEST_ASSERT_FALSE(f.radioSent("SH02;"));
}

void test_data_mode_change_drops_cached_cuts()
{
    UiFixture f;
    primeCuts(f, 2, 5, 5); // USB
    f.rm->updateDataMode(1);
    f.rm->setLowCut(1);
    TEST_ASSERT_TRUE(f.radioSent("SL;"));
    TEST_ASSERT_FALSE(f.radioSent("SL06;"));
}

// FM leaves FW at 0 or 1, which the CW table would treat as its first entry.
void test_filter_width_is_reread_after_a_visit_to_fm()
{
    UiFixture f;
    auto &state = f.rm->getState();
    state.vfo.mode.store(4); // FM, with its answer cached
    state.rx.dspFilterBandwidth.store(0);
    state.commandCache.record("FW", esp_timer_get_time());

    f.rm->updateMode(3); // CW
    TEST_ASSERT_TRUE_MESSAGE(f.radioSent("FW;"), "entering CW reads the width");
    f.radioSerial->sentMessages.clear();
    f.rm->setFilterWidth(1);
    TEST_ASSERT_FALSE(f.radioSent("FW0080;"));
}

// Entering FM reads narrow/normal, and only after the radio has the new mode.
void test_entering_fm_reads_fw_after_setting_the_mode()
{
    UiFixture f;
    f.rm->getState().vfo.mode.store(2); // USB
    f.rm->getLocalCATHandler().parseMessage("MD4;");

    const auto &sent = f.radioSerial->sentMessages;
    const auto mode = std::find(sent.begin(), sent.end(), "MD4;");
    const auto width = std::find(sent.begin(), sent.end(), "FW;");
    TEST_ASSERT_TRUE(mode != sent.end());
    TEST_ASSERT_TRUE(width != sent.end());
    TEST_ASSERT_TRUE(mode < width);
}
} // namespace

extern "C" void run_panel_ui_controller_tests(void)
{
    RUN_TEST(test_stepped_value_clamps_to_range);
    RUN_TEST(test_bandwidth_tables_step_and_clamp);
    RUN_TEST(test_popup_frames);
    RUN_TEST(test_proc_level_adjust_sends_both_levels);
    RUN_TEST(test_detent_waits_for_a_popup_switch_under_the_lock);
    RUN_TEST(test_ui_timeout_dismisses_without_applying);
    RUN_TEST(test_if_shift_follows_radio_range);
    RUN_TEST(test_if_shift_reset_centres_on_cw_pitch);
    RUN_TEST(test_receiver_level_opens_at_the_cached_value);
    RUN_TEST(test_receiver_level_clamps_the_cached_value);
    RUN_TEST(test_receiver_level_needs_its_function);
    RUN_TEST(test_display_query_opens_the_receiver_level);
    RUN_TEST(test_display_query_refused_answers_the_value);
    RUN_TEST(test_display_query_keeps_an_open_receiver_level);
    RUN_TEST(test_display_query_replaces_another_popup);
    RUN_TEST(test_popup_reads_an_unknown_level);
    RUN_TEST(test_nr_level_answer_leaves_a_turned_or_other_popup);
    RUN_TEST(test_cut_index_maxima_per_mode);
    RUN_TEST(test_cut_steps_stop_at_the_mode_maximum);
    RUN_TEST(test_cut_step_from_above_the_maximum_starts_at_the_maximum);
    RUN_TEST(test_ssb_low_cut_maximum_follows_the_filter_menu);
    RUN_TEST(test_fm_narrow_toggles_only_in_fm);
    RUN_TEST(test_fm_narrow_reads_the_radio_before_the_first_toggle);
    RUN_TEST(test_mode_change_drops_cached_cuts);
    RUN_TEST(test_data_mode_change_drops_cached_cuts);
    RUN_TEST(test_entering_fm_reads_fw_after_setting_the_mode);
    RUN_TEST(test_filter_width_is_reread_after_a_visit_to_fm);
}
