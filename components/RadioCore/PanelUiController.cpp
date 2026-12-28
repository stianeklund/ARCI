#include "PanelUiController.h"
#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include "CwIfShift.h"
#include "DisplaySink.h"
#include "MultiMenu.h"
#include "ParserUtils.h"
#include "RadioManager.h"
#include "UICommandHandler.h"
#include "esp_log.h"
#include "esp_timer.h"

namespace radio {
namespace {
constexpr int MODE_CW = 3;
constexpr int MODE_FM = 4;
constexpr int MODE_LSB = 1;
constexpr int MODE_USB = 2;
constexpr int MODE_AM = 5;
constexpr int MODE_FSK = 6;
constexpr int MODE_CW_R = 7;
constexpr int MODE_FSK_R = 9;

// FW takes the bandwidth in Hz, not a table index.
constexpr std::array<int, 14> CW_BANDWIDTHS_HZ{50, 80, 100, 150, 200, 250, 300, 400, 500, 600, 1000, 1500, 2000, 2500};
constexpr std::array<int, 4> FSK_BANDWIDTHS_HZ{250, 500, 1000, 1500};

// Last index of the SH/SL tables (TS-590SG command reference).
constexpr int AM_CUT_MAX = 3;         // SH and SL
constexpr int HIGH_CUT_MAX = 13;      // SH in SSB and FM; also the SSB shift table
constexpr int LOW_CUT_MAX = 11;       // SL in SSB and FM
constexpr int SSB_WIDTH_MAX = 13;     // SL as width

// Factory defaults as table indexes (TS-590SG manual, "Changing the DSP filter bandwidth").
struct Cuts {
    int high; // SH
    int low;  // SL
};
constexpr Cuts AM_DEFAULT{3, 1};               // 5000 and 100 Hz
constexpr Cuts SSB_DEFAULT{8, 4};              // 2600 and 300 Hz
constexpr Cuts SSB_WIDTH_SHIFT_DEFAULT{5, 13}; // shift 1500 Hz, width 2500 Hz

constexpr int RIT_XIT_LIMIT_HZ = 9999;
constexpr int RIT_XIT_STEP_HZ = 10;

// Clicks closer together than this count for more in adjustFine().
constexpr uint64_t FAST_CLICK_US = 125'000;     // 8 clicks a second
constexpr uint64_t VERY_FAST_CLICK_US = 65'000; // about 15 clicks a second

// Wide ranges that need many clicks from end to end.
constexpr bool speedsUp(const UIControl control)
{
    return control == UIControl::Power || control == UIControl::CwCarrierLevel ||
           control == UIControl::NotchFrequency || control == UIControl::ProcInputLevel ||
           control == UIControl::ProcOutputLevel;
}

// PL levels read 0 before the first PL answer; show 50 until it arrives.
int procLevelOrDefault(const int level)
{
    return level == 0 ? 50 : level;
}

template <size_t N>
int stepTable(const std::array<int, N> &table, const int currentHz, const int delta)
{
    const auto it = std::find(table.begin(), table.end(), currentHz);
    const int index = it == table.end() ? 0 : static_cast<int>(it - table.begin());
    return table[std::clamp(index + delta, 0, static_cast<int>(N) - 1)];
}

bool isCw(const int mode)
{
    return mode == MODE_CW || mode == MODE_CW_R;
}
} // namespace

PanelUiController::PanelUiController(RadioManager &rm, RadioState &state, DisplaySink &display)
    : rm_(rm), state_(state), display_(display)
{}

int PanelUiController::steppedValue(const int current, const int delta, const int step, const int minValue,
                                    const int maxValue)
{
    return std::clamp(current + delta * step, minValue, maxValue);
}

int PanelUiController::speedUp(const uint64_t sinceLastClickUs)
{
    if (sinceLastClickUs < VERY_FAST_CLICK_US) {
        return 5;
    }
    return sinceLastClickUs < FAST_CLICK_US ? 2 : 1;
}

int PanelUiController::stepCwBandwidthHz(const int currentHz, const int delta)
{
    return stepTable(CW_BANDWIDTHS_HZ, currentHz, delta);
}

int PanelUiController::stepFskBandwidthHz(const int currentHz, const int delta)
{
    return stepTable(FSK_BANDWIDTHS_HZ, currentHz, delta);
}

int PanelUiController::maxCutIndex(const FilterCut cut, const int mode, const bool widthShift)
{
    if (mode == MODE_AM) {
        return AM_CUT_MAX;
    }
    if (cut == FilterCut::High) {
        return HIGH_CUT_MAX;
    }
    return mode != MODE_FM && widthShift ? SSB_WIDTH_MAX : LOW_CUT_MAX;
}

std::string PanelUiController::popupFrame(const UIControl control, const int value)
{
    switch (control) {
    case UIControl::Power:
        return UICommandHandler::formatUIPC(value);
    case UIControl::CarrierLevel:
        return UICommandHandler::formatUIML(value);
    case UIControl::CwCarrierLevel:
        return UICommandHandler::formatUICG(value);
    case UIControl::NrLevel:
        return UICommandHandler::formatUIRL(value);
    case UIControl::Nr2Speed:
        return UICommandHandler::formatUIRS(value);
    case UIControl::NbLevel:
        return UICommandHandler::formatUINL(value);
    case UIControl::ProcInputLevel:
        return UICommandHandler::formatUIPI(value);
    case UIControl::ProcOutputLevel:
        return UICommandHandler::formatUIPO(value);
    case UIControl::DataMode:
        return UICommandHandler::formatUIDA(value);
    case UIControl::NotchFrequency:
        return UICommandHandler::formatUINF(value);
    case UIControl::IfShift:
        return UICommandHandler::formatUIIS(value);
    case UIControl::RitXitOffset:
        return UICommandHandler::formatUIRI(value);
    case UIControl::KeyingSpeed:
        return UICommandHandler::formatUIKS(value);
    default:
        return {};
    }
}

void PanelUiController::dispatchPanel(const std::string_view frame) const
{
    (void)rm_.dispatchMessage(rm_.getPanelCATHandler(), frame);
}

void PanelUiController::showOnDisplay(const std::string_view frame) const
{
    ESP_LOGD(TAG, "UI frame to display: %.*s", static_cast<int>(frame.size()), frame.data());
    (void)display_.sendMessage(frame);
}

// =============================================================================
// Popups
// =============================================================================

void PanelUiController::enter(const UIControl control, const int initialValue, const int minValue, const int maxValue,
                              const int stepSize, const uint64_t timeoutUs)
{
    const auto lock = rm_.lockDispatch();
    if (!lock.owns_lock()) {
        return;
    }

    // ReSharper disable once CppUseStructuredBinding
    auto &ui = uiState_;
    const uint64_t now = esp_timer_get_time();
    const uint64_t timeout = timeoutUs > 0 ? timeoutUs : UIState::UI_TIMEOUT_DEFAULT_US;

    ui.activeControl.store(static_cast<uint8_t>(control));
    ui.currentValue.store(static_cast<int16_t>(initialValue));
    ui.minValue.store(static_cast<int16_t>(minValue));
    ui.maxValue.store(static_cast<int16_t>(maxValue));
    ui.stepSize.store(static_cast<int16_t>(stepSize));
    ui.activationTime.store(now);
    ui.lastUpdateTime.store(now);
    ui.timeoutUs.store(timeout);
    if (multi_menu::isItem(control)) {
        lastItem() = control;
    }

    ESP_LOGI(TAG, "Entering UI mode: control=%d, value=%d, range=[%d-%d], step=%d, timeout=%llums",
             static_cast<int>(control), initialValue, minValue, maxValue, stepSize, timeout / 1000);

    // Controls without a value frame show the generic menu-active overlay.
    const std::string frame = popupFrame(control, initialValue);
    showOnDisplay(frame.empty() ? UICommandHandler::formatUIMN(true) : frame);
}

bool PanelUiController::openItem(const UIControl control)
{
    const auto lock = rm_.lockDispatch();
    if (!lock.owns_lock()) {
        return false;
    }

    // Read on every open: the radio does not report a change of these on its own panel or
    // with the band or mode, and CG is not part of the boot read.
    const auto open = [this, control](const char *read, const int cached, const int minValue, const int maxValue,
                                      const int step) {
        enter(control, std::clamp(cached, minValue, maxValue), minValue, maxValue, step,
              UIState::UI_TIMEOUT_DEFAULT_US);
        rm_.sendRawRadioCommand(read);
        return true;
    };
    const auto &tx = state_.tx;
    switch (control) {
    case UIControl::Power:
        return open("PC;", tx.transmitPower.load(), 5, 100, 5);
    case UIControl::CarrierLevel:
        return open("ML;", tx.txMonitorLevel.load(), 0, 20, 1);
    case UIControl::CwCarrierLevel:
        return open("CG;", tx.carrierLevel.load(), 0, 100, 1);
    case UIControl::KeyingSpeed:
        return open("KS;", state_.cw.keyingSpeed.load(), 4, 60, 1);
    case UIControl::ProcInputLevel:
        return open("PL;", procLevelOrDefault(tx.speechProcessorInLevel.load()), 0, 100, 1);
    case UIControl::ProcOutputLevel:
        return open("PL;", procLevelOrDefault(tx.speechProcessorOutLevel.load()), 0, 100, 1);
    case UIControl::RitXitOffset:
        // The offset comes with every IF answer.
        enter(control,
              std::clamp(static_cast<int>(state_.vfo.ritXitOffset.load()), -RIT_XIT_LIMIT_HZ, RIT_XIT_LIMIT_HZ),
              -RIT_XIT_LIMIT_HZ, RIT_XIT_LIMIT_HZ, RIT_XIT_STEP_HZ, UIState::UI_TIMEOUT_DEFAULT_US);
        return true;
    default:
        return openReceiverLevel(control);
    }
}

bool PanelUiController::openReceiverLevel(const UIControl control)
{
    const auto lock = rm_.lockDispatch();
    if (!lock.owns_lock()) {
        return false;
    }

    const auto &rx = state_.rx;
    const auto open = [this, control](const char *prefix, const int cached, const int minValue, const int maxValue) {
        enter(control, std::clamp(cached, minValue, maxValue), minValue, maxValue, 1, UIState::UI_TIMEOUT_DEFAULT_US);
        // Unknown when the boot read got no answer. RL also after every NR change: the radio
        // does not report it then, and refuses the read while NR is off. Read it now; the
        // answer reaches correctUnturned().
        if (state_.commandCache.get(prefix) == 0) {
            char cmd[16];
            std::snprintf(cmd, sizeof(cmd), "%s;", prefix);
            rm_.sendRawRadioCommand(cmd);
        }
        return true;
    };
    switch (control) {
    case UIControl::NrLevel:
        return rx.noiseReductionMode.load() == 1 && open("RL", rx.nr1Level.load(), 1, 10);
    case UIControl::Nr2Speed:
        // SPAC speed: 0-9 is 2-20 ms.
        return rx.noiseReductionMode.load() == 2 && open("RL", rx.nr2Speed.load(), 0, 9);
    case UIControl::NbLevel:
        return rx.noiseBlanker.load() != 0 && open("NL", rx.noiseBlankerLevel.load(), 1, 10);
    case UIControl::NotchFrequency:
        // BP acts in Manual Notch only.
        return rx.notchFilterMode.load() == 2 && open("BP", rx.manualNotchFrequency.load(), 0, 127);
    default:
        return false;
    }
}

// enter() sets both times equal; the first detent moves lastUpdateTime on.
bool PanelUiController::isUnturned() const
{
    return uiState_.lastUpdateTime.load() == uiState_.activationTime.load();
}

void PanelUiController::correctUnturned(const UIControl control, const int value)
{
    const auto lock = rm_.lockDispatch();
    if (!lock.owns_lock()) {
        return;
    }

    auto &ui = uiState_;
    if (!ui.isActive() || ui.getActiveControl() != control || !isUnturned()) {
        return;
    }
    const int corrected = std::clamp(value, static_cast<int>(ui.minValue.load()), static_cast<int>(ui.maxValue.load()));
    if (corrected != ui.currentValue.load()) {
        ui.currentValue.store(static_cast<int16_t>(corrected));
        showOnDisplay(popupFrame(control, corrected));
    }
}

void PanelUiController::exit(const bool applyValue)
{
    const auto lock = rm_.lockDispatch();
    if (!lock.owns_lock()) {
        return;
    }

    auto &ui = uiState_;
    if (!ui.isActive()) {
        return;
    }

    const UIControl control = ui.getActiveControl();
    const int value = ui.currentValue.load();
    ESP_LOGI(TAG, "Exiting UI mode: control=%d, value=%d, apply=%s", static_cast<int>(control), value,
             applyValue ? "yes" : "no");

    if (applyValue) {
        // Only the controls that apply on confirm; every other control was applied
        // on each detent in adjust().
        char cmd[16];
        cmd[0] = '\0';
        switch (control) {
        case UIControl::AfGain:
            std::snprintf(cmd, sizeof(cmd), "AG0%03d;", value);
            break;
        case UIControl::RfGain:
            std::snprintf(cmd, sizeof(cmd), "RG%03d;", value);
            break;
        case UIControl::MicGain:
            std::snprintf(cmd, sizeof(cmd), "MG%03d;", value);
            break;
        default:
            break;
        }
        if (cmd[0] != '\0') {
            dispatchPanel(cmd);
        }
    }

    ui.clear();
    showOnDisplay(UICommandHandler::formatUIMN(false));
}

int PanelUiController::adjust(const int delta)
{
    const auto lock = rm_.lockDispatch();
    if (!lock.owns_lock() || !uiState_.isActive()) {
        return 0;
    }
    return turn(delta, uiState_.stepSize.load());
}

int PanelUiController::adjustFine(const int delta)
{
    const auto lock = rm_.lockDispatch();
    if (!lock.owns_lock() || !uiState_.isActive()) {
        return 0;
    }

    const auto &ui = uiState_;
    const UIControl control = ui.getActiveControl();
    // With EX054 (Power Fine) off the radio rounds PC down to a multiple of 5 W.
    const bool powerFine = rm_.getExtendedMenuState().intValue("054") == 1;
    if (!speedsUp(control) || (control == UIControl::Power && !powerFine)) {
        return turn(delta, ui.stepSize.load());
    }
    const int factor = isUnturned() ? 1 : speedUp(esp_timer_get_time() - ui.lastUpdateTime.load());
    return turn(delta * factor, 1);
}

// Moves the open popup's value by delta steps and sends it. The caller holds the lock.
int PanelUiController::turn(const int delta, const int step)
{
    auto &ui = uiState_;
    ui.lastUpdateTime.store(esp_timer_get_time());

    // One consistent read: the control, range and value of the same popup.
    const UIControl control = ui.getActiveControl();
    const int current = ui.currentValue.load();
    const int newValue = steppedValue(current, delta, step, ui.minValue.load(), ui.maxValue.load());
    if (newValue == current) {
        return newValue;
    }

    ui.currentValue.store(static_cast<int16_t>(newValue));
    ESP_LOGI(TAG, "UI value adjusted: %d -> %d (delta=%d, step=%d)", current, newValue, delta, step);

    // DATA and PROC are mutually exclusive: switch PROC off before DA1 so the radio
    // is never commanded into both.
    if (control == UIControl::DataMode && newValue == 1 && state_.tx.processor.load()) {
        dispatchPanel("PR0;");
    }

    if (const std::string frame = popupFrame(control, newValue); !frame.empty()) {
        showOnDisplay(frame);
    }

    // Controls applied live, for real-time feedback.
    char cmd[16];
    cmd[0] = '\0';
    switch (control) {
    case UIControl::Power:
        state_.tx.transmitPower = newValue;
        std::snprintf(cmd, sizeof(cmd), "PC%03d;", newValue);
        break;
    case UIControl::CarrierLevel:
        std::snprintf(cmd, sizeof(cmd), "ML%03d;", newValue);
        break;
    case UIControl::NrLevel:
        state_.rx.nr1Level = newValue;
        std::snprintf(cmd, sizeof(cmd), "RL%02d;", newValue);
        break;
    case UIControl::Nr2Speed:
        state_.rx.nr2Speed = newValue;
        std::snprintf(cmd, sizeof(cmd), "RL%02d;", newValue);
        break;
    case UIControl::NbLevel:
        std::snprintf(cmd, sizeof(cmd), "NL%03d;", newValue);
        break;
    case UIControl::ProcInputLevel:
        // PL carries both levels; the other one is read under the same lock.
        state_.tx.speechProcessorInLevel = newValue;
        std::snprintf(cmd, sizeof(cmd), "PL%03d%03d;", newValue, state_.tx.speechProcessorOutLevel.load());
        break;
    case UIControl::ProcOutputLevel:
        state_.tx.speechProcessorOutLevel = newValue;
        std::snprintf(cmd, sizeof(cmd), "PL%03d%03d;", state_.tx.speechProcessorInLevel.load(), newValue);
        break;
    case UIControl::DataMode:
        std::snprintf(cmd, sizeof(cmd), "DA%d;", newValue);
        break;
    case UIControl::NotchFrequency:
        state_.rx.manualNotchFrequency = newValue;
        std::snprintf(cmd, sizeof(cmd), "BP%03d;", newValue);
        break;
    case UIControl::IfShift:
        state_.rx.ifShiftValue.store(newValue);
        std::snprintf(cmd, sizeof(cmd), "IS %04d;", newValue);
        break;
    case UIControl::RitXitOffset: {
        // RU/RD are relative steps (spec): the handler adds the step to ritXitOffset
        // and forwards it, so dispatch only the clamped change.
        const int appliedDelta = newValue - current;
        std::snprintf(cmd, sizeof(cmd), "%s%05d;", appliedDelta > 0 ? "RU" : "RD", std::abs(appliedDelta));
        break;
    }
    case UIControl::KeyingSpeed:
        state_.cw.keyingSpeed = newValue;
        std::snprintf(cmd, sizeof(cmd), "KS%03d;", newValue);
        break;
    case UIControl::CwCarrierLevel:
        state_.tx.carrierLevel = newValue;
        std::snprintf(cmd, sizeof(cmd), "CG%03d;", newValue);
        break;
    default:
        break;
    }
    if (cmd[0] != '\0') {
        dispatchPanel(cmd);
    }
    return newValue;
}

void PanelUiController::checkTimeout(const uint64_t nowUs)
{
    // Polled every 50 ms: skip the lock while no popup is open.
    if (!uiState_.isActive()) {
        return;
    }

    const auto lock = rm_.lockDispatch();
    if (!lock.owns_lock()) {
        return;
    }
    if (uiState_.isTimedOut(nowUs)) {
        ESP_LOGI(TAG, "UI mode timed out - dismissing without applying");
        exit(false);
    }
}

// =============================================================================
// MULTI menu on the SHIFT/WIDTH knob
// =============================================================================

bool PanelUiController::isMultiOpen() const
{
    const UIControl control = uiState_.getActiveControl();
    return control != UIControl::None && control != UIControl::IfShift && control != UIControl::RitXitOffset;
}

UIControl &PanelUiController::lastItem()
{
    return isCw(state_.vfo.mode.load()) ? lastCwItem_ : lastItem_;
}

void PanelUiController::openMulti()
{
    const auto lock = rm_.lockDispatch();
    if (lock.owns_lock()) {
        openItem(multi_menu::openingItem(lastItem(), state_));
    }
}

void PanelUiController::selectItem(const int delta)
{
    const auto lock = rm_.lockDispatch();
    if (lock.owns_lock() && isMultiOpen()) {
        openItem(multi_menu::step(uiState_.getActiveControl(), delta, state_));
    }
}

void PanelUiController::adjustRitXit(const int delta)
{
    const auto lock = rm_.lockDispatch();
    if (!lock.owns_lock()) {
        return;
    }

    auto &ui = uiState_;
    if (ui.getActiveControl() == UIControl::RitXitOffset) {
        // The offset can also change at the radio or from a CAT client.
        ui.currentValue.store(static_cast<int16_t>(state_.vfo.ritXitOffset.load()));
    } else {
        openItem(UIControl::RitXitOffset);
        ui.timeoutUs.store(UIState::UI_TIMEOUT_SHORT_US);
    }
    adjust(delta);
}

// =============================================================================
// Panel adjustments
// =============================================================================

void PanelUiController::setAfGain(const int gain)
{
    // AGP1P2P2P2; P1 = 0, P2 = 000-255.
    char cmd[16];
    std::snprintf(cmd, sizeof(cmd), "AG0%03d;", std::clamp(gain, 0, 255));
    dispatchPanel(cmd);
}

void PanelUiController::setRfGain(const int gain)
{
    char cmd[16];
    std::snprintf(cmd, sizeof(cmd), "RG%03d;", std::clamp(gain, 0, 255));
    dispatchPanel(cmd);
}

void PanelUiController::setFilterWidth(const int delta)
{
    const auto lock = rm_.lockDispatch();
    if (!lock.owns_lock()) {
        return;
    }

    // The radio's answer updates the cached width. SSB, AM and FM use setHighCut/setLowCut.
    const int8_t mode = state_.vfo.mode.load();
    const bool cw = isCw(mode);
    if (!cw && mode != MODE_FSK && mode != MODE_FSK_R) {
        return;
    }
    if (state_.commandCache.get("FW") == 0) {
        // Not read since the mode changed: query it; this move changes nothing.
        dispatchPanel("FW;");
        return;
    }
    const int current = state_.rx.dspFilterBandwidth.load();
    const int width = cw ? stepCwBandwidthHz(current, delta) : stepFskBandwidthHz(current, delta);

    char cmd[16];
    std::snprintf(cmd, sizeof(cmd), "FW%04d;", width);
    dispatchPanel(cmd);
}

void PanelUiController::toggleFmNarrow()
{
    const auto lock = rm_.lockDispatch();
    if (!lock.owns_lock() || state_.vfo.mode.load() != MODE_FM) {
        return;
    }
    if (state_.commandCache.get("FW") == 0) {
        // Not read since the mode changed: query it; this press changes nothing.
        dispatchPanel("FW;");
        return;
    }
    // In FM, FW is a flag: 0 normal, 1 narrow.
    dispatchPanel(state_.rx.dspFilterBandwidth.load() == 1 ? "FW0000;" : "FW0001;");
}

void PanelUiController::setIfShift(const int valueHz)
{
    const auto lock = rm_.lockDispatch();
    if (!lock.owns_lock()) {
        return;
    }

    if (const int8_t mode = state_.vfo.mode.load(); !isCw(mode)) {
        ESP_LOGW(TAG, "IF Shift only available in CW/CW-R modes (current mode: %d)", mode);
        return;
    }

    const int value = cat::cw_if_shift::effectiveHz(valueHz);
    char cmd[16];
    std::snprintf(cmd, sizeof(cmd), "IS %04d;", value);
    dispatchPanel(cmd);

    // Transient IF-shift popup: refresh it while open, else open it with a short timeout.
    if (auto &ui = uiState_; ui.isActive() && ui.getActiveControl() == UIControl::IfShift) {
        ui.currentValue.store(static_cast<int16_t>(value));
        ui.lastUpdateTime.store(esp_timer_get_time());
        showOnDisplay(UICommandHandler::formatUIIS(value));
    } else {
        enter(UIControl::IfShift, value, cat::cw_if_shift::kMinHz, cat::cw_if_shift::kMaxHz, cat::cw_if_shift::kStepHz,
              UIState::UI_TIMEOUT_SHORT_US);
    }
}

void PanelUiController::resetIfShift()
{
    const auto lock = rm_.lockDispatch();
    if (!lock.owns_lock()) {
        return;
    }
    if (!isCw(state_.vfo.mode.load())) {
        return;
    }
    // Center the passband on the CW pitch (EX040, cached by the EX sweep). Before
    // the sweep has read it, use the middle of the shift range.
    int targetHz = cat::cw_if_shift::kMidHz;
    const std::string_view pitchSetting = rm_.getExtendedMenuState().getValue("040");
    if (const auto setting = cat::ParserUtils::parseNumber<int>(pitchSetting)) {
        targetHz = cat::cw_if_shift::pitchHzFromMenu040(*setting).value_or(targetHz);
    }
    char cmd[16];
    std::snprintf(cmd, sizeof(cmd), "IS %04d;", targetHz);
    dispatchPanel(cmd);
}

void PanelUiController::setHighCut(const int delta)
{
    stepCut(FilterCut::High, delta);
}

void PanelUiController::setLowCut(const int delta)
{
    stepCut(FilterCut::Low, delta);
}

void PanelUiController::resetCuts()
{
    const auto lock = rm_.lockDispatch();
    if (!lock.owns_lock()) {
        return;
    }

    const int mode = state_.vfo.mode.load();
    Cuts cuts = AM_DEFAULT;
    if (mode == MODE_LSB || mode == MODE_USB) {
        const std::optional<int> filterMenu = ssbFilterMenu();
        if (!filterMenu) {
            return; // The same index means different things in the two tables.
        }
        cuts = *filterMenu == 0 ? SSB_DEFAULT : SSB_WIDTH_SHIFT_DEFAULT;
    } else if (mode != MODE_AM) {
        return;
    }

    char cmd[16];
    std::snprintf(cmd, sizeof(cmd), "SH%02d;", cuts.high);
    dispatchPanel(cmd);
    std::snprintf(cmd, sizeof(cmd), "SL%02d;", cuts.low);
    dispatchPanel(cmd);
}

std::optional<int> PanelUiController::ssbFilterMenu() const
{
    return rm_.getExtendedMenuState().intValue(state_.vfo.dataMode.load() != 0 ? "029" : "028");
}

void PanelUiController::stepCut(const FilterCut cut, const int delta)
{
    const auto lock = rm_.lockDispatch();
    if (!lock.owns_lock()) {
        return;
    }

    const char *prefix = cut == FilterCut::High ? "SH" : "SL";
    char cmd[16];
    if (state_.commandCache.get(prefix) == 0) {
        // Never read: 0 is not the radio's value. Query it; this move changes nothing.
        ESP_LOGD(TAG, "%s not initialized - querying radio before adjustment", prefix);
        std::snprintf(cmd, sizeof(cmd), "%s;", prefix);
        dispatchPanel(cmd);
        return;
    }

    // A menu not read yet gets the longer width table; the radio clamps the excess.
    const bool widthShift = ssbFilterMenu() != 0;
    const int max = maxCutIndex(cut, state_.vfo.mode.load(), widthShift);

    // The set is cached as sent, so it must not leave the table. The cached index
    // can start above it, after a CAT client's set.
    const auto &current = cut == FilterCut::High ? state_.rx.receiveHighCut : state_.rx.receiveLowCut;
    const int from = std::min(current.load(), max);
    const int to = std::clamp(from + delta, 0, max);
    std::snprintf(cmd, sizeof(cmd), "%s%02d;", prefix, to);
    dispatchPanel(cmd);
    ESP_LOGD(TAG, "%s: %d + %d = %d", prefix, from, delta, to);
}

} // namespace radio
