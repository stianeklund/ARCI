#include "PanelUiController.h"
#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include "CwIfShift.h"
#include "DisplaySink.h"
#include "ParserUtils.h"
#include "RadioManager.h"
#include "UICommandHandler.h"
#include "esp_log.h"
#include "esp_timer.h"

namespace radio
{
    namespace
    {
        constexpr int MODE_CW = 3;
        constexpr int MODE_FM = 4;
        constexpr int MODE_FSK = 6;
        constexpr int MODE_CW_R = 7;
        constexpr int MODE_FSK_R = 9;

        // FW takes the bandwidth in Hz, not a table index.
        constexpr std::array<int, 14> CW_BANDWIDTHS_HZ{50,  80,  100, 150,  200,  250,  300,
                                                       400, 500, 600, 1000, 1500, 2000, 2500};
        constexpr std::array<int, 4> FSK_BANDWIDTHS_HZ{250, 500, 1000, 1500};

        template <size_t N>
        int stepTable(const std::array<int, N> &table, const int currentHz, const int delta)
        {
            const auto it = std::find(table.begin(), table.end(), currentHz);
            const int index = it == table.end() ? 0 : static_cast<int>(it - table.begin());
            return table[std::clamp(index + delta, 0, static_cast<int>(N) - 1)];
        }

        bool isCw(const int mode) { return mode == MODE_CW || mode == MODE_CW_R; }
    } // namespace

    PanelUiController::PanelUiController(RadioManager &rm, RadioState &state, DisplaySink &display) :
        rm_(rm), state_(state), display_(display)
    {
    }

    int PanelUiController::steppedValue(const int current, const int delta, const int step, const int minValue,
                                        const int maxValue)
    {
        return std::clamp(current + delta * step, minValue, maxValue);
    }

    int PanelUiController::stepCwBandwidthHz(const int currentHz, const int delta)
    {
        return stepTable(CW_BANDWIDTHS_HZ, currentHz, delta);
    }

    int PanelUiController::stepFskBandwidthHz(const int currentHz, const int delta)
    {
        return stepTable(FSK_BANDWIDTHS_HZ, currentHz, delta);
    }

    std::string PanelUiController::popupFrame(const UIControl control, const int value)
    {
        switch (control)
        {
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

    void PanelUiController::enter(const UIControl control, const int initialValue, const int minValue,
                                  const int maxValue, const int stepSize, const uint64_t timeoutUs)
    {
        const auto lock = rm_.lockDispatch();
        if (!lock.owns_lock())
        {
            return;
        }

        auto &ui = state_.uiState;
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

        ESP_LOGI(TAG, "Entering UI mode: control=%d, value=%d, range=[%d-%d], step=%d, timeout=%llums",
                 static_cast<int>(control), initialValue, minValue, maxValue, stepSize, timeout / 1000);

        // Controls without a value frame show the generic menu-active overlay.
        const std::string frame = popupFrame(control, initialValue);
        showOnDisplay(frame.empty() ? UICommandHandler::formatUIMN(true) : frame);
    }

    void PanelUiController::exit(const bool applyValue)
    {
        const auto lock = rm_.lockDispatch();
        if (!lock.owns_lock())
        {
            return;
        }

        auto &ui = state_.uiState;
        if (!ui.isActive())
        {
            return;
        }

        const UIControl control = ui.getActiveControl();
        const int value = ui.currentValue.load();
        ESP_LOGI(TAG, "Exiting UI mode: control=%d, value=%d, apply=%s", static_cast<int>(control), value,
                 applyValue ? "yes" : "no");

        if (applyValue)
        {
            // Only the controls that apply on confirm; every other control was applied
            // on each detent in adjust().
            char cmd[16];
            cmd[0] = '\0';
            switch (control)
            {
            case UIControl::CarrierLevel:
                std::snprintf(cmd, sizeof(cmd), "ML%03d;", value);
                break;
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
            if (cmd[0] != '\0')
            {
                dispatchPanel(cmd);
            }
        }

        ui.clear();
        showOnDisplay(UICommandHandler::formatUIMN(false));
    }

    int PanelUiController::adjust(const int delta)
    {
        const auto lock = rm_.lockDispatch();
        if (!lock.owns_lock())
        {
            return 0;
        }

        auto &ui = state_.uiState;
        if (!ui.isActive())
        {
            return 0;
        }

        // One consistent read: the control, range, step and value of the same popup.
        const UIControl control = ui.getActiveControl();
        const int step = ui.stepSize.load();
        const int current = ui.currentValue.load();
        const int newValue = steppedValue(current, delta, step, ui.minValue.load(), ui.maxValue.load());
        if (newValue == current)
        {
            return newValue;
        }

        ui.currentValue.store(static_cast<int16_t>(newValue));
        ui.lastUpdateTime.store(esp_timer_get_time());
        ESP_LOGI(TAG, "UI value adjusted: %d -> %d (delta=%d, step=%d)", current, newValue, delta, step);

        // DATA and PROC are mutually exclusive: switch PROC off before DA1 so the radio
        // is never commanded into both.
        if (control == UIControl::DataMode && newValue == 1 && state_.processor.load())
        {
            dispatchPanel("PR0;");
        }

        if (const std::string frame = popupFrame(control, newValue); !frame.empty())
        {
            showOnDisplay(frame);
        }

        // Controls applied live, for real-time feedback. CarrierLevel applies on confirm.
        char cmd[16];
        cmd[0] = '\0';
        switch (control)
        {
        case UIControl::Power:
            state_.transmitPower = newValue;
            std::snprintf(cmd, sizeof(cmd), "PC%03d;", newValue);
            break;
        case UIControl::NrLevel:
            state_.nr1Level = newValue;
            std::snprintf(cmd, sizeof(cmd), "RL%02d;", newValue);
            break;
        case UIControl::Nr2Speed:
            state_.nr2Speed = newValue;
            std::snprintf(cmd, sizeof(cmd), "RL%02d;", newValue);
            break;
        case UIControl::NbLevel:
            std::snprintf(cmd, sizeof(cmd), "NL%03d;", newValue);
            break;
        case UIControl::ProcInputLevel:
            // PL carries both levels; the other one is read under the same lock.
            state_.speechProcessorInLevel = newValue;
            std::snprintf(cmd, sizeof(cmd), "PL%03d%03d;", newValue, state_.speechProcessorOutLevel.load());
            break;
        case UIControl::ProcOutputLevel:
            state_.speechProcessorOutLevel = newValue;
            std::snprintf(cmd, sizeof(cmd), "PL%03d%03d;", state_.speechProcessorInLevel.load(), newValue);
            break;
        case UIControl::DataMode:
            std::snprintf(cmd, sizeof(cmd), "DA%d;", newValue);
            break;
        case UIControl::NotchFrequency:
            state_.manualNotchFrequency = newValue;
            std::snprintf(cmd, sizeof(cmd), "BP%03d;", newValue);
            break;
        case UIControl::IfShift:
            state_.ifShiftValue.store(newValue);
            std::snprintf(cmd, sizeof(cmd), "IS %04d;", newValue);
            break;
        case UIControl::RitXitOffset:
        {
            // RU/RD are relative steps (spec): the handler adds the step to ritXitOffset
            // and forwards it, so dispatch only the clamped change.
            const int appliedDelta = newValue - current;
            std::snprintf(cmd, sizeof(cmd), "%s%05d;", appliedDelta > 0 ? "RU" : "RD", std::abs(appliedDelta));
            break;
        }
        case UIControl::KeyingSpeed:
            state_.keyingSpeed = newValue;
            std::snprintf(cmd, sizeof(cmd), "KS%03d;", newValue);
            break;
        case UIControl::CwCarrierLevel:
            state_.carrierLevel = newValue;
            std::snprintf(cmd, sizeof(cmd), "CG%03d;", newValue);
            break;
        default:
            break;
        }
        if (cmd[0] != '\0')
        {
            dispatchPanel(cmd);
        }
        return newValue;
    }

    void PanelUiController::checkTimeout(const uint64_t nowUs)
    {
        // Polled every 50 ms: skip the lock while no popup is open.
        if (!state_.uiState.isActive())
        {
            return;
        }

        const auto lock = rm_.lockDispatch();
        if (!lock.owns_lock())
        {
            return;
        }
        if (state_.uiState.isTimedOut(nowUs))
        {
            ESP_LOGI(TAG, "UI mode timed out - dismissing without applying");
            exit(false);
        }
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
        if (!lock.owns_lock())
        {
            return;
        }

        // The radio's answer updates the cached width. LSB/USB/AM use setHighCut/setLowCut.
        const int mode = state_.mode.load();
        int width = -1;
        if (isCw(mode))
        {
            width = stepCwBandwidthHz(state_.dspFilterBandwidth.load(), delta);
        }
        else if (mode == MODE_FSK || mode == MODE_FSK_R)
        {
            width = stepFskBandwidthHz(state_.dspFilterBandwidth.load(), delta);
        }
        else if (mode == MODE_FM)
        {
            // FW0000 normal, FW0001 narrow.
            width = state_.fmNarrowMode.load();
            if (delta > 0 && width == 1)
            {
                width = 0;
            }
            if (delta < 0 && width == 0)
            {
                width = 1;
            }
        }
        if (width < 0)
        {
            return;
        }

        char cmd[16];
        std::snprintf(cmd, sizeof(cmd), "FW%04d;", width);
        dispatchPanel(cmd);
    }

    void PanelUiController::setIfShift(const int valueHz)
    {
        const auto lock = rm_.lockDispatch();
        if (!lock.owns_lock())
        {
            return;
        }

        const int mode = state_.mode.load();
        if (!isCw(mode))
        {
            ESP_LOGW(TAG, "IF Shift only available in CW/CW-R modes (current mode: %d)", mode);
            return;
        }

        const int value = cat::cw_if_shift::effectiveHz(valueHz);
        char cmd[16];
        std::snprintf(cmd, sizeof(cmd), "IS %04d;", value);
        dispatchPanel(cmd);

        // Transient IF-shift popup: refresh it while open, else open it with a short timeout.
        auto &ui = state_.uiState;
        if (ui.isActive() && ui.getActiveControl() == UIControl::IfShift)
        {
            ui.currentValue.store(static_cast<int16_t>(value));
            ui.lastUpdateTime.store(esp_timer_get_time());
            showOnDisplay(UICommandHandler::formatUIIS(value));
        }
        else
        {
            enter(UIControl::IfShift, value, cat::cw_if_shift::kMinHz, cat::cw_if_shift::kMaxHz,
                  cat::cw_if_shift::kStepHz, UIState::UI_TIMEOUT_SHORT_US);
        }
    }

    void PanelUiController::resetIfShift()
    {
        const auto lock = rm_.lockDispatch();
        if (!lock.owns_lock())
        {
            return;
        }
        if (!isCw(state_.mode.load()))
        {
            return;
        }
        // Centre the passband on the CW pitch (EX040, cached by the EX sweep). Before
        // the sweep has read it, use the middle of the shift range.
        int targetHz = cat::cw_if_shift::kMidHz;
        const std::string_view pitchSetting = rm_.getExtendedMenuState().getValue("040");
        if (const auto setting = cat::ParserUtils::parseNumber<int>(pitchSetting))
        {
            targetHz = cat::cw_if_shift::pitchHzFromMenu040(*setting).value_or(targetHz);
        }
        char cmd[16];
        std::snprintf(cmd, sizeof(cmd), "IS %04d;", targetHz);
        dispatchPanel(cmd);
    }

    void PanelUiController::setHighCut(const int delta)
    {
        stepCut("SH", state_.receiveHighCut, delta);
    }

    void PanelUiController::setLowCut(const int delta)
    {
        stepCut("SL", state_.receiveLowCut, delta);
    }

    void PanelUiController::stepCut(const char *prefix, const std::atomic<int> &current, const int delta)
    {
        const auto lock = rm_.lockDispatch();
        if (!lock.owns_lock())
        {
            return;
        }

        char cmd[16];
        if (state_.commandCache.get(prefix) == 0)
        {
            // Never read: 0 is not the radio's value. Query it; this move changes nothing.
            ESP_LOGD(TAG, "%s not initialized - querying radio before adjustment", prefix);
            std::snprintf(cmd, sizeof(cmd), "%s;", prefix);
            dispatchPanel(cmd);
            return;
        }

        // Indices 0-99 map to per-mode frequency tables; the radio clamps an index that
        // is not valid in the current mode, so a boundary can take more than one move.
        const int from = current.load();
        const int to = std::clamp(from + delta, 0, 99);
        std::snprintf(cmd, sizeof(cmd), "%s%02d;", prefix, to);
        dispatchPanel(cmd);
        ESP_LOGD(TAG, "%s: %d + %d = %d", prefix, from, delta, to);
    }

} // namespace radio
