#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include "RadioState.h"
#include "UIState.h"

namespace radio {
class RadioManager;
class DisplaySink;

/**
     * @brief Panel UI: the encoder-driven value popups (UIState) and the panel's gain,
     *        filter and IF-shift adjustments.
     *
     * Lock model (R6). UIState has one owner, this class, and one lock, the dispatch
     * lock. Every public method holds RadioManager::lockDispatch() across its UIState and
     * RadioState reads and the frames it dispatches, so a detent cannot combine one
     * control's value with another control's range, and a CAT set cannot land between
     * the read and the dispatch. UICommandHandler (display UIxx frames) changes UIState
     * as a dispatch handler, so it already runs under the same lock. The lock is
     * recursive: button handlers, encoder callbacks and dispatch handlers that already
     * hold it re-enter it. The UIState fields stay atomic so isActive() can be read
     * without the lock (a routing hint only; the method re-checks under the lock).
     *
     * Lock order: dispatch -> display UART, and dispatch -> wire -> enqueue. Nothing
     * here waits on another task. When the lock cannot be taken within 2 s the method
     * logs (lockDispatch) and does nothing.
     *
     * RadioManager owns it by value and forwards its public UI methods to it.
     */
class PanelUiController {
public:
    // rm: dispatch lock and panel dispatch. state: UIState and the cached values the
    // adjustments start from. display: popup frames.
    PanelUiController(RadioManager &rm, RadioState &state, DisplaySink &display);

    PanelUiController(const PanelUiController &) = delete;
    PanelUiController &operator=(const PanelUiController &) = delete;
    PanelUiController(PanelUiController &&) = delete;
    PanelUiController &operator=(PanelUiController &&) = delete;

    // === Popups ===

    // Opens (or replaces) the popup for control and shows its first value.
    // timeoutUs 0: UIState::UI_TIMEOUT_DEFAULT_US.
    void enter(UIControl control, int initialValue, int minValue, int maxValue, int stepSize, uint64_t timeoutUs);
    // Opens the popup of a MULTI item, or of the RIT/XIT offset, at its cached value and with
    // its own range. The value is read again as well; the answer reaches correctUnturned().
    // False, with nothing changed, for any other control and for a receiver level whose
    // function is off.
    bool openItem(UIControl control);
    // Opens the popup of a receiver level at its cached value: NR1 level, NR2 speed, NB
    // level or manual notch position. False, with nothing changed, for any other control
    // and while the radio function the level belongs to is not on.
    // A level the radio has not reported yet is read from it.
    bool openReceiverLevel(UIControl control);
    // The radio's own value for control: moves an open popup to it, unless the user has
    // already turned it.
    void correctUnturned(UIControl control, int value);
    // Closes the popup; applyValue sends the value of the controls that apply on
    // confirm (AG, RG, MG). The others were applied on every detent.
    void exit(bool applyValue);
    // One encoder move of delta detents in the popup's own step; restarts the popup
    // timeout, also at the end of the range. Returns the new clamped value, 0 when no
    // popup is open.
    int adjust(int delta);
    // Dismisses an open popup without applying once it is idle past its timeout.
    void checkTimeout(uint64_t nowUs);

    // === MULTI menu on the SHIFT/WIDTH knob ===

    // True while a popup is open that belongs to the menu. The IF-shift and RIT/XIT popups
    // do not: they only show what SHIFT does, and WIDTH must keep working beside them.
    bool isMultiOpen() const;
    // Opens the menu on the item shown last, however that one was opened. CW keeps its own
    // last item.
    void openMulti();
    // Moves the open menu delta items along (multi_menu::step).
    void selectItem(int delta);
    // As adjust(), in the finest step the radio takes, and larger when turned fast.
    int adjustFine(int delta);
    // Moves the RIT/XIT offset and shows it for a short time.
    void adjustRitXit(int delta);

    // === Panel adjustments (panel handler) ===

    void setAfGain(int gain);
    void setRfGain(int gain);
    // CW/CW-R and FSK/FSK-R only: steps the FW bandwidth table.
    void setFilterWidth(int delta);
    // FM only: switches between normal and narrow (FW0000 / FW0001).
    void toggleFmNarrow();
    // CW/CW-R only: IS to valueHz (0-9999) and the IF-shift popup (2 s timeout).
    void setIfShift(int valueHz);
    void resetIfShift();
    // SH/SL table index by delta, clamped to maxCutIndex(). The first move only
    // queries the radio when the value was never read (0 would be a wrong starting point).
    void setHighCut(int delta);
    void setLowCut(int delta);
    // SSB and AM only: both cuts, or width and shift, to the radio's factory defaults.
    void resetCuts();

    // === Pure helpers ===

    // SH (High) or SL (Low). In SSB with the filter menu set to width/shift they
    // carry the shift and the width.
    enum class FilterCut : uint8_t { High, Low };
    // Highest index of the radio's SH/SL table in an SSB, AM or FM mode. widthShift
    // only matters for SSB.
    static int maxCutIndex(FilterCut cut, int mode, bool widthShift);

    // current + delta * step, clamped to [minValue, maxValue].
    static int steppedValue(int current, int delta, int step, int minValue, int maxValue);
    // How much one click counts for in adjustFine(), from the time since the last one.
    static int speedUp(uint64_t sinceLastClickUs);
    // The next FW bandwidth (Hz) in the CW / FSK table, delta entries away and
    // clamped to the table. An unknown currentHz counts as the first entry.
    static int stepCwBandwidthHz(int currentHz, int delta);
    static int stepFskBandwidthHz(int currentHz, int delta);
    // The display frame that shows value in control's popup; empty for controls
    // without one (AF/RF/MIC gain).
    static std::string popupFrame(UIControl control, int value);

    // The popup state. Guarded by the dispatch lock (see the class comment).
    UIState &uiState() { return uiState_; }
    const UIState &uiState() const { return uiState_; }

private:
    void dispatchPanel(std::string_view frame) const;
    void showOnDisplay(std::string_view frame) const;
    void stepCut(FilterCut cut, int delta);
    bool isUnturned() const;
    int turn(int delta, int step);
    // SSB filter menu EX028 (EX029 for SSB-DATA): 0 high/low cut, 1 width/shift; empty until read.
    std::optional<int> ssbFilterMenu() const;
    // The MULTI item shown last in the current mode; dispatch lock.
    UIControl &lastItem();

    RadioManager &rm_;
    RadioState &state_;
    DisplaySink &display_;
    UIState uiState_;
    UIControl lastItem_{UIControl::Power}; // all modes but CW
    UIControl lastCwItem_{UIControl::KeyingSpeed};

    static constexpr const char *TAG = "PanelUi";
};

} // namespace radio
