#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include "MatrixButton.h"
#include "PanelCycling.h"
#include "RadioManager.h"
#include "TCA8418Handler.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

namespace radio {
class RadioMacroManager;
}

/**
 * @brief Front-panel keys on two TCA8418 key matrices
 *
 * TCA #1 carries the left and right panel keys, TCA #2 carries F1-F6. Each key
 * is one row of a constexpr table in ButtonHandler.cpp: kPanelKeys (handler,
 * trigger, gate, scope) or kFunctionKeys (macro slots). The keypad callbacks only
 * enqueue events; buttonTask applies them and runs the actions.
 */
class ButtonHandler {
#ifdef CONFIG_RUN_UNIT_TESTS
    friend class TestButtonHandler;
#endif

public:
    explicit ButtonHandler(radio::RadioManager *radioManager, radio::RadioMacroManager *macroManager);
    ~ButtonHandler();

    void start();
    void stop();

    // Register the key callbacks; call before the TCA8418 starts its key task.
    void setupTCA8418KeyMappings(TCA8418Handler *tca8418);
    void setupF1F6KeyMappings(TCA8418Handler *tca8418Handler2);

private:
    using MatrixKey = TCA8418Handler::MatrixKey;
    using KeyHandler = void (ButtonHandler::*)(MatrixButton &);

    // When a panel key's handler runs.
    enum class Trigger : uint8_t {
        LongWhileHeld, // every edge and every poll while held: a long press acts once the hold reaches 500 ms
        LongAtRelease, // every edge, never polled: short and long both act at release
        KeyUp,         // the key-up edge only; no short/long distinction
        KeyDown,       // the key-down edge only; no short/long distinction
    };

    // Which panel state blocks a panel key. A blocked edge still updates the
    // button, and its pending events are discarded so they cannot fire later.
    enum class Gate : uint8_t {
        Panel, // isPanelInputAllowed(): interface on, and panel unlocked unless the key is ENT
        Mox,   // handleMoxButton() gates itself: it may always end a TX the panel started
        None,  // POWER works with the interface off and the panel locked (it turns them on)
    };

    // Whether a panel key's handler runs inside the dispatch lock (R6).
    enum class Scope : uint8_t {
        Dispatch, // RadioManager::lockDispatch() spans the handler: its state reads (UIState,
                  // mode, notch, TX) and its dispatches are one critical section
        Unlocked, // the handler waits on radio answers (transverter macro), which
                  // radio_task can only process while the lock is free
    };

    struct KeyBinding {
        MatrixKey key;
        KeyHandler handler;
        Trigger trigger;
        Gate gate;
        Scope scope;
    };

    enum class KeyMatrix : uint8_t {
        Panel,    // TCA #1
        Function, // TCA #2 (F1-F6)
    };
    struct KeyEvent; // queued keypad edge, defined in ButtonHandler.cpp

    static constexpr size_t kPanelKeyCount = 25;
    static constexpr size_t kFunctionKeyCount = 6;
    static const std::array<KeyBinding, kPanelKeyCount> kPanelKeys;

    radio::RadioManager &m_radioManager;
    radio::RadioMacroManager &m_macroManager;
    TaskHandle_t m_taskHandle{nullptr};
    SemaphoreHandle_t m_stopSemaphore{nullptr};
    std::atomic<bool> m_running{false};

    // Keypad callbacks (keypad task) -> buttonTask.
    QueueHandle_t m_matrixEventQueue{nullptr};

    // OWNERSHIP: every button below, and the state after them, is read and written
    // only by buttonTask. The keypad callbacks only enqueue onto m_matrixEventQueue.
    std::array<MatrixButton, kPanelKeyCount> m_panelButtons;       // index = row in kPanelKeys
    std::array<MatrixButton, kFunctionKeyCount> m_functionButtons; // index = row in kFunctionKeys

    bool m_displayBacklightOn = true;
    // True from the MOX long-press TX2; until its release sent RX;.
    bool m_moxTuneActive = false;
    size_t m_voxDelayIndex = 0;

    static void buttonTask(void *arg);

    // Keypad-task entry point: enqueue only, never touch button state.
    void enqueueKeyEvent(KeyMatrix matrix, MatrixKey key, bool keyUp);

    // buttonTask side: apply one queued edge and run the bound action.
    void applyPanelKeyEvent(MatrixKey key, bool keyUp, int64_t eventTimeUs);
    void applyFunctionKeyEvent(MatrixKey key, bool keyUp, int64_t eventTimeUs);

    // Periodic long-press pass over held TCA #1 keys. nowMs must be taken after the
    // event queue was drained, so every key still marked held was held at nowMs.
    void pollHeldButtons(int64_t nowMs);

    // Runs the binding's handler in its scope.
    void runBinding(const KeyBinding &binding, MatrixButton &button);

    // Panel input gate: interface on, and panel unlocked (LOCK key always passes).
    // Gates actions only; button state is always updated.
    [[nodiscard]] bool isPanelInputAllowed(MatrixKey key) const;

    void sendPanelCommand(const char *frames) const;

    // Key handlers, bound to keys in kPanelKeys.
    void handleMoxButton(MatrixButton &button);
    void handleVoxButton(MatrixButton &button);
    void handleAntennaTunerButton(MatrixButton &button);
    void handlePreampButton(MatrixButton &button);
    void handlePowerOutputButton(MatrixButton &button);
    void handleTransverterButton(MatrixButton &button);
    void handleSpeechProcessorButton(MatrixButton &button);
    void handleRfAttenuatorButton(MatrixButton &button);
    void handlePowerButton(MatrixButton &button);
    void handleNotchButton(MatrixButton &button);
    void handleBandUpButton(MatrixButton &button);
    void handleBandDownButton(MatrixButton &button);
    void handleClearButton(MatrixButton &button);
    void handleNoiseReductionButton(MatrixButton &button);
    void handleRitButton(MatrixButton &button);
    void handleVfoButton(MatrixButton &button);
    void handleModeButton(MatrixButton &button);
    void handleNoiseBlankerButton(MatrixButton &button);
    void handleXitButton(MatrixButton &button);
    void handleSplitButton(MatrixButton &button);
    void handleLockButton(MatrixButton &button);

    // BND+/BND-: short press changes band; long press steps the TS-590SG band
    // stacking register slots (3 per band) without leaving the band.
    void handleBandButton(MatrixButton &button, panel::Step step);
    void changeBand(panel::Step step);
    void cycleBandMemorySlot(panel::Step step);
    uint64_t rxVfoFrequency() const;
    void toggleRxVfo();
    bool blockedByVisualScan(const char *key) const;
    bool dropPressDuringVisualScan(MatrixButton &button, const char *key) const;
};
