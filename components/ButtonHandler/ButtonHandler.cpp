// ReSharper disable CppUseDesignatedInitializers
#include "ButtonHandler.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <utility>

#include "BandTunerPolicy.h"
#include "MacroStorage.h"
#include "RadioMacroManager.h"
#include "RadioManager.h"
#include "TCA8418Handler.h"
#include "esp_log.h"
#include "esp_timer.h"

using radio::RadioManager;

static const char *TAG = "BUTTONHANDLER";

// Raw TCA8418 edge carried from the keypad callbacks (keypad task) to buttonTask.
struct ButtonHandler::KeyEvent {
    KeyMatrix matrix;
    MatrixKey key;
    bool keyUp;
    int64_t timestampUs; // esp_timer_get_time() captured at enqueue
};

// One row per TCA #1 key code, in key-code order. Key codes verified against the
// ARCI-SMT PCB; an "alt" row is a second key code wired to the same function.
constexpr std::array<ButtonHandler::KeyBinding, ButtonHandler::kPanelKeyCount> ButtonHandler::kPanelKeys{{
    // Left PCB
    {MatrixKey::KEY_0x01, &ButtonHandler::handleMoxButton, Trigger::LongWhileHeld, Gate::Mox,
     Scope::Dispatch}, // SEND/MOX
    {MatrixKey::KEY_0x02, &ButtonHandler::handleVoxButton, Trigger::LongWhileHeld, Gate::Panel, Scope::Dispatch}, // VOX
    {MatrixKey::KEY_0x03, &ButtonHandler::handleAntennaTunerButton, Trigger::LongWhileHeld, Gate::Panel,
     Scope::Dispatch},                                                                                       // TUNE
    {MatrixKey::KEY_0x04, &ButtonHandler::handlePreampButton, Trigger::KeyUp, Gate::Panel, Scope::Dispatch}, // PRE
    {MatrixKey::KEY_0x05, &ButtonHandler::handlePowerOutputButton, Trigger::LongWhileHeld, Gate::Panel,
     Scope::Dispatch}, // PWR
    {MatrixKey::KEY_0x06, &ButtonHandler::handleAntennaTunerButton, Trigger::LongWhileHeld, Gate::Panel,
     Scope::Dispatch}, // TUNE alt
    {MatrixKey::KEY_0x07, &ButtonHandler::handleTransverterButton, Trigger::KeyUp, Gate::Panel,
     Scope::Unlocked}, // XVTR
    {MatrixKey::KEY_0x08, &ButtonHandler::handleSpeechProcessorButton, Trigger::LongWhileHeld, Gate::Panel,
     Scope::Dispatch}, // PROC
    {MatrixKey::KEY_0x09, &ButtonHandler::handleRfAttenuatorButton, Trigger::KeyUp, Gate::Panel,
     Scope::Dispatch}, // ATT
    {MatrixKey::KEY_0x0C, &ButtonHandler::handlePowerButton, Trigger::LongAtRelease, Gate::None,
     Scope::Dispatch}, // POWER
    {MatrixKey::KEY_0x0D, &ButtonHandler::handleTransverterButton, Trigger::KeyUp, Gate::Panel,
     Scope::Unlocked}, // XVTR alt
    {MatrixKey::KEY_0x0E, &ButtonHandler::handleSpeechProcessorButton, Trigger::LongWhileHeld, Gate::Panel,
     Scope::Dispatch}, // PROC alt
    {MatrixKey::KEY_0x0F, &ButtonHandler::handleRfAttenuatorButton, Trigger::KeyUp, Gate::Panel,
     Scope::Dispatch}, // ATT alt
    // Right PCB
    {MatrixKey::KEY_0x1A, &ButtonHandler::handleNotchButton, Trigger::LongWhileHeld, Gate::Panel,
     Scope::Dispatch}, // NTCH
    {MatrixKey::KEY_0x1B, &ButtonHandler::handleBandUpButton, Trigger::LongWhileHeld, Gate::Panel,
     Scope::Dispatch}, // BND+
    {MatrixKey::KEY_0x1C, &ButtonHandler::handleBandDownButton, Trigger::LongWhileHeld, Gate::Panel,
     Scope::Dispatch},                                                                                      // BND-
    {MatrixKey::KEY_0x1D, &ButtonHandler::handleClearButton, Trigger::KeyUp, Gate::Panel, Scope::Dispatch}, // CLR
    {MatrixKey::KEY_0x24, &ButtonHandler::handleNoiseReductionButton, Trigger::LongWhileHeld, Gate::Panel,
     Scope::Dispatch},                                                                                            // NR
    {MatrixKey::KEY_0x25, &ButtonHandler::handleRitButton, Trigger::LongWhileHeld, Gate::Panel, Scope::Dispatch}, // RIT
    {MatrixKey::KEY_0x26, &ButtonHandler::handleVfoButton, Trigger::LongWhileHeld, Gate::Panel, Scope::Dispatch}, // A/B
    {MatrixKey::KEY_0x27, &ButtonHandler::handleModeButton, Trigger::LongWhileHeld, Gate::Panel,
     Scope::Dispatch}, // MODE
    {MatrixKey::KEY_0x2E, &ButtonHandler::handleNoiseBlankerButton, Trigger::LongWhileHeld, Gate::Panel,
     Scope::Dispatch},                                                                                            // NB
    {MatrixKey::KEY_0x2F, &ButtonHandler::handleXitButton, Trigger::LongWhileHeld, Gate::Panel, Scope::Dispatch}, // XIT
    {MatrixKey::KEY_0x30, &ButtonHandler::handleSplitButton, Trigger::KeyDown, Gate::Panel, Scope::Dispatch}, // SPLIT
    {MatrixKey::KEY_0x31, &ButtonHandler::handleLockButton, Trigger::LongWhileHeld, Gate::Panel,
     Scope::Dispatch}, // ENT/LOCK
}};

namespace {
using MatrixKey = TCA8418Handler::MatrixKey;

constexpr uint32_t kLongPressMs = 500;

// Deep enough that a brief buttonTask stall cannot drop realistic human key bursts.
constexpr UBaseType_t kKeyEventQueueDepth = 24;

// F-keys on TCA #2: a short press runs shortSlot, a long press longSlot. Both are
// decided at release (the F-keys are not polled while held).
struct FunctionKey {
    MatrixKey key;
    uint8_t shortSlot;
    uint8_t longSlot;
};

constexpr std::array<FunctionKey, 6> kFunctionKeys{{
    {MatrixKey::KEY_0x01, 0, 6},  // F1
    {MatrixKey::KEY_0x0B, 1, 7},  // F2
    {MatrixKey::KEY_0x02, 2, 8},  // F3
    {MatrixKey::KEY_0x0C, 3, 9},  // F4
    {MatrixKey::KEY_0x03, 4, 10}, // F5
    {MatrixKey::KEY_0x0D, 5, 11}, // F6
}};

constexpr std::array<int, 4> kVoxDelaysMs{150, 300, 500, 1000};

template <typename Table>
constexpr size_t indexOfKey(const Table &table, const MatrixKey key)
{
    for (size_t i = 0; i < table.size(); ++i) {
        if (table[i].key == key) {
            return i;
        }
    }
    return table.size();
}

template <typename Table>
constexpr bool keysAreUnique(const Table &table)
{
    for (size_t i = 0; i < table.size(); ++i) {
        if (indexOfKey(table, table[i].key) != i) {
            return false;
        }
    }
    return true;
}

// Key codes wired to the same handler must behave the same (the PROC 0x08 / 0x0E
// drift: only one of them was polled while held).
template <typename Table>
constexpr bool aliasesAgree(const Table &table)
{
    for (size_t i = 0; i < table.size(); ++i) {
        if (table[i].handler == nullptr) {
            return false;
        }
        for (size_t j = i + 1; j < table.size(); ++j) {
            if (table[i].handler == table[j].handler &&
                (table[i].trigger != table[j].trigger || table[i].gate != table[j].gate ||
                 table[i].scope != table[j].scope)) {
                return false;
            }
        }
    }
    return true;
}

constexpr bool slotsAreValid()
{
    std::array<bool, storage::kMacroSlotCount> used{};
    for (const FunctionKey &fkey : kFunctionKeys) {
        for (const uint8_t slot : {fkey.shortSlot, fkey.longSlot}) {
            if (slot >= used.size() || used[slot]) {
                return false;
            }
            used[slot] = true;
        }
    }
    return true;
}

static_assert(keysAreUnique(kFunctionKeys), "kFunctionKeys: a key code is bound twice");
static_assert(slotsAreValid(), "kFunctionKeys: macro slots must be distinct and below kMacroSlotCount");

template <typename Table, size_t... I>
std::array<MatrixButton, sizeof...(I)> makeButtons(const Table &table, std::index_sequence<I...>)
{
    return {MatrixButton(table[I].key, kLongPressMs)...};
}

// RIT and XIT share the RIT/XIT offset popup; only their CAT frames differ.
struct OffsetKey {
    const char *name;
    bool (RadioManager::*isEnabled)() const;
    const char *enableFrame;
    const char *queryFrame;
    radio::ToggleTarget toggle;
};

constexpr OffsetKey kRitKey{"RIT", &RadioManager::isRitEnabled, "RT1;", "RT;", radio::ToggleTarget::Rit};
constexpr OffsetKey kXitKey{"XIT", &RadioManager::isXitEnabled, "XT1;", "XT;", radio::ToggleTarget::Xit};

constexpr int kOffsetLimitHz = 9999;

// Long press toggles the offset popup (switching the function on first); short
// press toggles the function. Both re-query its state from the radio.
void runOffsetKey(RadioManager &radioManager, MatrixButton &button, const OffsetKey &offset)
{
    auto &panelHandler = radioManager.getPanelCATHandler();
    const auto &uiState = radioManager.uiState();

    if (button.wasLongPressed()) {
        if (uiState.isActive() && uiState.getActiveControl() == radio::UIControl::RitXitOffset) {
            ESP_LOGI(TAG, "%s long press - closing RIT/XIT offset popup", offset.name);
            radioManager.exitUIMode(false);
            return;
        }
        if (!(radioManager.*offset.isEnabled)()) {
            ESP_LOGI(TAG, "%s long press - enabling %s first", offset.name, offset.name);
            radioManager.dispatchMessage(panelHandler, offset.enableFrame);
        }
        radioManager.dispatchMessage(panelHandler, offset.queryFrame);

        const int value = std::clamp(static_cast<int>(radioManager.getState().vfo.ritXitOffset.load()), -kOffsetLimitHz,
                                     kOffsetLimitHz);
        ESP_LOGI(TAG, "%s long press - entering RIT/XIT offset UI mode (value=%d Hz)", offset.name, value);
        radioManager.enterUIMode(radio::UIControl::RitXitOffset, value, -kOffsetLimitHz, kOffsetLimitHz, 10);
        return;
    }

    if (button.wasShortReleased()) {
        radioManager.dispatchToggle(panelHandler, offset.toggle);
        radioManager.dispatchMessage(panelHandler, offset.queryFrame);
        ESP_LOGI(TAG, "%s short press: toggled", offset.name);
    }
}

// PL levels read 0 before the first PL answer; show 50 until it arrives.
int procLevelOrDefault(const int level)
{
    return level == 0 ? 50 : std::clamp(level, 0, 100);
}

const char *notchName(const int mode, const int bandwidth)
{
    if (mode == 0) return "OFF";
    if (mode == 1) return "Auto";
    return bandwidth == 0 ? "Manual Normal" : "Manual Wide";
}

bool isCwMode(const int mode)
{
    return mode == panel::kModeCw || mode == panel::kModeCwR;
}
} // namespace

ButtonHandler::ButtonHandler(RadioManager *radioManager, radio::RadioMacroManager *macroManager)
    : m_radioManager(*radioManager), m_macroManager(*macroManager),
      m_panelButtons(makeButtons(kPanelKeys, std::make_index_sequence<kPanelKeyCount>{})),
      m_functionButtons(makeButtons(kFunctionKeys, std::make_index_sequence<kFunctionKeyCount>{}))
{
    static_assert(keysAreUnique(kPanelKeys), "kPanelKeys: a key code is bound twice");
    static_assert(aliasesAgree(kPanelKeys), "kPanelKeys: every row needs a handler; key codes bound to one "
                                            "handler must share trigger, gate and scope");
    static_assert(kFunctionKeys.size() == kFunctionKeyCount);

    // Create synchronization semaphore for clean task shutdown
    m_stopSemaphore = xSemaphoreCreateBinary();
    if (m_stopSemaphore == nullptr) {
        ESP_LOGE(TAG, "Failed to create stop semaphore");
    }

    // Keypad callbacks enqueue onto this; buttonTask is the sole consumer and the
    // sole mutator of button state.
    m_matrixEventQueue = xQueueCreate(kKeyEventQueueDepth, sizeof(KeyEvent));
    if (m_matrixEventQueue == nullptr) {
        ESP_LOGE(TAG, "Failed to create matrix key-event queue - matrix buttons will be inert");
    }
}

ButtonHandler::~ButtonHandler()
{
    stop(); // Ensure task is stopped before cleanup

    if (m_stopSemaphore != nullptr) {
        vSemaphoreDelete(m_stopSemaphore);
        m_stopSemaphore = nullptr;
    }

    // Safe to delete only after buttonTask (the sole consumer) has exited via stop().
    if (m_matrixEventQueue != nullptr) {
        vQueueDelete(m_matrixEventQueue);
        m_matrixEventQueue = nullptr;
    }
}

void ButtonHandler::start()
{
    if (m_taskHandle != nullptr) {
        ESP_LOGW(TAG, "ButtonHandler task already running");
        return;
    }

    m_running = true;
    if (xTaskCreate(buttonTask, "ButtonTask", 4096, this, 5, &m_taskHandle) != pdPASS) {
        // Same policy as main.cpp createTaskOrAbort: a panel without its input task
        // (MOX release, power key) is not a state to boot into.
        ESP_LOGE(TAG, "Boot failure: task 'ButtonTask' creation failed (out of heap) - aborting");
        abort();
    }
    ESP_LOGD(TAG, "ButtonHandler task started");
}

void ButtonHandler::stop()
{
    if (m_taskHandle == nullptr) {
        return;
    }

    // Signal the task to stop
    m_running.store(false, std::memory_order_release);

    // Wait for task to signal completion via semaphore (with timeout)
    if (m_stopSemaphore != nullptr) {
        constexpr TickType_t stopTimeoutTicks = pdMS_TO_TICKS(500);
        if (xSemaphoreTake(m_stopSemaphore, stopTimeoutTicks) != pdTRUE) {
            // Timeout - task didn't respond, force delete
            ESP_LOGW(TAG, "ButtonHandler task did not exit cleanly, forcing deletion");
            vTaskDelete(m_taskHandle);
        }
    } else {
        // No semaphore, fall back to delay
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    m_taskHandle = nullptr;
    ESP_LOGI(TAG, "ButtonHandler task stopped");
}

void ButtonHandler::buttonTask(void *arg)
{
    ButtonHandler *handler = static_cast<ButtonHandler *>(arg);

    // buttonTask is the SOLE owner of all MatrixButton/Button state. Keypad
    // callbacks only enqueue events; every mutation and action dispatch happens
    // below. We block up to one 50 ms cycle for the next key event so presses are
    // applied promptly, while still running the periodic long-press poll at a
    // steady 50 ms cadence.
    int64_t lastPeriodicMs = esp_timer_get_time() / 1000;

    while (handler->m_running.load(std::memory_order_acquire)) {
        if (handler->m_matrixEventQueue != nullptr) {
            // Wait up to one cycle for an event, then drain any burst without blocking.
            KeyEvent event;
            if (xQueueReceive(handler->m_matrixEventQueue, &event, pdMS_TO_TICKS(50)) == pdTRUE) {
                do {
                    if (event.matrix == KeyMatrix::Function) {
                        handler->applyFunctionKeyEvent(event.key, event.keyUp, event.timestampUs);
                    } else {
                        handler->applyPanelKeyEvent(event.key, event.keyUp, event.timestampUs);
                    }
                } while (xQueueReceive(handler->m_matrixEventQueue, &event, 0) == pdTRUE);
            }
        } else {
            // Degraded mode (queue creation failed): keep the periodic cadence only.
            vTaskDelay(pdMS_TO_TICKS(50));
        }

        // Run the periodic 50 ms work (long-press timing + poll) at a steady cadence,
        // regardless of how many events were just drained. nowMs is taken right after
        // the drain, so a key still marked held was really held at nowMs; the whole
        // pass uses this one instant even if a handler blocks.
        const int64_t nowMs = esp_timer_get_time() / 1000;
        if (nowMs - lastPeriodicMs < 50) {
            continue;
        }
        lastPeriodicMs = nowMs;

        handler->pollHeldButtons(nowMs);

        // Check for UI mode timeout (auto-dismiss popups)
        handler->m_radioManager.checkUITimeout();
    }

    // Signal stop() that we're exiting cleanly
    if (handler->m_stopSemaphore != nullptr) {
        xSemaphoreGive(handler->m_stopSemaphore);
    }

    vTaskDelete(nullptr);
}

void ButtonHandler::setupTCA8418KeyMappings(TCA8418Handler *tca8418)
{
    if (!tca8418) {
        ESP_LOGE(TAG, "TCA8418Handler is null, cannot setup key mappings");
        return;
    }

    // TCA8418Handler's callback flag is true on key up (see MatrixButton::updateState).
    for (const KeyBinding &binding : kPanelKeys) {
        tca8418->setKeyCallback(binding.key, [this](const MatrixKey key, const bool keyUp) {
            enqueueKeyEvent(KeyMatrix::Panel, key, keyUp);
        });
    }
    ESP_LOGD(TAG, "TCA8418 key mappings configured");
}

void ButtonHandler::setupF1F6KeyMappings(TCA8418Handler *tca8418Handler2)
{
    if (!tca8418Handler2) {
        ESP_LOGE(TAG, "TCA8418Handler #2 is null, cannot setup F1-F6 key mappings");
        return;
    }

    for (const FunctionKey &fkey : kFunctionKeys) {
        tca8418Handler2->setKeyCallback(fkey.key, [this](const MatrixKey key, const bool keyUp) {
            enqueueKeyEvent(KeyMatrix::Function, key, keyUp);
        });
    }
    ESP_LOGD(TAG, "F1-F6 macro key mappings configured");
}

void ButtonHandler::enqueueKeyEvent(const KeyMatrix matrix, const MatrixKey key, const bool keyUp)
{
    // Keypad-task context: enqueue only. All button-state mutation and action
    // dispatch happens on buttonTask.
    if (m_matrixEventQueue == nullptr) {
        return;
    }

    const KeyEvent event{matrix, key, keyUp, esp_timer_get_time()};
    if (xQueueSend(m_matrixEventQueue, &event, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Matrix key-event queue full - dropping %s key 0x%02X %s",
                 matrix == KeyMatrix::Function ? "F" : "panel", static_cast<uint8_t>(key), keyUp ? "up" : "down");
    }
}

void ButtonHandler::applyFunctionKeyEvent(const MatrixKey key, const bool keyUp, const int64_t eventTimeUs)
{
    const size_t index = indexOfKey(kFunctionKeys, key);
    if (index == kFunctionKeys.size()) {
        ESP_LOGW(TAG, "Unknown F-button key: 0x%02X", static_cast<uint8_t>(key));
        return;
    }

    MatrixButton &button = m_functionButtons[index];
    if (!button.updateState(keyUp, eventTimeUs / 1000)) {
        return;
    }

    if (m_radioManager.getState().panelLock.load(std::memory_order_relaxed)) {
        if (keyUp) {
            ESP_LOGD(TAG, "F%u blocked - panel is LOCKED", static_cast<unsigned>(index + 1));
        }
        return;
    }

    const FunctionKey &fkey = kFunctionKeys[index];
    const bool longPress = button.wasLongPressed();
    if (!longPress && !button.wasShortPressed()) {
        return;
    }

    const uint8_t slot = longPress ? fkey.longSlot : fkey.shortSlot;
    m_radioManager.signalUserActivity();
    ESP_LOGI(TAG, "F%u %s press - executing macro slot %u", static_cast<unsigned>(index + 1),
             longPress ? "long" : "short", static_cast<unsigned>(slot));
    m_macroManager.executeSlotAsync(slot);
}

void ButtonHandler::applyPanelKeyEvent(const MatrixKey key, const bool keyUp, const int64_t eventTimeUs)
{
    const size_t index = indexOfKey(kPanelKeys, key);
    if (index == kPanelKeyCount) {
        return;
    }
    const KeyBinding &binding = kPanelKeys[index];
    MatrixButton &button = m_panelButtons[index];

    // Always apply the edge, whatever the interface/lock state: a dropped release
    // leaves the button "held" (the next real press is then swallowed) and a
    // dropped MOX release leaves the transmitter keyed. Only actions are gated.
    if (!button.updateState(keyUp, eventTimeUs / 1000)) {
        return;
    }

    const bool allowed = isPanelInputAllowed(key);
    switch (binding.gate) {
    case Gate::Panel:
        if (!allowed) {
            if (keyUp && !m_radioManager.getState().keepAlive.load()) {
                ESP_LOGW(TAG, "Key 0x%02X ignored - interface is OFF, turn it on first", static_cast<uint8_t>(key));
            } else if (keyUp) {
                ESP_LOGD(TAG, "Key 0x%02X blocked - panel is LOCKED (long-press ENT to unlock)",
                         static_cast<uint8_t>(key));
            }
            button.discardEvents();
            return;
        }
        // Wake the display (debounced UIPS1)
        m_radioManager.signalUserActivity();
        break;
    case Gate::Mox:
        if (allowed) {
            m_radioManager.signalUserActivity();
        }
        break;
    case Gate::None:
        break;
    }

    if ((binding.trigger == Trigger::KeyUp && !keyUp) || (binding.trigger == Trigger::KeyDown && keyUp)) {
        return;
    }
    runBinding(binding, button);
}

void ButtonHandler::pollHeldButtons(const int64_t nowMs)
{
    // Only LongWhileHeld keys run their handler here. Every other key (and the
    // F-keys on TCA #2) gets its long/short decision from the release timestamp.
    for (size_t i = 0; i < kPanelKeyCount; ++i) {
        MatrixButton &button = m_panelButtons[i];
        if (!button.isPressed()) {
            continue;
        }
        button.update(nowMs);

        const KeyBinding &binding = kPanelKeys[i];
        if (binding.gate == Gate::Panel && !isPanelInputAllowed(binding.key)) {
            button.discardEvents();
            continue;
        }
        if (binding.trigger == Trigger::LongWhileHeld) {
            runBinding(binding, button);
        }
    }
}

void ButtonHandler::runBinding(const KeyBinding &binding, MatrixButton &button)
{
    if (binding.scope == Scope::Unlocked) {
        (this->*binding.handler)(button);
        return;
    }
    // A lock timeout (logged by lockDispatch) means dispatch has been stuck for >2s.
    // Running the handler anyway would read state unlocked, update local state, then
    // wait up to 2s more on every dispatch inside it, so the press is dropped. MOX
    // still runs: a release after a panel tune must keep trying to send RX;.
    const auto dispatchScope = m_radioManager.lockDispatch();
    if (!dispatchScope.owns_lock() && binding.gate != Gate::Mox) {
        ESP_LOGW(TAG, "Key 0x%02X dropped - dispatch lock unavailable", static_cast<unsigned>(binding.key));
        button.discardEvents();
        return;
    }
    (this->*binding.handler)(button);
}

bool ButtonHandler::isPanelInputAllowed(const MatrixKey key) const
{
    const auto &state = m_radioManager.getState();
    if (!state.keepAlive.load()) {
        return false;
    }
    return key == MatrixKey::KEY_0x31 || !state.panelLock.load(std::memory_order_relaxed);
}

void ButtonHandler::sendPanelCommand(const char *frames) const
{
    m_radioManager.dispatchMessage(m_radioManager.getPanelCATHandler(), frames);
}

void ButtonHandler::handlePowerButton(MatrixButton &button)
{
    const bool radioIsOff = m_radioManager.getOnOffState() == 0 || !m_radioManager.getState().keepAlive.load();

    // When radio is OFF (its display is off too), any press (short or long) turns it ON
    if (radioIsOff) {
        m_displayBacklightOn = false;
        if (button.wasShortPressed() || button.wasLongPressed()) {
            ESP_LOGI(TAG, "Power button pressed while OFF - turning interface ON (PS1)");
            sendPanelCommand("PS1;");
            m_displayBacklightOn = true; // RadioManager will send UIBL255 when power state changes
        }
        return;
    }

    if (button.wasLongPressed()) {
        ESP_LOGI(TAG, "Power button long press - shutting down radio (PS0)");
        sendPanelCommand("PS0;");
        m_displayBacklightOn = false; // Display will be off when radio powers down
        return;
    }

    if (button.wasShortPressed()) {
        // Interface is ON - toggle display backlight (dropped while the display has UIDE0)
        m_displayBacklightOn = !m_displayBacklightOn;
        m_radioManager.sendToDisplay(m_displayBacklightOn ? "UIBL255;" : "UIBL000;");
        ESP_LOGI(TAG, "Power button short press - display backlight %s", m_displayBacklightOn ? "ON" : "OFF");
    }
}

// SEND/MOX. Called for every MOX edge and periodic poll, whatever the gate state:
// starting a transmission is panel input and obeys isPanelInputAllowed(), but
// ending a transmission the panel started never does - a lock or interface-off
// arriving mid-transmit must not leave the carrier keyed (RX passes the power-off
// radio gate too).
//   long press (still held) -> TX2; (tune), release -> RX;
//   short press             -> RX; when transmitting, else TX0;
void ButtonHandler::handleMoxButton(MatrixButton &button)
{
    const bool allowed = isPanelInputAllowed(MatrixKey::KEY_0x01);

    // isPressed(): a long press first seen at release (buttonTask was busy for the
    // whole hold) must not key a tune pulse after the key is already up.
    if (button.wasLongPressed() && button.isPressed() && allowed && !blockedByVisualScan("MOX tune")) {
        ESP_LOGI(TAG, "MOX long press - starting tune (TX2)");
        sendPanelCommand("TX2;");
        m_moxTuneActive = true;
    }

    if (button.wasLongReleased() && m_moxTuneActive) {
        ESP_LOGI(TAG, "MOX released after tune - returning to RX");
        sendPanelCommand("RX;");
        m_moxTuneActive = false;
    }

    if (button.wasShortReleased()) {
        // Toggle from the live TX state, not a private latch: the radio can leave TX
        // behind our back (TX watchdog, CAT RX;) or enter it (CAT TX). The TX state and
        // owner are read under the dispatch lock (R15). A locked panel (or interface
        // off) may only end a TX the panel started.
        // The radio will not transmit during a Visual Scan, so MOX may then only end a TX.
        ESP_LOGI(TAG, "MOX short press");
        const bool mayStartTx = allowed && !blockedByVisualScan("MOX");
        m_radioManager.dispatchToggle(m_radioManager.getPanelCATHandler(), radio::ToggleTarget::Transmit,
                                      mayStartTx ? radio::TogglePermission::Full : radio::TogglePermission::EndOwnOnly);
    }

    if (!allowed) {
        button.discardEvents();
    }
}

void ButtonHandler::handleVoxButton(MatrixButton &button)
{
    if (button.wasLongPressed()) {
        // Step the VOX delay through kVoxDelaysMs. VD takes four digits (VDP1P1P1P1;).
        m_voxDelayIndex = (m_voxDelayIndex + 1) % kVoxDelaysMs.size();
        const int delayMs = kVoxDelaysMs[m_voxDelayIndex];
        char command[8];
        std::snprintf(command, sizeof(command), "VD%04d;", delayMs);
        sendPanelCommand(command);
        ESP_LOGI(TAG, "VOX long press: VOX delay %d ms", delayMs);
    }

    if (button.wasShortPressed()) {
        m_radioManager.dispatchToggle(m_radioManager.getPanelCATHandler(), radio::ToggleTarget::Vox);
        ESP_LOGI(TAG, "VOX short press: VX toggled");
    }
}

void ButtonHandler::handleAntennaTunerButton(MatrixButton &button)
{
    if (button.wasLongPressed() && !blockedByVisualScan("TUNE")) {
        // AC111; enables TX-AT and starts tuning. P1 is required as 1 to start
        // the tune action, although RX-AT itself is read-only.
        sendPanelCommand("AC111;");
        ESP_LOGI(TAG, "TUNE long press: starting tuning cycle");
    }

    if (button.wasShortPressed()) {
        m_radioManager.dispatchToggle(m_radioManager.getPanelCATHandler(), radio::ToggleTarget::TxAtu);
        ESP_LOGI(TAG, "TUNE short press: AC (TX-AT) toggled");
    }
}

void ButtonHandler::handlePreampButton(MatrixButton &)
{
    m_radioManager.dispatchToggle(m_radioManager.getPanelCATHandler(), radio::ToggleTarget::Preamp);
    ESP_LOGI(TAG, "PRE: PA toggled");
}

// PWR: short press opens (or closes) the output power (PC) popup. Long press opens
// the keying speed (KS) popup in CW, else the carrier/monitor level (ML) popup.
void ButtonHandler::handlePowerOutputButton(MatrixButton &button)
{
    m_radioManager.recordButtonActivity();
    auto &state = m_radioManager.getState();

    if (button.wasLongPressed() && !m_radioManager.isUIModeActive()) {
        if (isCwMode(state.vfo.mode.load(std::memory_order_relaxed))) {
            const int currentSpeed = state.cw.keyingSpeed;
            m_radioManager.enterUIMode(radio::UIControl::KeyingSpeed, currentSpeed, 4, 60, 1); // KS 004-060 WPM
            ESP_LOGI(TAG, "PWR long press (CW) - keying speed (KS) UI mode, current=%d WPM", currentSpeed);
        } else {
            const int currentLevel = state.tx.txMonitorLevel;
            m_radioManager.enterUIMode(radio::UIControl::CarrierLevel, currentLevel, 0, 20, 1); // ML 000-020
            ESP_LOGI(TAG, "PWR long press - carrier level (ML) UI mode, current=%d", currentLevel);
        }
    }

    if (button.wasShortPressed()) {
        if (m_radioManager.isUIModeActive()) {
            ESP_LOGI(TAG, "PWR short press - exiting UI mode (apply=false)");
            m_radioManager.exitUIMode(false);
        } else {
            const int currentPower = state.tx.transmitPower;
            m_radioManager.enterUIMode(radio::UIControl::Power, currentPower, 5, 100, 5); // PC 005-100 W, 5 W steps
            ESP_LOGI(TAG, "PWR short press - power (PC) UI mode, current=%dW", currentPower);
        }
    }
}

void ButtonHandler::handleTransverterButton(MatrixButton &)
{
    const bool enable = !m_radioManager.getState().transverter.load();
    if (m_macroManager.executeTransverterMacro(enable)) {
        ESP_LOGI(TAG, "XVTR: transverter %s", enable ? "ENABLED" : "DISABLED");
    } else {
        ESP_LOGE(TAG, "XVTR: transverter macro failed: %s", m_macroManager.getLastError().c_str());
    }

    const auto &state = m_radioManager.getState();
    ESP_LOGI(TAG, "XVTR: transverter=%d, DRV out=%d, RX ANT=%d", state.transverter.load(std::memory_order_relaxed),
             state.tx.drvOut.load(std::memory_order_relaxed), state.rx.rxAnt.load(std::memory_order_relaxed));
}

void ButtonHandler::handleSpeechProcessorButton(MatrixButton &button)
{
    const auto &uiState = m_radioManager.uiState();
    const auto activeCtrl = uiState.getActiveControl();

    // CW/CW-R: repurpose PROC as CW carrier-level (CG) adjustment. The speech processor is
    // meaningless in CW, so mirror the PROC level-popup idiom for carrier instead: long-press
    // opens/closes the popup and the value is adjusted with the MULTI knob. A short press has
    // no action (carrier has no on/off to toggle).
    if (isCwMode(m_radioManager.getState().vfo.mode.load(std::memory_order_relaxed))) {
        if (!button.wasLongPressed()) {
            return; // Short press: no action in CW. Never toggle PR here.
        }
        if (uiState.isActive() && activeCtrl == radio::UIControl::CwCarrierLevel) {
            ESP_LOGI(TAG, "PROC long press (CW) - closing carrier level popup");
            m_radioManager.exitUIMode(false);
            return;
        }
        // Query current CG for a fresh value, then open the carrier level popup
        sendPanelCommand("CG;");
        const int currentLevel = m_radioManager.getState().tx.carrierLevel;
        ESP_LOGI(TAG, "PROC long press (CW) - carrier level UI mode (level=%d)", currentLevel);
        m_radioManager.enterUIMode(radio::UIControl::CwCarrierLevel, currentLevel, 0, 100, 1);
        return;
    }

    const bool procPopupOpen = uiState.isActive() && (activeCtrl == radio::UIControl::ProcInputLevel ||
                                                      activeCtrl == radio::UIControl::ProcOutputLevel);

    if (button.wasLongPressed()) {
        if (procPopupOpen) {
            ESP_LOGI(TAG, "PROC long press - closing processor level popup");
            m_radioManager.exitUIMode(false);
            return;
        }

        // Query fresh PL levels, switch the processor on, then open the input level
        // popup with the cached value (updated when the PL answer arrives).
        sendPanelCommand("PL;");
        if (!m_radioManager.getState().tx.processor) {
            ESP_LOGI(TAG, "PROC long press - enabling processor first (was OFF)");
            sendPanelCommand("PR1;");
        }
        const int level = procLevelOrDefault(m_radioManager.getState().tx.speechProcessorInLevel);
        ESP_LOGI(TAG, "PROC long press - processor input level UI mode (level=%d)", level);
        m_radioManager.enterUIMode(radio::UIControl::ProcInputLevel, level, 0, 100, 1);
        return;
    }

    if (!button.wasShortReleased()) {
        return;
    }

    if (procPopupOpen) {
        // Alternate between the input and output level controls. DATA is selected
        // by the normal three-state PROC cycle, not through this popup.
        const bool toOutput = activeCtrl == radio::UIControl::ProcInputLevel;
        const int level = procLevelOrDefault(toOutput ? m_radioManager.getState().tx.speechProcessorOutLevel
                                                      : m_radioManager.getState().tx.speechProcessorInLevel);
        ESP_LOGI(TAG, "PROC short press - %s level (level=%d)", toOutput ? "output" : "input", level);
        m_radioManager.enterUIMode(toOutput ? radio::UIControl::ProcOutputLevel : radio::UIControl::ProcInputLevel,
                                   level, 0, 100, 1);
        return;
    }

    // Normal short press cycles the mutually-exclusive transmit processing mode.
    ESP_LOGV(TAG, "PROC short press - cycling OFF -> PROC -> DATA");
    (void)m_radioManager.cycleProcessorDataMode(m_radioManager.getPanelCATHandler());
}

void ButtonHandler::handleRfAttenuatorButton(MatrixButton &)
{
    m_radioManager.dispatchToggle(m_radioManager.getPanelCATHandler(), radio::ToggleTarget::Attenuator);
    ESP_LOGI(TAG, "ATT: RA toggled");
}

void ButtonHandler::handleNotchButton(MatrixButton &button)
{
    auto &state = m_radioManager.getState();
    const auto &uiState = m_radioManager.uiState();
    const bool notchPopupOpen = uiState.isActive() && uiState.getActiveControl() == radio::UIControl::NotchFrequency;
    const auto openNotchPopup = [this, &state] {
        const int frequency = std::clamp(static_cast<int>(state.rx.manualNotchFrequency), 0, 127);
        m_radioManager.enterUIMode(radio::UIControl::NotchFrequency, frequency, 0, 127, 1);
    };

    // Long press toggles the notch frequency popup, which needs Manual Notch.
    if (button.wasLongPressed()) {
        if (notchPopupOpen) {
            ESP_LOGI(TAG, "NTCH long press - closing notch frequency popup");
            m_radioManager.exitUIMode(false);
            return;
        }

        const int currentNotch = state.rx.notchFilterMode;
        if (currentNotch != 2) {
            ESP_LOGI(TAG, "NTCH long press - enabling Manual Notch first (was mode %d)", currentNotch);
            char command[8];
            std::snprintf(command, sizeof(command), "NT2%d;", static_cast<int>(state.rx.notchFilterBandwidth));
            sendPanelCommand(command);
        }
        ESP_LOGI(TAG, "NTCH long press - notch frequency UI mode (0-127)");
        openNotchPopup();
        return;
    }

    if (!button.wasShortReleased()) {
        return;
    }

    const int currentNotch = state.rx.notchFilterMode;
    const int currentBandwidth = state.rx.notchFilterBandwidth;

    if (notchPopupOpen) {
        // Popup open: toggle Normal/Wide bandwidth (mode stays 2 = Manual)
        const int newBandwidth = currentBandwidth == 0 ? 1 : 0;
        ESP_LOGI(TAG, "NTCH short press - bandwidth %s", newBandwidth == 0 ? "Normal" : "Wide");
        char command[8];
        std::snprintf(command, sizeof(command), "NT2%d;", newBandwidth);
        sendPanelCommand(command);
        openNotchPopup();
        return;
    }

    // Popup closed: OFF -> Auto -> Manual Normal -> Manual Wide -> OFF. CW skips Auto.
    const bool cw = isCwMode(state.vfo.mode.load());
    int newNotch = 0;
    int newBandwidth = 0;
    if (currentNotch == 0) {
        newNotch = cw ? 2 : 1;
    } else if (currentNotch == 1 && !cw) {
        newNotch = 2;
    } else if (currentNotch == 2 && currentBandwidth == 0) {
        newNotch = 2;
        newBandwidth = 1;
    }

    char command[8];
    std::snprintf(command, sizeof(command), "NT%d%d;", newNotch, newBandwidth);
    sendPanelCommand(command);
    ESP_LOGI(TAG, "NTCH short press%s: %s -> %s", cw ? " (CW)" : "", notchName(currentNotch, currentBandwidth),
             notchName(newNotch, newBandwidth));

    // Update local state immediately to ensure consistent cycling
    state.rx.notchFilterMode = newNotch;
    state.rx.notchFilterBandwidth = newBandwidth;
}

void ButtonHandler::handleBandUpButton(MatrixButton &button)
{
    handleBandButton(button, panel::Step::Up);
}

void ButtonHandler::handleBandDownButton(MatrixButton &button)
{
    handleBandButton(button, panel::Step::Down);
}

void ButtonHandler::handleBandButton(MatrixButton &button, const panel::Step step)
{
    if (dropPressDuringVisualScan(button, step == panel::Step::Up ? "BND+" : "BND-")) {
        return;
    }
    if (button.wasLongPressed()) {
        cycleBandMemorySlot(step);
        return;
    }
    if (button.wasShortPressed()) {
        changeBand(step);
    }
}

// The band buttons work from the band of the RX VFO, decoded locally from the cached
// frequency (non-blocking). They must not round-trip through vfo.bandNumber: main_task
// rewrites it from VFO A every cycle without the lock, so with RX on VFO B in another band
// a store-then-load could read VFO A's band. Returns 0 while the frequency is unknown.
uint64_t ButtonHandler::rxVfoFrequency() const
{
    return m_radioManager.getState().vfo.currentRxVfo.load() == 1 ? m_radioManager.getVfoBFrequency()
                                                                  : m_radioManager.getVfoAFrequency();
}

// During a Visual Scan (on or paused) the radio refuses band, VFO A/B and memory
// changes and will not transmit. The panel drops those keys rather than send frames
// the radio refuses; some (BU/BD) would also update the local mirror on the way out.
bool ButtonHandler::blockedByVisualScan(const char *key) const
{
    if (!radio::isVisualScanActive(m_radioManager.getState().memory.visualScan.load())) {
        return false;
    }
    ESP_LOGI(TAG, "%s ignored - Visual Scan is running", key);
    return true;
}

// For keys that do nothing else: while a Visual Scan runs, consume the key's pending
// press events (the queries are one-shot) and report it dropped.
bool ButtonHandler::dropPressDuringVisualScan(MatrixButton &button, const char *key) const
{
    if (!radio::isVisualScanActive(m_radioManager.getState().memory.visualScan.load())) {
        return false;
    }
    const bool longPress = button.wasLongPressed();
    const bool shortPress = button.wasShortPressed();
    button.discardEvents();
    if (longPress || shortPress) {
        ESP_LOGI(TAG, "%s ignored - Visual Scan is running", key);
    }
    return true;
}

void ButtonHandler::changeBand(const panel::Step step)
{
    m_radioManager.recordButtonActivity();

    const uint8_t rxVfo = m_radioManager.getState().vfo.currentRxVfo.load();
    const uint64_t currentFreq = rxVfoFrequency();
    if (currentFreq == 0) {
        ESP_LOGW(TAG, "BND%s ignored - RX VFO frequency not known yet", step == panel::Step::Up ? "+" : "-");
        return;
    }

    const int currentBand = radio::BandTunerPolicy::bandFromFrequency(currentFreq);
    const int nextBand = panel::nextBand(currentBand, step);

    char command[8];
    std::snprintf(command, sizeof(command), "%s%02d;", step == panel::Step::Up ? "BU" : "BD", nextBand);
    sendPanelCommand(command);

    // Read the selected radio memory's mode; never override it with an MDx setting.
    sendPanelCommand("MD;");

    ESP_LOGI(TAG, "BND%s: %s -> %s (RX VFO %s, %llu Hz)", step == panel::Step::Up ? "+" : "-",
             panel::bandName(currentBand), panel::bandName(nextBand), rxVfo == 1 ? "B" : "A", currentFreq);

    // Invalidate the frequency cache so the display follows the band change
    m_radioManager.requestFrequencyUpdate();
}

// Sending BU/BD with the band number the radio is ALREADY on steps to the next/previous
// stacking register slot instead of changing band - same as repeatedly pressing a band key
// on the front panel. Verified on hardware against a TS-590SG.
//
// Deliberately sends no MD: every slot carries its own mode, and forcing the remembered
// per-band mode would clobber exactly the behaviour we want.
void ButtonHandler::cycleBandMemorySlot(const panel::Step step)
{
    m_radioManager.recordButtonActivity();

    const uint64_t currentFreq = rxVfoFrequency();
    if (currentFreq == 0) {
        ESP_LOGW(TAG, "Band slot cycle ignored - RX VFO frequency not known yet");
        return;
    }

    const int band = radio::BandTunerPolicy::bandFromFrequency(currentFreq);
    if (!panel::hasBandSlots(band)) {
        ESP_LOGW(TAG, "Band slot cycle aborted - band index %d out of range (freq %llu Hz)", band, currentFreq);
        return;
    }

    char command[8];
    std::snprintf(command, sizeof(command), "%s%02d;", step == panel::Step::Up ? "BU" : "BD", band);
    sendPanelCommand(command);
    ESP_LOGI(TAG, "Band slot cycle %s on %s: %s", step == panel::Step::Up ? "up" : "down", panel::bandName(band),
             command);

    // Invalidate frequency cache and request fresh FA/FB so the display follows the new slot
    m_radioManager.requestFrequencyUpdate();
}

void ButtonHandler::handleClearButton(MatrixButton &)
{
    // Clear the RIT/XIT offset, and show 0 if the offset popup is open.
    ESP_LOGI(TAG, "CLR: clearing RIT/XIT offset (was %d Hz)",
             static_cast<int>(m_radioManager.getState().vfo.ritXitOffset.load()));
    sendPanelCommand("RC;");
    m_radioManager.getState().vfo.ritXitOffset.store(0);

    const auto &uiState = m_radioManager.uiState();
    if (uiState.isActive() && uiState.getActiveControl() == radio::UIControl::RitXitOffset) {
        m_radioManager.enterUIMode(radio::UIControl::RitXitOffset, 0, -kOffsetLimitHz, kOffsetLimitHz, 10);
    }
}

void ButtonHandler::handleNoiseReductionButton(MatrixButton &button)
{
    const auto &uiState = m_radioManager.uiState();
    const auto activeCtrl = uiState.getActiveControl();
    const bool nrPopupOpen =
        uiState.isActive() && (activeCtrl == radio::UIControl::NrLevel || activeCtrl == radio::UIControl::Nr2Speed);

    // NR1: level 1-10. NR2: SPAC speed 0-9 (2-20 ms).
    const auto openNrPopup = [this](const bool nr2) {
        const auto &state = m_radioManager.getState();
        if (nr2) {
            m_radioManager.enterUIMode(radio::UIControl::Nr2Speed,
                                       std::clamp(static_cast<int>(state.rx.nr2Speed), 0, 9), 0, 9, 1);
        } else {
            m_radioManager.enterUIMode(radio::UIControl::NrLevel,
                                       std::clamp(static_cast<int>(state.rx.nr1Level), 1, 10), 1, 10, 1);
        }
    };

    // Long press toggles the NR level/speed popup (NR must be on to set a level)
    if (button.wasLongPressed()) {
        if (nrPopupOpen) {
            ESP_LOGI(TAG, "NR long press - closing NR popup");
            m_radioManager.exitUIMode(false);
            return;
        }

        int nrMode = m_radioManager.getState().rx.noiseReductionMode;
        if (nrMode == 0) {
            ESP_LOGI(TAG, "NR long press - enabling NR1 first (was OFF)");
            sendPanelCommand("NR1;");
            nrMode = 1;
        }
        ESP_LOGI(TAG, "NR long press - %s UI mode", nrMode == 2 ? "NR2 SPAC speed" : "NR1 level");
        openNrPopup(nrMode == 2);
        return;
    }

    if (!button.wasShortReleased()) {
        return;
    }

    if (nrPopupOpen) {
        // Popup open: switch between NR1 level and NR2 speed (changes the NR mode)
        const bool toNr2 = activeCtrl == radio::UIControl::NrLevel;
        ESP_LOGI(TAG, "NR short press - switching to %s", toNr2 ? "NR2 speed" : "NR1 level");
        sendPanelCommand(toNr2 ? "NR2;" : "NR1;");
        openNrPopup(toNr2);
        return;
    }

    // Popup closed: cycle NR mode (OFF -> NR1 -> NR2 -> OFF)
    m_radioManager.dispatchCycleLocked(m_radioManager.getPanelCATHandler(), radio::CycleTarget::NoiseReduction);
    ESP_LOGI(TAG, "NR short press: cycled NR mode");
}

void ButtonHandler::handleRitButton(MatrixButton &button)
{
    runOffsetKey(m_radioManager, button, kRitKey);
}

void ButtonHandler::handleXitButton(MatrixButton &button)
{
    runOffsetKey(m_radioManager, button, kXitKey);
}

// A/B: short press swaps the RX VFO; long press copies the RX VFO to the other (VV, A=B).
void ButtonHandler::handleVfoButton(MatrixButton &button)
{
    if (dropPressDuringVisualScan(button, "A/B")) {
        return;
    }
    if (button.wasLongPressed()) {
        ESP_LOGI(TAG, "A/B long press - copying RX VFO to the other VFO (VV)");
        m_radioManager.recordButtonActivity();
        sendPanelCommand("VV;");
    }

    if (button.wasShortReleased()) {
        m_radioManager.recordButtonActivity();
        toggleRxVfo();
    }
}

void ButtonHandler::toggleRxVfo()
{
    const bool rxOnB = m_radioManager.getRxVfo(); // non-zero: VFO B (or memory)

    // Split: swap RX and keep TX on the opposite VFO (FT1 = TX opposite to RX).
    // Simplex: switch RX only; TX follows. Never send FT in simplex: FT forces split.
    if (m_radioManager.isSplitEnabled()) {
        sendPanelCommand(rxOnB ? "FR0;FT1;" : "FR1;FT0;");
        ESP_LOGI(TAG, "A/B (split): RX=%s, TX=%s", rxOnB ? "A" : "B", rxOnB ? "B" : "A");
    } else {
        sendPanelCommand(rxOnB ? "FR0;" : "FR1;");
        ESP_LOGI(TAG, "A/B (simplex): VFO %s", rxOnB ? "A" : "B");
    }
}

void ButtonHandler::handleModeButton(MatrixButton &button)
{
    const int8_t currentMode = static_cast<int8_t>(m_radioManager.getMode());
    const auto sendMode = [this, currentMode](const int8_t nextMode, const char *kind) {
        if (nextMode != currentMode) {
            char command[8];
            std::snprintf(command, sizeof(command), "MD%d;", nextMode);
            sendPanelCommand(command);
        }
        ESP_LOGI(TAG, "MODE %s: %s -> %s", kind, panel::modeName(currentMode), panel::modeName(nextMode));
    };

    if (button.wasLongPressed()) {
        sendMode(panel::alternateMode(currentMode, m_radioManager.getVfoAFrequency()), "long press (alternate)");
    }

    if (button.wasShortPressed()) {
        const uint8_t rxVfo = m_radioManager.getState().vfo.currentRxVfo.load();
        const uint64_t freq = (rxVfo == 1) ? m_radioManager.getVfoBFrequency() : m_radioManager.getVfoAFrequency();
        sendMode(panel::nextCycleMode(currentMode, freq), "short press (cycle)");
    }
}

void ButtonHandler::handleNoiseBlankerButton(MatrixButton &button)
{
    const auto &uiState = m_radioManager.uiState();
    const bool nbPopupOpen = uiState.isActive() && uiState.getActiveControl() == radio::UIControl::NbLevel;
    const auto openNbPopup = [this] {
        // NL range 001-010
        const int level = std::clamp(static_cast<int>(m_radioManager.getState().rx.noiseBlankerLevel), 1, 10);
        m_radioManager.enterUIMode(radio::UIControl::NbLevel, level, 1, 10, 1);
    };

    // Long press toggles the NB level popup (NB must be on to set a level)
    if (button.wasLongPressed()) {
        if (nbPopupOpen) {
            ESP_LOGI(TAG, "NB long press - closing NB level popup");
            m_radioManager.exitUIMode(false);
            return;
        }
        if (m_radioManager.getState().rx.noiseBlanker == 0) {
            ESP_LOGI(TAG, "NB long press - enabling NB1 first (was OFF)");
            sendPanelCommand("NB1;");
        }
        ESP_LOGI(TAG, "NB long press - NB level UI mode (1-10)");
        openNbPopup();
        return;
    }

    if (!button.wasShortReleased()) {
        return;
    }

    if (nbPopupOpen) {
        // Popup open: cycle NB1 -> NB2 -> NB3 -> NB1 (never OFF) and refresh the popup
        m_radioManager.dispatchCycleLocked(m_radioManager.getPanelCATHandler(), radio::CycleTarget::NoiseBlankerActive);
        ESP_LOGI(TAG, "NB short press - cycled active mode (popup stays open)");
        openNbPopup();
        return;
    }

    // Popup closed: cycle NB mode (OFF -> NB1 -> NB2 -> NB3 -> OFF)
    m_radioManager.dispatchCycleLocked(m_radioManager.getPanelCATHandler(), radio::CycleTarget::NoiseBlanker);
    ESP_LOGI(TAG, "NB short press: cycled NB mode");
}

void ButtonHandler::handleSplitButton(MatrixButton &)
{
    ESP_LOGI(TAG, "SPLIT: toggling split");
    m_radioManager.toggleSplit(/*copyVfoBeforeEnable*/ false);
}

// ENT long press: ARCI panel lock. It blocks panel input without telling the radio.
// CAT LK reads and sets this same state; the radio's own LK lock is never used.
void ButtonHandler::handleLockButton(MatrixButton &button)
{
    if (!button.wasLongPressed()) {
        return;
    }

    const bool newLock = !m_radioManager.getState().panelLock.load(std::memory_order_relaxed);
    m_radioManager.setPanelLock(newLock, radio::CommandSource::Panel);
    ESP_LOGI(TAG, "ENT long press: panel %s", newLock ? "LOCKED" : "UNLOCKED");
}
