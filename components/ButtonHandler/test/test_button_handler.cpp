#include "sdkconfig.h"
#ifdef CONFIG_RUN_UNIT_TESTS

#include <algorithm>
#include <string>
#include <vector>
#include "../../RadioCore/include/RadioManager.h"
#include "../../../components/unity/unity/src/unity.h"
#include "../../unit_test/include/test_hooks.h"
#include "../include/ButtonHandler.h"
#include "../include/MatrixButton.h"
#include "../include/PanelCycling.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "RadioMacroManager.h"
#include "../../SerialHandler/mock/include/MockSerialHandler.h"

// ReSharper disable once CppClassCanBeFinal
class TestButtonHandler : public ButtonHandler {
    const char *TAG = "TestButtonHandler";

public:
    explicit TestButtonHandler(radio::RadioManager *radioManager, radio::RadioMacroManager *macroManager)
        : ButtonHandler(radioManager, macroManager)
    {}

    // Matrix BND+/BND- handlers are private; expose them so tests can drive a real
    // MatrixButton through the short/long press state machine.
    void testHandleBandUpButton(MatrixButton &button) { handleBandUpButton(button); }
    void testHandleBandDownButton(MatrixButton &button) { handleBandDownButton(button); }

    // Drive the real buttonTask paths without the task: key edges (keyUp=false is
    // key down) and the periodic held-key poll.
    void testApplyKey(TCA8418Handler::MatrixKey key, bool keyUp, int64_t eventMs)
    {
        applyPanelKeyEvent(key, keyUp, eventMs * 1000);
    }
    void testPollHeldButtons(int64_t nowMs) { pollHeldButtons(nowMs); }
};

static std::unique_ptr<MockSerialHandler> mockRadioSerial;
static std::unique_ptr<MockSerialHandler> mockUsbSerial;
static std::unique_ptr<radio::RadioManager> radioManager;
static std::unique_ptr<radio::RadioMacroManager> macroManager;
static std::unique_ptr<TestButtonHandler> buttonHandler;

void buttonHandlerSetUp(void)
{
    mockRadioSerial = std::make_unique<MockSerialHandler>();
    mockUsbSerial = std::make_unique<MockSerialHandler>();
    radioManager = std::make_unique<radio::RadioManager>(*mockRadioSerial, *mockUsbSerial);

    // Start RadioManager tasks (required after constructor refactor)
    esp_err_t ret = radioManager->startTasks();
    TEST_ASSERT_EQUAL(ESP_OK, ret);

    macroManager = std::make_unique<radio::RadioMacroManager>(*radioManager);
    buttonHandler = std::make_unique<TestButtonHandler>(radioManager.get(), macroManager.get());

    // Set initial state for testing via command path
    radioManager->getLocalCATHandler().parseMessage("PS1;");

    // Clear any messages that might have been sent during setup
    mockRadioSerial->sentMessages.clear();
    mockUsbSerial->sentMessages.clear();
}

void buttonHandlerTearDown(void)
{
    buttonHandler.reset();
    macroManager.reset();
    radioManager.reset();
    // Give FreeRTOS IDLE task time to clean up deleted tasks
    vTaskDelay(pdMS_TO_TICKS(50));
    // Clear mock data after RadioManager is destroyed
    if (mockRadioSerial) {
        mockRadioSerial->sentMessages.clear();
        mockRadioSerial->clearReceivedMessages();
    }
    if (mockUsbSerial) {
        mockUsbSerial->sentMessages.clear();
        mockUsbSerial->clearReceivedMessages();
    }
    // Finally destroy the mock serial handlers
    mockRadioSerial.reset();
    mockUsbSerial.reset();
}

void clearMessages()
{
    mockRadioSerial->sentMessages.clear();
    mockUsbSerial->sentMessages.clear();
}

static constexpr auto kProc = TCA8418Handler::MatrixKey::KEY_0x08;
static constexpr auto kProcAlt = TCA8418Handler::MatrixKey::KEY_0x0E;

// Short tap through the real key path (key down, key up 100 ms later).
static void keyTap(TCA8418Handler::MatrixKey key, int64_t downMs)
{
    buttonHandler->testApplyKey(key, false, downMs);
    buttonHandler->testApplyKey(key, true, downMs + 100);
}

// Basic Button Operation Tests
void test_mode_button_data_mode_toggle()
{
    // Set up keep alive state so button handler will work
    radioManager->getState().keepAlive.store(true);
    radioManager->getState().vfo.mode.store(panel::kModeUsb); // CW repurposes PROC

    radioManager->setDataMode(0);
    clearMessages();

    // PROC is a three-state control: OFF -> PROC -> DATA -> OFF. Both PROC key
    // codes run the same cycle.
    keyTap(kProc, 1000);
    TEST_ASSERT_EQUAL(0, radioManager->getState().vfo.dataMode.load());
    TEST_ASSERT_TRUE(radioManager->getState().tx.processor.load());
    TEST_ASSERT_EQUAL_STRING("PR1;", mockRadioSerial->sentMessages.back().c_str());

    // PROC -> DATA must disable PROC before enabling DATA.
    clearMessages();
    keyTap(kProcAlt, 2000);
    TEST_ASSERT_EQUAL(1, radioManager->getState().vfo.dataMode.load());
    TEST_ASSERT_FALSE(radioManager->getState().tx.processor.load());
    bool sawProcessorOff = false;
    bool sawDataOnAfterProcessorOff = false;
    for (const auto &message : mockRadioSerial->sentMessages) {
        if (message == "PR0;") sawProcessorOff = true;
        if (message == "DA1;" && sawProcessorOff) sawDataOnAfterProcessorOff = true;
    }
    TEST_ASSERT_TRUE(sawDataOnAfterProcessorOff);

    // DATA -> OFF.
    clearMessages();
    keyTap(kProc, 3000);
    TEST_ASSERT_EQUAL(0, radioManager->getState().vfo.dataMode.load());
    TEST_ASSERT_FALSE(radioManager->getState().tx.processor.load());
    // Not back(): with AI mode unknown the dispatcher follows the set with a DA; read.
    const auto &sent = mockRadioSerial->sentMessages;
    TEST_ASSERT_TRUE(std::find(sent.begin(), sent.end(), "DA0;") != sent.end());
}

void test_band_button_sequence()
{
    ESP_LOGI("TEST", "Starting test_band_button_sequence");

    // Make sure we're starting with a clean state
    clearMessages();

    // Reset and ensure proper state
    radioManager->getLocalCATHandler().parseMessage("PS1;");
    // Keep alive state managed internally by RadioManager

    ESP_LOGI("TEST", "Radio on: %d, KeepAlive: %d", radioManager->getOnOffState(),
             radioManager->getState().keepAlive.load());

    // Test band cycling
    const std::vector<std::string> expectedBands = {
        "BD00;", // 160m
        "BD01;", // 80m
        "BD02;", // 40m
        "BD03;", // 30m
        "BD04;"  // 20m
    };

    for (size_t i = 0; i < expectedBands.size(); i++) {
        ESP_LOGI("TEST", "Testing band %zu: %s", i, expectedBands[i].c_str());

        // Set the band index explicitly for this test
        radioManager->getState().vfo.bandNumber = static_cast<uint8_t>(i);
        ESP_LOGI("TEST", "Set band number to %d", static_cast<int>(radioManager->getState().vfo.bandNumber));

        mockRadioSerial->sentMessages.clear();

        // cycle existing memory for band
        std::string cmd = "BD0" + std::to_string(i) + ";";
        radioManager->getLocalCATHandler().parseMessage(cmd);

        ESP_LOGI("TEST", "After sending command, message count: %zu", mockRadioSerial->sentMessages.size());

        if (!mockRadioSerial->sentMessages.empty()) {
            ESP_LOGI("TEST", "First message: %s", mockRadioSerial->sentMessages[0].c_str());
        }

        // Safety check to ensure we have messages before accessing them
        TEST_ASSERT_TRUE_MESSAGE(!mockRadioSerial->sentMessages.empty(), "No messages sent to radio");
        TEST_ASSERT_EQUAL_STRING(expectedBands[i].c_str(), mockRadioSerial->sentMessages[0].c_str());
    }
}

void test_split_button_with_mode_specific_behavior()
{
    // Test split behavior in different modes
    // Keep alive state managed internally by RadioManager

    mockRadioSerial->sentMessages.clear();

    // Initialize VFO A via remote frame (simulate radio update)
    ESP_LOGI("TestButtonHandler", "Initializing VFO A via parseRemoteMsg FA00014070000;");
    radioManager->getRemoteCATHandler().parseMessage("FA00014070000;");

    // Log the state after parsing
    ESP_LOGI("TestButtonHandler", "VFO A RadioManager after parse: %llu",
             radioManager->getState().vfo.vfoAFrequency.load());
    ESP_LOGI("TestButtonHandler", "VFO A via get after parse: %llu", radioManager->getVfoAFrequency());

    // Verify the frequency was set correctly
    TEST_ASSERT_EQUAL_UINT32(14070000, static_cast<uint32_t>(radioManager->getVfoAFrequency()));

    // SPLIT matrix key (acts on key down)
    keyTap(TCA8418Handler::MatrixKey::KEY_0x30, 4000);

    // Make sure VFO B isn't null first (simulate radio update)
    radioManager->getRemoteCATHandler().parseMessage("FB00014070000;");


    // Verify VFO B frequency is set correctly before VV command
    TEST_ASSERT_EQUAL_UINT32(14070000, static_cast<uint32_t>(radioManager->getVfoBFrequency()));

    ESP_LOGI("ButtonHandlerTest", "Current VFO: %d", radioManager->getState().vfo.currentRxVfo.load());
    // Update VFO B to a different frequency
    radioManager->getRemoteCATHandler().parseMessage("FB00018100000;");

    TEST_ASSERT_EQUAL_UINT32(18100000, static_cast<uint32_t>(radioManager->getVfoBFrequency()));
    // Execute VV command which should copy VFO A to VFO B
    radioManager->getLocalCATHandler().parseMessage("VV;");

    // Since we set currentVfo to '0', VFO B should still be 14070000
    TEST_ASSERT_EQUAL_UINT32(14070000, static_cast<uint32_t>(radioManager->getVfoBFrequency()));

    // Seed split directly: SP reports split-setting status only and no longer changes split.
    radioManager->updateSplitEnabled(true);

    TEST_ASSERT_TRUE(radioManager->getState().vfo.split.load());
}


// Button Combination Tests
void test_mode_and_split_interaction()
{
    // Set up initial conditions and clear previous state
    mockRadioSerial->sentMessages.clear();
    radioManager->setDataMode(0);
    // Seed split directly: SP reports split-setting status only and no longer changes split.
    radioManager->updateSplitEnabled(false);

    // We need to directly set data mode since button simulation is complex
    radioManager->setDataMode(1);

    radioManager->updateSplitEnabled(true);

    // Verify expected conditions
    TEST_ASSERT_EQUAL(1, radioManager->getState().vfo.dataMode.load());
    TEST_ASSERT_TRUE(radioManager->isSplitEnabled());
}

void test_transverter_state_transitions()
{
    // Ensure keep alive is active for button handlers
    radioManager->getLocalCATHandler().parseMessage("PS1;");
    // Initialize transverter state to disabled using macro manage
    macroManager->executeTransverterMacro(false);
    // State is updated via command system
    TEST_ASSERT_EQUAL(0, radioManager->getState().transverter);

    mockRadioSerial->sentMessages.clear();

    // XVTR matrix key (acts on key up)
    keyTap(TCA8418Handler::MatrixKey::KEY_0x07, 5000);
    // State is updated via command system

    // Macro sends query commands first, then configuration commands
    // Find the EX056 enable command in the sent messages
    bool foundTransverterEnable = false;
    for (const auto &msg : mockRadioSerial->sentMessages) {
        if (msg == "EX05600001;") {
            foundTransverterEnable = true;
            break;
        }
    }
    TEST_ASSERT_TRUE(foundTransverterEnable);
    TEST_ASSERT_EQUAL(1, radioManager->getState().transverter);

    // Find the AN911 command (enables both RX ANT and DRV out)
    bool foundAN911 = false;
    for (const auto &msg : mockRadioSerial->sentMessages) {
        if (msg == "AN911;") {
            foundAN911 = true;
            break;
        }
    }
    TEST_ASSERT_TRUE(foundAN911); // RX ANT + DRV out enabled in single command

    // RX ANT and DRV should be enabled
    TEST_ASSERT_EQUAL(true, radioManager->getState().tx.drvOut);
    TEST_ASSERT_EQUAL(true, radioManager->getState().rx.rxAnt);
}

// ---------------------------------------------------------------------------
// Button / MatrixButton press state machine (I1c): long vs short is decided from
// event timestamps only, never from when the owner processes the event.
// Long-press threshold 500 ms in all tests below.
// ---------------------------------------------------------------------------
void test_button_short_press_from_timestamps()
{
    Button button(500);
    button.handlePress(1000);
    button.update(1200);
    TEST_ASSERT_FALSE(button.wasLongPressed());
    button.handleRelease(1200);

    TEST_ASSERT_FALSE(button.wasLongReleased());
    TEST_ASSERT_TRUE(button.wasShortReleased());
    TEST_ASSERT_FALSE_MESSAGE(button.wasShortPressed(), "short press/release is one event, reported once");
    TEST_ASSERT_FALSE(button.wasLongPressed());
}

void test_button_long_press_detected_while_held()
{
    Button button(500);
    button.handlePress(1000);
    button.update(1499);
    TEST_ASSERT_FALSE(button.wasLongPressed());
    button.update(1500);
    TEST_ASSERT_TRUE(button.wasLongPressed());
    TEST_ASSERT_FALSE_MESSAGE(button.wasLongPressed(), "long press reported once");

    button.handleRelease(1700);
    TEST_ASSERT_FALSE(button.wasShortPressed());
    TEST_ASSERT_TRUE(button.wasLongReleased());
    TEST_ASSERT_FALSE(button.wasLongReleased());
}

// Hold crosses the threshold between two 50 ms polls (old code: misread as short).
void test_button_long_press_decided_from_release_timestamp()
{
    Button button(500);
    button.handlePress(1000);
    button.update(1450);
    button.handleRelease(1520);

    TEST_ASSERT_TRUE_MESSAGE(button.wasLongPressed(), "520 ms hold is long, whatever the poll cadence");
    TEST_ASSERT_TRUE(button.wasLongReleased());
    TEST_ASSERT_FALSE(button.wasShortPressed());
}

void test_button_threshold_boundary()
{
    Button shortButton(500);
    shortButton.handlePress(1000);
    shortButton.handleRelease(1499);
    TEST_ASSERT_TRUE(shortButton.wasShortPressed());

    Button longButton(500);
    longButton.handlePress(1000);
    longButton.handleRelease(1500);
    TEST_ASSERT_TRUE(longButton.wasLongReleased());
}

// Old code evaluated the press against processing time: a tap whose press was
// drained >= 500 ms late (buttonTask blocked in a dispatch) became a long press.
void test_matrix_button_late_processed_tap_stays_short()
{
    MatrixButton button(TCA8418Handler::MatrixKey::KEY_0x01, 500);
    button.updateState(false, 1000); // key down, processed long after the fact
    TEST_ASSERT_FALSE(button.wasLongPressed());
    button.updateState(true, 1080); // key up 80 ms later, drained in the same burst
    button.update(5000);            // a late periodic pass must not matter once released

    TEST_ASSERT_FALSE(button.wasLongPressed());
    TEST_ASSERT_FALSE(button.wasLongReleased());
    TEST_ASSERT_TRUE(button.wasShortReleased());
}

void test_matrix_button_repeated_edge_ignored()
{
    MatrixButton button(TCA8418Handler::MatrixKey::KEY_0x01, 500);
    button.updateState(false, 1000);
    button.updateState(false, 1400); // duplicate key-down must not restart the hold
    button.update(1500);
    TEST_ASSERT_TRUE(button.wasLongPressed());
    button.updateState(true, 1600);
    TEST_ASSERT_TRUE(button.wasLongReleased());
}

void test_button_discard_events_consumes_pending()
{
    Button button(500);
    button.handlePress(1000);
    button.handleRelease(1100);
    button.discardEvents();
    TEST_ASSERT_FALSE(button.wasShortPressed());
    TEST_ASSERT_FALSE(button.wasLongReleased());

    button.handlePress(2000); // the next press is reported normally
    button.handleRelease(2100);
    TEST_ASSERT_TRUE(button.wasShortPressed());
}

// ---------------------------------------------------------------------------
// MOX (I1a/I1b) through the real buttonTask entry points.
// ---------------------------------------------------------------------------
static constexpr auto kMox = TCA8418Handler::MatrixKey::KEY_0x01;

static bool radioSentFrame(const char *frame);            // defined below
static bool radioSentFrameWithPrefix(const char *prefix); // defined below

static void resetMoxFixture()
{
    auto &state = radioManager->getState();
    state.keepAlive.store(true);
    state.panelLock.store(false, std::memory_order_relaxed);
    radioManager->getLocalCATHandler().parseMessage("RX;");
    clearMessages();
}

static void moxTap(int64_t downMs)
{
    keyTap(kMox, downMs);
}

// Hold MOX -> tune; display locks the panel mid-tune; release must still unkey.
void test_mox_release_after_tune_sends_rx_when_panel_locked()
{
    resetMoxFixture();
    buttonHandler->testApplyKey(kMox, false, 10000);
    buttonHandler->testPollHeldButtons(10600);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("TX2;"), "MOX long press must start tune");
    TEST_ASSERT_TRUE(radioManager->getState().transmitOwnership.isTransmitting());

    radioManager->getState().panelLock.store(true, std::memory_order_relaxed);
    clearMessages();
    buttonHandler->testApplyKey(kMox, true, 10700);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("RX;"), "release after panel-started tune must send RX; while locked");
    TEST_ASSERT_FALSE(radioManager->getState().transmitOwnership.isTransmitting());

    // The release was applied, so the next press is not swallowed.
    radioManager->getState().panelLock.store(false, std::memory_order_relaxed);
    clearMessages();
    moxTap(11000);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("TX0;"), "first press after the locked release must work");
    moxTap(12000);
    TEST_ASSERT_TRUE(radioSentFrame("RX;"));
}

void test_mox_release_after_tune_sends_rx_when_interface_off()
{
    resetMoxFixture();
    buttonHandler->testApplyKey(kMox, false, 20000);
    buttonHandler->testPollHeldButtons(20600);
    TEST_ASSERT_TRUE(radioSentFrame("TX2;"));

    radioManager->getState().keepAlive.store(false);
    clearMessages();
    buttonHandler->testApplyKey(kMox, true, 20700);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("RX;"),
                             "release after panel-started tune must send RX; with interface off");
    radioManager->getState().keepAlive.store(true);
}

void test_mox_locked_press_does_not_transmit()
{
    resetMoxFixture();
    radioManager->getState().panelLock.store(true, std::memory_order_relaxed);

    moxTap(30000);
    buttonHandler->testApplyKey(kMox, false, 31000);
    buttonHandler->testPollHeldButtons(31600);
    TEST_ASSERT_FALSE(radioSentFrameWithPrefix("TX"));

    // A long press discarded while locked does not fire after unlocking mid-hold.
    radioManager->getState().panelLock.store(false, std::memory_order_relaxed);
    buttonHandler->testPollHeldButtons(31700);
    buttonHandler->testApplyKey(kMox, true, 31800);
    TEST_ASSERT_FALSE(radioSentFrameWithPrefix("TX"));
    TEST_ASSERT_FALSE(radioSentFrame("RX;"));
}

// A long press first seen at release (buttonTask busy the whole hold) must not
// key a tune pulse after the key is already up.
void test_mox_long_press_seen_only_at_release_does_not_tune()
{
    resetMoxFixture();
    buttonHandler->testApplyKey(kMox, false, 40000);
    buttonHandler->testApplyKey(kMox, true, 40800);
    TEST_ASSERT_FALSE(radioSentFrame("TX2;"));
    TEST_ASSERT_FALSE(radioSentFrame("TX0;"));
}

// The latch follows the live TX state (old code: private static isTx0On).
void test_mox_short_press_follows_radio_tx_state()
{
    resetMoxFixture();
    moxTap(50000);
    TEST_ASSERT_TRUE(radioSentFrame("TX0;"));

    // TX ended behind the panel's back (watchdog / CAT RX;).
    radioManager->getLocalCATHandler().parseMessage("RX;");
    clearMessages();
    moxTap(51000);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("TX0;"), "MOX after an external RX must transmit, not send a no-op RX;");

    // TX started elsewhere (radio reports TX): MOX must unkey it.
    radioManager->getLocalCATHandler().parseMessage("RX;");
    radioManager->getRemoteCATHandler().parseMessage("TX0;");
    TEST_ASSERT_TRUE(radioManager->getState().transmitOwnership.isTransmitting());
    clearMessages();
    moxTap(52000);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("RX;"), "MOX during external TX must send RX;");
    TEST_ASSERT_FALSE(radioSentFrame("TX0;"));
}

// While locked, a short MOX press may end a panel-owned TX but not anyone else's.
void test_mox_locked_short_press_only_ends_panel_tx()
{
    resetMoxFixture();
    moxTap(60000); // panel TX0
    TEST_ASSERT_TRUE(radioManager->getState().transmitOwnership.isTransmitting());
    radioManager->getState().panelLock.store(true, std::memory_order_relaxed);
    clearMessages();
    moxTap(61000);
    TEST_ASSERT_TRUE(radioSentFrame("RX;"));

    radioManager->getRemoteCATHandler().parseMessage("TX0;"); // radio/CAT-owned TX
    clearMessages();
    moxTap(62000);
    TEST_ASSERT_FALSE(radioSentFrame("RX;"));

    radioManager->getState().panelLock.store(false, std::memory_order_relaxed);
    radioManager->getLocalCATHandler().parseMessage("RX;");
}


// ---------------------------------------------------------------------------
// M3: atomic button toggles via RadioManager::dispatchToggle
//
// dispatchToggle reads the CURRENT cached state for a target under the dispatch
// lock and emits the INVERTED absolute CAT frame. These tests prove the emitted
// value reflects live state at dispatch time (not a stale pre-read). The tests
// drive dispatchToggle directly through the same panel handler the buttons use,
// which is the cleanest way to observe the guarantee at its source.
//
// Capture: reuses the shared mockRadioSerial->sentMessages buffer and the same
// find-loop pattern used elsewhere in this file.
// ---------------------------------------------------------------------------
static bool radioSentFrame(const char *frame)
{
    for (const auto &msg : mockRadioSerial->sentMessages) {
        if (msg == frame) {
            return true;
        }
    }
    return false;
}

void test_dispatch_toggle_processor_inverts_state()
{
    // Processor is an int (0/1); seed 0 -> expect PR1;, seed 1 -> expect PR0;.
    radioManager->getState().tx.processor.store(0);
    clearMessages();
    radioManager->dispatchToggle(radioManager->getPanelCATHandler(), radio::ToggleTarget::Processor);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("PR1;"), "Expected PR1; when processor seeded 0");

    radioManager->getState().tx.processor.store(1);
    clearMessages();
    radioManager->dispatchToggle(radioManager->getPanelCATHandler(), radio::ToggleTarget::Processor);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("PR0;"), "Expected PR0; when processor seeded 1");
}

void test_dispatch_toggle_attenuator_inverts_state()
{
    // RA format RA0<v>; -> seed false -> RA01;, seed true -> RA00;.
    radioManager->getState().rx.attenuator.store(false);
    clearMessages();
    radioManager->dispatchToggle(radioManager->getPanelCATHandler(), radio::ToggleTarget::Attenuator);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("RA01;"), "Expected RA01; when attenuator seeded false");

    radioManager->getState().rx.attenuator.store(true);
    clearMessages();
    radioManager->dispatchToggle(radioManager->getPanelCATHandler(), radio::ToggleTarget::Attenuator);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("RA00;"), "Expected RA00; when attenuator seeded true");
}

void test_dispatch_toggle_preamp_inverts_state()
{
    radioManager->getState().rx.preAmplifier.store(false);
    clearMessages();
    radioManager->dispatchToggle(radioManager->getPanelCATHandler(), radio::ToggleTarget::Preamp);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("PA1;"), "Expected PA1; when preAmplifier seeded false");

    radioManager->getState().rx.preAmplifier.store(true);
    clearMessages();
    radioManager->dispatchToggle(radioManager->getPanelCATHandler(), radio::ToggleTarget::Preamp);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("PA0;"), "Expected PA0; when preAmplifier seeded true");
}

void test_dispatch_toggle_rit_inverts_state()
{
    radioManager->getState().vfo.ritOn.store(false);
    clearMessages();
    radioManager->dispatchToggle(radioManager->getPanelCATHandler(), radio::ToggleTarget::Rit);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("RT1;"), "Expected RT1; when ritOn seeded false");

    radioManager->getState().vfo.ritOn.store(true);
    clearMessages();
    radioManager->dispatchToggle(radioManager->getPanelCATHandler(), radio::ToggleTarget::Rit);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("RT0;"), "Expected RT0; when ritOn seeded true");
}

void test_dispatch_toggle_xit_inverts_state()
{
    radioManager->getState().vfo.xitOn.store(false);
    clearMessages();
    radioManager->dispatchToggle(radioManager->getPanelCATHandler(), radio::ToggleTarget::Xit);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("XT1;"), "Expected XT1; when xitOn seeded false");

    radioManager->getState().vfo.xitOn.store(true);
    clearMessages();
    radioManager->dispatchToggle(radioManager->getPanelCATHandler(), radio::ToggleTarget::Xit);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("XT0;"), "Expected XT0; when xitOn seeded true");
}

void test_dispatch_toggle_vox_inverts_state()
{
    radioManager->getState().tx.voxEnabled.store(false);
    clearMessages();
    radioManager->dispatchToggle(radioManager->getPanelCATHandler(), radio::ToggleTarget::Vox);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("VX1;"), "Expected VX1; when voxEnabled seeded false");

    radioManager->getState().tx.voxEnabled.store(true);
    clearMessages();
    radioManager->dispatchToggle(radioManager->getPanelCATHandler(), radio::ToggleTarget::Vox);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("VX0;"), "Expected VX0; when voxEnabled seeded true");
}

void test_dispatch_toggle_txatu_inverts_state()
{
    // AC0<v>0; -> seed false -> AC010;, seed true -> AC000;.
    radioManager->getState().tx.txAtIn.store(false);
    clearMessages();
    radioManager->dispatchToggle(radioManager->getPanelCATHandler(), radio::ToggleTarget::TxAtu);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("AC010;"), "Expected AC010; when txAtIn seeded false");

    radioManager->getState().tx.txAtIn.store(true);
    clearMessages();
    radioManager->dispatchToggle(radioManager->getPanelCATHandler(), radio::ToggleTarget::TxAtu);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("AC000;"), "Expected AC000; when txAtIn seeded true");
}

// Regression (TOCTOU): the read must reflect state UPDATED after seeding, not the
// original value. Seed processor=0, push a PR1; SET through the SAME dispatch path
// (updating cached state to 1), THEN toggle: it must invert the UPDATED 1 -> PR0;,
// not the stale 0 -> PR1;. A read cached too early would emit PR1; and fail here.
void test_dispatch_toggle_reads_live_state_not_stale()
{
    radioManager->getState().tx.processor.store(0);
    // Update cached state to 1 via a normal absolute SET through the panel handler.
    radioManager->getPanelCATHandler().parseMessage("PR1;");
    TEST_ASSERT_EQUAL(1, radioManager->getState().tx.processor.load());

    clearMessages();
    radioManager->dispatchToggle(radioManager->getPanelCATHandler(), radio::ToggleTarget::Processor);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("PR0;"),
                             "dispatchToggle must invert the UPDATED state (1 -> PR0;), not the stale 0");
    TEST_ASSERT_FALSE_MESSAGE(radioSentFrame("PR1;"),
                              "dispatchToggle must not emit PR1; from a stale pre-read of processor=0");
}

// ---------------------------------------------------------------------------
// M3: multi-state button cycles via RadioManager::dispatchCycleLocked
//
// dispatchCycleLocked reads the CURRENT cached value for a target under the
// dispatch lock and emits the ADVANCED absolute CAT frame. Mirrors the
// dispatchToggle tests above: seed the field via .store(...), clearMessages(),
// dispatch through the shared panel handler, assert the advanced frame.
// ---------------------------------------------------------------------------
void test_dispatch_cycle_nr_advances()
{
    // NR<(v+1)%3>; -> 0 -> NR1;, 1 -> NR2;, 2 -> NR0;.
    radioManager->getState().rx.noiseReductionMode.store(0);
    clearMessages();
    radioManager->dispatchCycleLocked(radioManager->getPanelCATHandler(), radio::CycleTarget::NoiseReduction);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("NR1;"), "Expected NR1; when noiseReductionMode seeded 0");

    radioManager->getState().rx.noiseReductionMode.store(1);
    clearMessages();
    radioManager->dispatchCycleLocked(radioManager->getPanelCATHandler(), radio::CycleTarget::NoiseReduction);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("NR2;"), "Expected NR2; when noiseReductionMode seeded 1");

    radioManager->getState().rx.noiseReductionMode.store(2);
    clearMessages();
    radioManager->dispatchCycleLocked(radioManager->getPanelCATHandler(), radio::CycleTarget::NoiseReduction);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("NR0;"), "Expected NR0; when noiseReductionMode seeded 2 (wraps to OFF)");
}

void test_dispatch_cycle_nb_advances()
{
    // NB<(v+1)%4>; -> 0 -> NB1;, 1 -> NB2;, 2 -> NB3;, 3 -> NB0;.
    radioManager->getState().rx.noiseBlanker.store(0);
    clearMessages();
    radioManager->dispatchCycleLocked(radioManager->getPanelCATHandler(), radio::CycleTarget::NoiseBlanker);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("NB1;"), "Expected NB1; when noiseBlanker seeded 0");

    radioManager->getState().rx.noiseBlanker.store(1);
    clearMessages();
    radioManager->dispatchCycleLocked(radioManager->getPanelCATHandler(), radio::CycleTarget::NoiseBlanker);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("NB2;"), "Expected NB2; when noiseBlanker seeded 1");

    radioManager->getState().rx.noiseBlanker.store(2);
    clearMessages();
    radioManager->dispatchCycleLocked(radioManager->getPanelCATHandler(), radio::CycleTarget::NoiseBlanker);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("NB3;"), "Expected NB3; when noiseBlanker seeded 2");

    radioManager->getState().rx.noiseBlanker.store(3);
    clearMessages();
    radioManager->dispatchCycleLocked(radioManager->getPanelCATHandler(), radio::CycleTarget::NoiseBlanker);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("NB0;"), "Expected NB0; when noiseBlanker seeded 3 (wraps to OFF)");
}

void test_dispatch_cycle_nb_active_skips_off()
{
    // NoiseBlankerActive: NB<(v%3)+1>; wraps NB1->NB2->NB3->NB1 without hitting OFF.
    radioManager->getState().rx.noiseBlanker.store(3);
    clearMessages();
    radioManager->dispatchCycleLocked(radioManager->getPanelCATHandler(), radio::CycleTarget::NoiseBlankerActive);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("NB1;"), "Expected NB1; when noiseBlanker seeded 3 (wrap without OFF)");

    radioManager->getState().rx.noiseBlanker.store(0);
    clearMessages();
    radioManager->dispatchCycleLocked(radioManager->getPanelCATHandler(), radio::CycleTarget::NoiseBlankerActive);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("NB1;"), "Expected NB1; when noiseBlanker seeded 0");
}

void test_dispatch_cycle_nb_clamps_invalid_state()
{
    // Out-of-range cached value clamps to 0, then advances -> NB1;.
    radioManager->getState().rx.noiseBlanker.store(99);
    clearMessages();
    radioManager->dispatchCycleLocked(radioManager->getPanelCATHandler(), radio::CycleTarget::NoiseBlanker);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("NB1;"),
                             "Expected NB1; when noiseBlanker seeded 99 (clamped to 0 then advanced)");
}

// Regression (TOCTOU): the read must reflect state UPDATED after seeding, not the
// original value. Seed noiseBlanker=0, push an NB2; SET through the SAME dispatch
// path (updating cached state to 2), THEN cycle: it must advance the UPDATED 2 ->
// NB3;, not the stale 0 -> NB1;.
void test_dispatch_cycle_reads_live_state_not_stale()
{
    radioManager->getState().rx.noiseBlanker.store(0);
    // Update cached state to 2 via a normal absolute SET through the panel handler.
    radioManager->getPanelCATHandler().parseMessage("NB2;");
    TEST_ASSERT_EQUAL(2, radioManager->getState().rx.noiseBlanker.load());

    clearMessages();
    radioManager->dispatchCycleLocked(radioManager->getPanelCATHandler(), radio::CycleTarget::NoiseBlanker);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("NB3;"),
                             "dispatchCycleLocked must advance the UPDATED state (2 -> NB3;), not the stale 0");
    TEST_ASSERT_FALSE_MESSAGE(radioSentFrame("NB1;"),
                              "dispatchCycleLocked must not emit NB1; from a stale pre-read of noiseBlanker=0");
}

// ---------------------------------------------------------------------------
// Band memory slot cycling on BND+ / BND- (matrix keys 0x1B / 0x1C)
//
// Short press = band change (BU/BD with the NEXT band number).
// Long press  = band stacking register slot step (BU/BD with the CURRENT band
// number, no MD, band number untouched).
//
// TCA8418 convention: updateState(false) = key down, updateState(true) = key up.
// The long press is produced by passing update() a time 600 ms after the press
// instant, so the 500 ms threshold is met - no vTaskDelay needed.
// ---------------------------------------------------------------------------
static constexpr uint64_t kBand21MHzFreq = 21005000; // 15m -> band index 6
static constexpr int kBand21MHzIndex = 6;

static bool radioSentFrameWithPrefix(const char *prefix)
{
    const std::string p(prefix);
    for (const auto &msg : mockRadioSerial->sentMessages) {
        if (msg.rfind(p, 0) == 0) {
            return true;
        }
    }
    return false;
}

static void seedBand21MHz()
{
    radioManager->getState().keepAlive.store(true);
    radioManager->getState().panelLock.store(false, std::memory_order_relaxed);
    radioManager->getState().vfo.currentRxVfo.store(0);
    radioManager->updateVfoAFrequency(kBand21MHzFreq);
    radioManager->getState().vfo.bandNumber.store(kBand21MHzIndex, std::memory_order_relaxed);
    clearMessages();
}

static void matrixLongPress(MatrixButton &button)
{
    button.updateState(false, 1000); // key down
    button.update(1600);             // still held 600 ms later -> long press due
}

static void matrixShortPress(MatrixButton &button)
{
    button.updateState(false, 1000); // key down
    button.updateState(true, 1100);  // key up (short press completes on release)
}

void test_band_up_long_press_cycles_slot_in_current_band()
{
    seedBand21MHz();

    MatrixButton bandUp(TCA8418Handler::MatrixKey::KEY_0x1B, 500);
    matrixLongPress(bandUp);
    buttonHandler->testHandleBandUpButton(bandUp);

    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("BU06;"),
                             "Long press BND+ on 21 MHz must emit BU06; (slot step within band 6)");
    TEST_ASSERT_FALSE_MESSAGE(radioSentFrame("BU07;"),
                              "Long press BND+ must not change band (BU07; is the band-up frame)");
}

void test_band_down_long_press_cycles_slot_in_current_band()
{
    seedBand21MHz();

    MatrixButton bandDown(TCA8418Handler::MatrixKey::KEY_0x1C, 500);
    matrixLongPress(bandDown);
    buttonHandler->testHandleBandDownButton(bandDown);

    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("BD06;"),
                             "Long press BND- on 21 MHz must emit BD06; (slot step within band 6)");
    TEST_ASSERT_FALSE_MESSAGE(radioSentFrame("BD05;"),
                              "Long press BND- must not change band (BD05; is the band-down frame)");
}

void test_band_slot_cycle_sends_no_mode_command()
{
    seedBand21MHz();

    MatrixButton bandUp(TCA8418Handler::MatrixKey::KEY_0x1B, 500);
    matrixLongPress(bandUp);
    buttonHandler->testHandleBandUpButton(bandUp);

    // Each stacking register slot carries its own mode; an MD would clobber it.
    TEST_ASSERT_FALSE_MESSAGE(radioSentFrameWithPrefix("MD"), "Band slot cycle must not send any MD command");
}

void test_band_slot_cycle_leaves_band_number_unchanged()
{
    seedBand21MHz();

    MatrixButton bandUp(TCA8418Handler::MatrixKey::KEY_0x1B, 500);
    matrixLongPress(bandUp);
    buttonHandler->testHandleBandUpButton(bandUp);

    TEST_ASSERT_EQUAL_INT_MESSAGE(kBand21MHzIndex,
                                  radioManager->getState().vfo.bandNumber.load(std::memory_order_relaxed),
                                  "Band slot cycle must leave bandNumber untouched");
}

void test_band_up_short_press_still_changes_band()
{
    seedBand21MHz();

    MatrixButton bandUp(TCA8418Handler::MatrixKey::KEY_0x1B, 500);
    matrixShortPress(bandUp);
    buttonHandler->testHandleBandUpButton(bandUp);

    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("BU07;"), "Short press BND+ on 21 MHz must still change band (BU07;)");
    TEST_ASSERT_FALSE_MESSAGE(radioSentFrame("BU06;"), "Short press BND+ must not emit the slot-cycle frame BU06;");
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("MD;"), "Short press BND+ must query the selected radio memory's mode");
    bool sentModeSetting = false;
    for (const auto &message : mockRadioSerial->sentMessages) {
        if (message.starts_with("MD") && message != "MD;") {
            sentModeSetting = true;
            break;
        }
    }
    TEST_ASSERT_FALSE_MESSAGE(sentModeSetting, "Short press BND+ must not override the selected radio memory's mode");
}

// RX on VFO B (14 MHz, band 4) while vfo.bandNumber holds VFO A's band (21 MHz, band 6),
// as main_task leaves it after updateBandFromVfoA(). The band keys must step from the
// RX VFO's band, never from the shared bandNumber.
static constexpr uint64_t kBand14MHzFreq = 14074000; // 20m -> band index 4

static void seedRxOnVfoBInOtherBand()
{
    seedBand21MHz();
    radioManager->updateVfoBFrequency(kBand14MHzFreq);
    radioManager->getState().vfo.currentRxVfo.store(1);
    radioManager->getState().vfo.bandNumber.store(kBand21MHzIndex, std::memory_order_relaxed);
    clearMessages();
}

void test_band_up_short_press_uses_rx_vfo_band()
{
    seedRxOnVfoBInOtherBand();

    MatrixButton bandUp(TCA8418Handler::MatrixKey::KEY_0x1B, 500);
    matrixShortPress(bandUp);
    buttonHandler->testHandleBandUpButton(bandUp);

    const bool sentFromRxBand = radioSentFrame("BU05;");
    const bool sentFromVfoABand = radioSentFrame("BU07;");
    radioManager->getState().vfo.currentRxVfo.store(0);
    TEST_ASSERT_TRUE_MESSAGE(sentFromRxBand, "BND+ with RX on VFO B at 14 MHz must step to band 5 (BU05;)");
    TEST_ASSERT_FALSE_MESSAGE(sentFromVfoABand, "BND+ must not step from VFO A's band held in bandNumber");
}

void test_band_slot_cycle_uses_rx_vfo_band()
{
    seedRxOnVfoBInOtherBand();

    MatrixButton bandDown(TCA8418Handler::MatrixKey::KEY_0x1C, 500);
    matrixLongPress(bandDown);
    buttonHandler->testHandleBandDownButton(bandDown);

    const bool sentFromRxBand = radioSentFrame("BD04;");
    const bool sentFromVfoABand = radioSentFrame("BD06;");
    radioManager->getState().vfo.currentRxVfo.store(0);
    TEST_ASSERT_TRUE_MESSAGE(sentFromRxBand, "Long press BND- with RX on VFO B at 14 MHz must cycle band 4 (BD04;)");
    TEST_ASSERT_FALSE_MESSAGE(sentFromVfoABand, "Slot cycle must not use VFO A's band held in bandNumber");
}

// The other band or VFO has its own mode and DATA, so the cached ones are not answered after the key.
void test_band_and_vfo_keys_drop_cached_mode_and_data()
{
    constexpr auto kBandUp = TCA8418Handler::MatrixKey::KEY_0x1B;
    constexpr auto kVfoAb = TCA8418Handler::MatrixKey::KEY_0x26;
    seedBand21MHz();
    int64_t downMs = 60000;
    for (const auto key : {kBandUp, kVfoAb}) {
        radioManager->getRemoteCATHandler().parseMessage("MD2;DA0;");
        clearMessages();
        keyTap(key, downMs);
        radioManager->getLocalCATHandler().parseMessage("MD;DA;");
        TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("MD;"), "MD; reaches the radio after the key");
        TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("DA;"), "DA; reaches the radio after the key");
        downMs += 1000;
    }
}

// During a Visual Scan (on or paused) the radio refuses band, VFO A/B and TX changes,
// so the panel drops BND+, A/B, MOX and TUNE instead of sending frames it would refuse.
static void keyHold(TCA8418Handler::MatrixKey key, int64_t downMs)
{
    buttonHandler->testApplyKey(key, false, downMs);
    buttonHandler->testPollHeldButtons(downMs + 600);
    buttonHandler->testApplyKey(key, true, downMs + 700);
}

void test_visual_scan_blocks_band_vfo_and_tx_keys()
{
    constexpr auto kBandUp = TCA8418Handler::MatrixKey::KEY_0x1B;
    constexpr auto kVfoAb = TCA8418Handler::MatrixKey::KEY_0x26;
    constexpr auto kTune = TCA8418Handler::MatrixKey::KEY_0x03;
    seedBand21MHz();
    auto &state = radioManager->getState();
    state.memory.visualScan.store(radio::VisualScan::Paused);

    keyTap(kBandUp, 50000);
    keyHold(kBandUp, 51000);
    keyTap(kVfoAb, 52000);
    keyHold(kVfoAb, 53000);
    keyHold(kMox, 54000);
    moxTap(55000);
    keyHold(kTune, 56000);
    const bool sentBand = radioSentFrameWithPrefix("BU") || radioSentFrameWithPrefix("BD");
    const bool sentVfo = radioSentFrameWithPrefix("FR") || radioSentFrameWithPrefix("VV");
    const bool sentTx = radioSentFrameWithPrefix("TX");
    const bool sentTune = radioSentFrame("AC111;");
    const bool transmitting = state.transmitOwnership.isTransmitting();

    state.memory.visualScan.store(radio::VisualScan::Off);
    clearMessages();
    keyTap(kBandUp, 57000);
    const bool bandAfterScan = radioSentFrame("BU07;");

    TEST_ASSERT_FALSE_MESSAGE(sentBand, "BND+ must not send BU/BD during a Visual Scan");
    TEST_ASSERT_FALSE_MESSAGE(sentVfo, "A/B must not send FR/VV during a Visual Scan");
    TEST_ASSERT_FALSE_MESSAGE(sentTx, "MOX must not start TX during a Visual Scan");
    TEST_ASSERT_FALSE_MESSAGE(sentTune, "TUNE must not start an ATU tune during a Visual Scan");
    TEST_ASSERT_FALSE(transmitting);
    TEST_ASSERT_TRUE_MESSAGE(bandAfterScan, "BND+ works again once the scan is off");
}

// Holds the dispatch lock from its own task, as a stuck dispatch would. The lock is
// recursive, so the test task could not be locked out by holding it itself.
struct DispatchLockHolder {
    SemaphoreHandle_t held = xSemaphoreCreateBinary();
    SemaphoreHandle_t release = xSemaphoreCreateBinary();
    SemaphoreHandle_t done = xSemaphoreCreateBinary();

    static void run(void *arg)
    {
        auto *self = static_cast<DispatchLockHolder *>(arg);
        {
            const auto lock = radioManager->lockDispatch();
            xSemaphoreGive(self->held);
            xSemaphoreTake(self->release, portMAX_DELAY);
        }
        xSemaphoreGive(self->done);
        vTaskDelete(nullptr);
    }

    bool start()
    {
        return xTaskCreate(run, "lock_holder", 3072, this, 5, nullptr) == pdPASS &&
               xSemaphoreTake(held, pdMS_TO_TICKS(1000)) == pdTRUE;
    }

    void stop()
    {
        xSemaphoreGive(release);
        xSemaphoreTake(done, pdMS_TO_TICKS(1000));
        vSemaphoreDelete(held);
        vSemaphoreDelete(release);
        vSemaphoreDelete(done);
    }
};

static size_t radioFrameCountWithPrefix(const char *prefix)
{
    const std::string p(prefix);
    return static_cast<size_t>(std::count_if(mockRadioSerial->sentMessages.begin(), mockRadioSerial->sentMessages.end(),
                                             [&p](const std::string &msg) { return msg.rfind(p, 0) == 0; }));
}

// A key pressed while the dispatch lock is stuck (>2 s) is dropped, not run unlocked.
// CLR shows why: run unlocked, its RC; dispatch times out but it still zeroed the
// cached RIT/XIT offset, leaving the mirror out of step with the radio. Takes ~2 s.
void test_key_dropped_while_dispatch_lock_stuck()
{
    constexpr auto kClear = TCA8418Handler::MatrixKey::KEY_0x1D;
    seedBand21MHz();
    auto &offset = radioManager->getState().vfo.ritXitOffset;
    offset.store(250);

    DispatchLockHolder holder;
    const bool holding = holder.start();
    keyTap(kClear, 70000);
    const int offsetWhileStuck = offset.load();
    const size_t framesWhileStuck = radioFrameCountWithPrefix("RC");
    holder.stop();

    clearMessages();
    keyTap(kClear, 71000);
    const size_t framesAfter = radioFrameCountWithPrefix("RC");
    const int offsetAfter = offset.load();

    TEST_ASSERT_TRUE_MESSAGE(holding, "lock holder task must take the dispatch lock");
    TEST_ASSERT_EQUAL_INT_MESSAGE(250, offsetWhileStuck, "a dropped CLR must not clear the cached offset");
    TEST_ASSERT_EQUAL_UINT32(0, framesWhileStuck);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, framesAfter, "CLR works again once the lock is free");
    TEST_ASSERT_EQUAL_INT(0, offsetAfter);
}

// ---------------------------------------------------------------------------
// PanelCycling: pure band and mode stepping rules.
// ---------------------------------------------------------------------------
void test_panel_next_band_steps_and_wraps()
{
    using panel::Step;
    TEST_ASSERT_EQUAL_INT(1, panel::nextBand(0, Step::Up));
    TEST_ASSERT_EQUAL_INT(9, panel::nextBand(8, Step::Up));
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, panel::nextBand(9, Step::Up), "50 MHz wraps to 1.8 MHz, skipping GENE");
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, panel::nextBand(10, Step::Up), "GENE enters the cycle at 1.8 MHz");
    TEST_ASSERT_EQUAL_INT(0, panel::nextBand(-1, Step::Up));

    TEST_ASSERT_EQUAL_INT(5, panel::nextBand(6, Step::Down));
    TEST_ASSERT_EQUAL_INT(0, panel::nextBand(1, Step::Down));
    TEST_ASSERT_EQUAL_INT_MESSAGE(9, panel::nextBand(0, Step::Down), "1.8 MHz wraps to 50 MHz");
    TEST_ASSERT_EQUAL_INT_MESSAGE(9, panel::nextBand(10, Step::Down), "GENE enters the cycle at 50 MHz");
    TEST_ASSERT_EQUAL_INT(9, panel::nextBand(42, Step::Down));
}

void test_panel_band_slots_and_names()
{
    TEST_ASSERT_TRUE(panel::hasBandSlots(0));
    TEST_ASSERT_TRUE_MESSAGE(panel::hasBandSlots(10), "GENE has band stacking slots");
    TEST_ASSERT_FALSE(panel::hasBandSlots(-1));
    TEST_ASSERT_FALSE(panel::hasBandSlots(11));

    TEST_ASSERT_EQUAL_STRING("21MHz", panel::bandName(6));
    TEST_ASSERT_EQUAL_STRING("Unknown", panel::bandName(-1));
    TEST_ASSERT_EQUAL_STRING("CW-R", panel::modeName(panel::kModeCwR));
    TEST_ASSERT_EQUAL_STRING("Unknown", panel::modeName(-1));
    TEST_ASSERT_EQUAL_STRING("Unknown", panel::modeName(10));
}

void test_panel_mode_cycle_follows_band_sideband()
{
    constexpr uint64_t k40m = 7100000;
    constexpr uint64_t k60m = 5357000;
    constexpr uint64_t k20m = 14200000;
    TEST_ASSERT_EQUAL_INT(panel::kModeCw, panel::nextCycleMode(panel::kModeLsb, k40m));
    TEST_ASSERT_EQUAL_INT(panel::kModeAm, panel::nextCycleMode(panel::kModeCw, k40m));
    TEST_ASSERT_EQUAL_INT(panel::kModeFsk, panel::nextCycleMode(panel::kModeAm, k40m));
    TEST_ASSERT_EQUAL_INT_MESSAGE(panel::kModeLsb, panel::nextCycleMode(panel::kModeFsk, k40m), "40 m wraps to LSB");
    TEST_ASSERT_EQUAL_INT_MESSAGE(panel::kModeUsb, panel::nextCycleMode(panel::kModeFsk, k20m), "20 m wraps to USB");
    TEST_ASSERT_EQUAL_INT_MESSAGE(panel::kModeCw, panel::nextCycleMode(panel::kModeUsb, k60m), "60 m cycles from USB");
    TEST_ASSERT_EQUAL_INT_MESSAGE(panel::kModeLsb, panel::nextCycleMode(panel::kModeUsb, k40m),
                                  "USB is not in the 40 m cycle: start at LSB");
}

void test_panel_mode_cycle_normalizes_alternates()
{
    constexpr uint64_t k20m = 14200000;
    TEST_ASSERT_EQUAL_INT_MESSAGE(panel::kModeAm, panel::nextCycleMode(panel::kModeCwR, k20m),
                                  "CW-R continues from CW");
    TEST_ASSERT_EQUAL_INT_MESSAGE(panel::kModeUsb, panel::nextCycleMode(panel::kModeFskR, k20m),
                                  "FSK-R continues from FSK");
    TEST_ASSERT_EQUAL_INT_MESSAGE(panel::kModeFsk, panel::nextCycleMode(panel::kModeFm, k20m), "FM continues from AM");
    TEST_ASSERT_EQUAL_INT_MESSAGE(panel::kModeUsb, panel::nextCycleMode(-1, k20m), "unknown mode starts the cycle");
}

void test_panel_alternate_mode_pairs()
{
    TEST_ASSERT_EQUAL_INT(panel::kModeUsb, panel::alternateMode(panel::kModeLsb, 0));
    TEST_ASSERT_EQUAL_INT(panel::kModeLsb, panel::alternateMode(panel::kModeUsb, 0));
    TEST_ASSERT_EQUAL_INT(panel::kModeCwR, panel::alternateMode(panel::kModeCw, 0));
    TEST_ASSERT_EQUAL_INT(panel::kModeCw, panel::alternateMode(panel::kModeCwR, 0));
    TEST_ASSERT_EQUAL_INT(panel::kModeAm, panel::alternateMode(panel::kModeFm, 0));
    TEST_ASSERT_EQUAL_INT(panel::kModeFm, panel::alternateMode(panel::kModeAm, 0));
    TEST_ASSERT_EQUAL_INT(panel::kModeFskR, panel::alternateMode(panel::kModeFsk, 0));
    TEST_ASSERT_EQUAL_INT(panel::kModeFsk, panel::alternateMode(panel::kModeFskR, 0));
    TEST_ASSERT_EQUAL_INT_MESSAGE(panel::kModeLsb, panel::alternateMode(-1, 10000000), "<= 10 MHz defaults to LSB");
    TEST_ASSERT_EQUAL_INT_MESSAGE(panel::kModeUsb, panel::alternateMode(-1, 10000001), "> 10 MHz defaults to USB");
}

// ---------------------------------------------------------------------------
// Key binding table: key codes for the same function behave the same, and the
// held-key poll applies the same gate as the edge path.
// ---------------------------------------------------------------------------
static void resetPanelFixture()
{
    auto &state = radioManager->getState();
    state.keepAlive.store(true);
    state.panelLock.store(false, std::memory_order_relaxed);
    state.vfo.mode.store(panel::kModeUsb);
    radioManager->exitUIMode(false);
    clearMessages();
}

// Key down at downMs; the poll 600 ms later sees the key still held (long press due).
static void keyHoldUntilPoll(TCA8418Handler::MatrixKey key, int64_t downMs)
{
    buttonHandler->testApplyKey(key, false, downMs);
    buttonHandler->testPollHeldButtons(downMs + 600);
}

static radio::UIControl activeUiControl()
{
    const auto &uiState = radioManager->uiState();
    return uiState.isActive() ? uiState.getActiveControl() : radio::UIControl::None;
}

// PROC 0x0E used to wait for the release while PROC 0x08 acted at 500 ms; the
// popup keys (NTCH, NR, RIT, XIT, NB) also waited for the release.
void test_long_press_popup_opens_while_key_held()
{
    struct Case {
        TCA8418Handler::MatrixKey key;
        radio::UIControl popup;
    };
    const Case cases[] = {
        {kProc, radio::UIControl::ProcInputLevel},
        {kProcAlt, radio::UIControl::ProcInputLevel},
        {TCA8418Handler::MatrixKey::KEY_0x1A, radio::UIControl::NotchFrequency},
        {TCA8418Handler::MatrixKey::KEY_0x24, radio::UIControl::NrLevel},
        {TCA8418Handler::MatrixKey::KEY_0x25, radio::UIControl::RitXitOffset},
        {TCA8418Handler::MatrixKey::KEY_0x2F, radio::UIControl::RitXitOffset},
        {TCA8418Handler::MatrixKey::KEY_0x2E, radio::UIControl::NbLevel},
    };
    int64_t downMs = 70000;
    for (const auto &c : cases) {
        resetPanelFixture();
        radioManager->getState().rx.noiseReductionMode.store(1); // NR1 popup, not NR2
        keyHoldUntilPoll(c.key, downMs);
        TEST_ASSERT_TRUE_MESSAGE(activeUiControl() == c.popup, "long press must open the popup while the key is held");

        buttonHandler->testApplyKey(c.key, true, downMs + 700);
        TEST_ASSERT_TRUE_MESSAGE(activeUiControl() == c.popup, "the release after a long press is not a short press");
        downMs += 1000;
    }
    resetPanelFixture();
}

void test_lock_key_toggles_while_held_and_unlocks_when_locked()
{
    constexpr auto kEnt = TCA8418Handler::MatrixKey::KEY_0x31;
    resetPanelFixture();
    auto &panelLock = radioManager->getState().panelLock;

    keyHoldUntilPoll(kEnt, 80000);
    TEST_ASSERT_TRUE_MESSAGE(panelLock.load(), "ENT long press locks while held");
    buttonHandler->testApplyKey(kEnt, true, 80700);
    TEST_ASSERT_TRUE_MESSAGE(panelLock.load(), "the release does not toggle again");

    keyHoldUntilPoll(kEnt, 81000);
    buttonHandler->testApplyKey(kEnt, true, 81700);
    TEST_ASSERT_FALSE_MESSAGE(panelLock.load(), "ENT is the unlock key and passes the lock");
}

static size_t usbFrameCount(const std::string_view frame)
{
    return static_cast<size_t>(
        std::count(mockUsbSerial->sentMessages.begin(), mockUsbSerial->sentMessages.end(), std::string{frame}));
}

void test_lock_key_announces_lk_to_ai_clients()
{
    constexpr auto kEnt = TCA8418Handler::MatrixKey::KEY_0x31;
    resetPanelFixture();
    auto &state = radioManager->getState();
    const radio::AiMode savedAi = state.catPorts.aiMode(radio::CatPort::UsbCdc0);
    state.catPorts[radio::CatPort::UsbCdc0].aiMode.store(radio::AiMode::On);
    mockUsbSerial->sentMessages.clear();

    // A lock change is announced to an AI2 client as LK10;/LK00;, once per change
    keyHoldUntilPoll(kEnt, 84000);
    buttonHandler->testApplyKey(kEnt, true, 84700);
    TEST_ASSERT_EQUAL_UINT32(1, usbFrameCount("LK10;"));

    keyHoldUntilPoll(kEnt, 85000);
    buttonHandler->testApplyKey(kEnt, true, 85700);
    TEST_ASSERT_EQUAL_UINT32(1, usbFrameCount("LK00;"));
    TEST_ASSERT_FALSE(radioSentFrameWithPrefix("LK"));

    state.catPorts[radio::CatPort::UsbCdc0].aiMode.store(savedAi);
    resetPanelFixture();
}

void test_locked_panel_blocks_long_press_popup()
{
    constexpr auto kNotch = TCA8418Handler::MatrixKey::KEY_0x1A;
    resetPanelFixture();
    radioManager->getState().panelLock.store(true, std::memory_order_relaxed);

    keyHoldUntilPoll(kNotch, 82000);
    buttonHandler->testApplyKey(kNotch, true, 82700);
    TEST_ASSERT_FALSE(radioManager->isUIModeActive());
    TEST_ASSERT_FALSE(radioSentFrameWithPrefix("NT"));

    // Unlocked mid-hold: the discarded long press does not fire at release.
    keyHoldUntilPoll(kNotch, 83000);
    radioManager->getState().panelLock.store(false, std::memory_order_relaxed);
    buttonHandler->testApplyKey(kNotch, true, 83700);
    TEST_ASSERT_FALSE(radioManager->isUIModeActive());
    resetPanelFixture();
}

// The poll used to discard POWER's long press when the interface was off or the
// panel locked, although the key path lets POWER through both.
void test_power_long_press_passes_interface_off_and_lock()
{
    constexpr auto kPower = TCA8418Handler::MatrixKey::KEY_0x0C;
    resetPanelFixture();
    auto &state = radioManager->getState();

    state.keepAlive.store(false);
    keyHoldUntilPoll(kPower, 84000);
    buttonHandler->testApplyKey(kPower, true, 84700);
    TEST_ASSERT_TRUE_MESSAGE(state.keepAlive.load(), "POWER long press with the interface off sends PS1;");

    state.panelLock.store(true, std::memory_order_relaxed);
    keyHoldUntilPoll(kPower, 85000);
    buttonHandler->testApplyKey(kPower, true, 85700);
    TEST_ASSERT_FALSE_MESSAGE(state.keepAlive.load(), "POWER long press on a locked panel sends PS0;");

    radioManager->getLocalCATHandler().parseMessage("PS1;");
    resetPanelFixture();
}

void test_key_up_keys_act_once_on_key_up()
{
    constexpr auto kPreamp = TCA8418Handler::MatrixKey::KEY_0x04;
    resetPanelFixture();
    radioManager->getState().rx.preAmplifier.store(false);

    buttonHandler->testApplyKey(kPreamp, false, 86000);
    TEST_ASSERT_FALSE_MESSAGE(radioSentFrameWithPrefix("PA"), "PRE does not act on key down");
    buttonHandler->testApplyKey(kPreamp, true, 86100);
    TEST_ASSERT_TRUE(radioSentFrame("PA1;"));

    // Both ATT key codes toggle the attenuator.
    for (const auto key : {TCA8418Handler::MatrixKey::KEY_0x09, TCA8418Handler::MatrixKey::KEY_0x0F}) {
        clearMessages();
        keyTap(key, 87000);
        TEST_ASSERT_TRUE(radioSentFrameWithPrefix("RA"));
    }
}

void test_vox_long_press_sends_four_digit_delay()
{
    constexpr auto kVox = TCA8418Handler::MatrixKey::KEY_0x02;
    resetPanelFixture();
    keyHoldUntilPoll(kVox, 88000);
    buttonHandler->testApplyKey(kVox, true, 88700);
    TEST_ASSERT_TRUE_MESSAGE(radioSentFrame("VD0300;"), "VD takes a four-digit delay (spec VDP1P1P1P1;)");
    TEST_ASSERT_FALSE(radioSentFrameWithPrefix("VX"));
}

// ---------------------------------------------------------------------------
// R15: the MOX short press is decided under the dispatch lock (ToggleTarget::Transmit).
// ---------------------------------------------------------------------------
void test_transmit_toggle_frame_truth_table()
{
    using radio::TogglePermission;
    using radio::transmitToggleFrame;
    // Transmitting: RX; with full permission, or when the caller's source owns the TX.
    TEST_ASSERT_EQUAL_STRING("RX;", transmitToggleFrame(true, false, TogglePermission::Full));
    TEST_ASSERT_EQUAL_STRING("RX;", transmitToggleFrame(true, true, TogglePermission::EndOwnOnly));
    TEST_ASSERT_NULL(transmitToggleFrame(true, false, TogglePermission::EndOwnOnly));
    // Receiving: TX0; only with full permission.
    TEST_ASSERT_EQUAL_STRING("TX0;", transmitToggleFrame(false, false, TogglePermission::Full));
    TEST_ASSERT_NULL(transmitToggleFrame(false, true, TogglePermission::EndOwnOnly));
    TEST_ASSERT_NULL(transmitToggleFrame(false, false, TogglePermission::EndOwnOnly));
}

// The toggle reads the TX state and owner at dispatch time, not a value read earlier.
void test_dispatch_toggle_transmit_reads_live_tx_state()
{
    resetMoxFixture();
    auto &state = radioManager->getState();
    auto &panel = radioManager->getPanelCATHandler();

    TEST_ASSERT_EQUAL(radio::DispatchOutcome::Handled,
                      radioManager->dispatchToggle(panel, radio::ToggleTarget::Transmit));
    TEST_ASSERT_TRUE(radioSentFrame("TX0;"));

    // TX owned by a CAT client: a locked panel cannot end it, an unlocked one can.
    state.transmitOwnership.forceRelease();
    state.transmitOwnership.tryAcquire(radio::CommandSource::UsbCdc0, esp_timer_get_time());
    clearMessages();
    TEST_ASSERT_EQUAL(
        radio::DispatchOutcome::Unhandled,
        radioManager->dispatchToggle(panel, radio::ToggleTarget::Transmit, radio::TogglePermission::EndOwnOnly));
    TEST_ASSERT_FALSE(radioSentFrame("RX;"));
    TEST_ASSERT_FALSE(radioSentFrame("TX0;"));
    radioManager->dispatchToggle(panel, radio::ToggleTarget::Transmit);
    TEST_ASSERT_TRUE(radioSentFrame("RX;"));

    // Not transmitting and locked: nothing.
    state.transmitOwnership.forceRelease();
    clearMessages();
    TEST_ASSERT_EQUAL(
        radio::DispatchOutcome::Unhandled,
        radioManager->dispatchToggle(panel, radio::ToggleTarget::Transmit, radio::TogglePermission::EndOwnOnly));
    TEST_ASSERT_FALSE(radioSentFrameWithPrefix("TX"));

    radioManager->getLocalCATHandler().parseMessage("RX;");
    clearMessages();
}

// R9: the POWER short press toggles the backlight through the display sink.
void test_power_short_press_backlight_honours_uide0()
{
    constexpr auto kPower = TCA8418Handler::MatrixKey::KEY_0x0C;
    resetPanelFixture();
    MockSerialHandler display;
    radioManager->setDisplaySerial(&display);

    radioManager->setDisplayCommunicationEnabled(false);
    keyTap(kPower, 89000);
    TEST_ASSERT_TRUE_MESSAGE(display.sentMessages.empty(), "UIDE0: no UIBL reaches the display");

    radioManager->setDisplayCommunicationEnabled(true);
    keyTap(kPower, 89500);
    TEST_ASSERT_FALSE(display.sentMessages.empty());
    TEST_ASSERT_EQUAL_STRING_LEN("UIBL", display.sentMessages.back().c_str(), 4);

    radioManager->setDisplaySerial(nullptr);
    resetPanelFixture();
}

extern "C" void run_button_handler_tests(void)
{
    buttonHandlerSetUp();
    ESP_LOGI("ButtonHandlerTests", "RUNNING TESTS..");

    // Basic Operation Tests
    RUN_TEST(test_mode_button_data_mode_toggle);
    RUN_TEST(test_band_button_sequence);
    RUN_TEST(test_split_button_with_mode_specific_behavior);

    // Button Class Method Tests
    RUN_TEST(test_button_short_press_from_timestamps);
    RUN_TEST(test_button_long_press_detected_while_held);
    RUN_TEST(test_button_long_press_decided_from_release_timestamp);
    RUN_TEST(test_button_threshold_boundary);
    RUN_TEST(test_matrix_button_late_processed_tap_stays_short);
    RUN_TEST(test_matrix_button_repeated_edge_ignored);
    RUN_TEST(test_button_discard_events_consumes_pending);

    // MOX: gated release safety and live TX state (I1a/I1b)
    RUN_TEST(test_mox_release_after_tune_sends_rx_when_panel_locked);
    RUN_TEST(test_mox_release_after_tune_sends_rx_when_interface_off);
    RUN_TEST(test_mox_locked_press_does_not_transmit);
    RUN_TEST(test_mox_long_press_seen_only_at_release_does_not_tune);
    RUN_TEST(test_mox_short_press_follows_radio_tx_state);
    RUN_TEST(test_mox_locked_short_press_only_ends_panel_tx);

    // Button Combination Tests
    RUN_TEST(test_mode_and_split_interaction);

    // State Transition Tests
    RUN_TEST(test_transverter_state_transitions);

    // M3: atomic toggle (dispatchToggle) inverts live cached state
    RUN_TEST(test_dispatch_toggle_processor_inverts_state);
    RUN_TEST(test_dispatch_toggle_attenuator_inverts_state);
    RUN_TEST(test_dispatch_toggle_preamp_inverts_state);
    RUN_TEST(test_dispatch_toggle_rit_inverts_state);
    RUN_TEST(test_dispatch_toggle_xit_inverts_state);
    RUN_TEST(test_dispatch_toggle_vox_inverts_state);
    RUN_TEST(test_dispatch_toggle_txatu_inverts_state);
    RUN_TEST(test_dispatch_toggle_reads_live_state_not_stale);

    // M3: multi-state cycle (dispatchCycleLocked) advances live cached state
    RUN_TEST(test_dispatch_cycle_nr_advances);
    RUN_TEST(test_dispatch_cycle_nb_advances);
    RUN_TEST(test_dispatch_cycle_nb_active_skips_off);
    RUN_TEST(test_dispatch_cycle_nb_clamps_invalid_state);
    RUN_TEST(test_dispatch_cycle_reads_live_state_not_stale);

    // Band memory slot cycling (long press BND+/BND-)
    RUN_TEST(test_band_up_long_press_cycles_slot_in_current_band);
    RUN_TEST(test_band_down_long_press_cycles_slot_in_current_band);
    RUN_TEST(test_band_slot_cycle_sends_no_mode_command);
    RUN_TEST(test_band_slot_cycle_leaves_band_number_unchanged);
    RUN_TEST(test_band_up_short_press_still_changes_band);
    RUN_TEST(test_band_up_short_press_uses_rx_vfo_band);
    RUN_TEST(test_band_slot_cycle_uses_rx_vfo_band);
    RUN_TEST(test_band_and_vfo_keys_drop_cached_mode_and_data);
    RUN_TEST(test_visual_scan_blocks_band_vfo_and_tx_keys);
    RUN_TEST(test_key_dropped_while_dispatch_lock_stuck);

    // PanelCycling pure helpers
    RUN_TEST(test_panel_next_band_steps_and_wraps);
    RUN_TEST(test_panel_band_slots_and_names);
    RUN_TEST(test_panel_mode_cycle_follows_band_sideband);
    RUN_TEST(test_panel_mode_cycle_normalizes_alternates);
    RUN_TEST(test_panel_alternate_mode_pairs);

    // Key binding table: same behaviour for every key code of a function, one gate
    RUN_TEST(test_long_press_popup_opens_while_key_held);
    RUN_TEST(test_lock_key_toggles_while_held_and_unlocks_when_locked);
    RUN_TEST(test_lock_key_announces_lk_to_ai_clients);
    RUN_TEST(test_locked_panel_blocks_long_press_popup);
    RUN_TEST(test_power_long_press_passes_interface_off_and_lock);
    RUN_TEST(test_key_up_keys_act_once_on_key_up);
    RUN_TEST(test_vox_long_press_sends_four_digit_delay);

    // R15 MOX toggle under the dispatch lock; R9 backlight through the display sink
    RUN_TEST(test_transmit_toggle_frame_truth_table);
    RUN_TEST(test_dispatch_toggle_transmit_reads_live_tx_state);
    RUN_TEST(test_power_short_press_backlight_honours_uide0);
    buttonHandlerTearDown();
}

#endif // CONFIG_RUN_UNIT_TESTS
