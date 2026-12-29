#include <string>
#include <vector>
#include <array>
#include <algorithm>
#include <charconv>
#include <memory>
#include "../../SerialHandler/include/SerialHandler.h"
#include "../include/ForwardingPolicy.h"
#include "../include/RadioManager.h"
#include "esp_log.h"
#include "unity.h"
#include "test_hooks.h"
#include "../../SerialHandler/mock/include/MockSerialHandler.h"
#include "include/CATTestUtils.h"
#include "DropLogThrottle.h"
#include "InterfaceSystemCommandHandler.h"
#include "StatusInfoCommandHandler.h"
#include "RadioTxCoalescer.h"
#include "RadioTxBarrier.h"
#include "RadioTxScheduler.h"
#include "BootSyncGate.h"
#include <cstring>

[[maybe_unused]] static auto TAG = "RADIOMANAGER_CAT_TEST";

namespace radio {
class TestRadioManager : public RadioManager {
public:
    TestRadioManager(MockSerialHandler &radioSerial, MockSerialHandler &usbSerial)
        : RadioManager(radioSerial, usbSerial), m_mockRadioSerial(radioSerial), m_mockUsbSerial(usbSerial)
    {}

    void resetMockSerials() const
    {
        m_mockRadioSerial.sentMessages.clear();
        m_mockRadioSerial.clearReceivedMessages();
        m_mockUsbSerial.sentMessages.clear();
        m_mockUsbSerial.clearReceivedMessages();
    }

    using RadioManager::sendBackgroundRadioCommand;

    MockSerialHandler &m_mockRadioSerial;
    MockSerialHandler &m_mockUsbSerial;
};
} // namespace radio

using radio::RadioTxScheduler;
using radio::TestRadioManager;

namespace {
MockSerialHandler mockRadioSerial;
MockSerialHandler mockUsbSerial;
// Only used by test_error_reply_routes_to_requesting_interface (Fix 9) to
// prove an error reply reaches the CDC1 client that sent the offending
// command rather than always landing on CDC0. Registered with
// testRadioManager->setUsbCdc1Serial() only for the duration of that test.
MockSerialHandler mockCdc1Serial;
TestRadioManager *testRadioManager = nullptr;
bool isInitialized = false;

void initializeSharedRadioManager()
{
    if (!isInitialized) {
        // Note: mockRadioSerial and mockUsbSerial are already constructed as static objects
        // Clear any previous state instead of reassigning
        mockRadioSerial.clearSentMessages();
        mockRadioSerial.clearReceivedMessages();
        mockUsbSerial.clearSentMessages();
        mockUsbSerial.clearReceivedMessages();
        testRadioManager = new TestRadioManager(mockRadioSerial, mockUsbSerial);

        // Start RadioManager tasks (required after constructor refactor)
        esp_err_t ret = testRadioManager->startTasks();
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to start RadioManager tasks");
        }

        isInitialized = true;
        ESP_LOGI(TAG, "Shared RadioManager initialized and tasks started");
    }
}

void setUpTestRadioManager()
{
    initializeSharedRadioManager();
    // Reset state between tests without recreating objects
    testRadioManager->resetMockSerials();
    testRadioManager->clearCommandCache();

    // The suite reuses one shared RadioManager, so per-client AI modes set by
    // an earlier AI test leak into later ones. Restore each field to its
    // RadioState default (the display defaults to AI2, the rest to AI0) so
    // AI-dependent tests start from a known baseline.
    auto &state = testRadioManager->getState();
    state.aiMode.store(0);
    state.catPorts[radio::CatPort::UsbCdc0].aiMode.store(radio::AiMode::Off);
    state.catPorts[radio::CatPort::UsbCdc1].aiMode.store(radio::AiMode::Off);
    state.catPorts[radio::CatPort::Tcp0].aiMode.store(radio::AiMode::Off);
    state.catPorts[radio::CatPort::Tcp1].aiMode.store(radio::AiMode::Off);
    state.catPorts[radio::CatPort::Display].aiMode.store(radio::AiMode::On);

    // The S-meter value and rate limit of the test before: a fast run starts the next test
    // within the rate limit, and its first SM would be held back.
    for (const radio::CatPort port : radio::ALL_CAT_PORTS) {
        radio::ForwardingPolicy::invalidateDedup("SM00000;", state.catPorts[port].forward);
    }

    // General isolation for band/memory tests.
    state.vfo.bandNumber.store(0);
    state.memory.memoryChannel.store(0);
}

void tearDownTestRadioManager()
{
    // Don't delete - just reset for next test
    if (testRadioManager) {
        testRadioManager->resetMockSerials();
    }
}

void cleanupSharedRadioManager()
{
    if (testRadioManager) {
        delete testRadioManager;
        testRadioManager = nullptr;
        isInitialized = false;
    }
}

[[maybe_unused]] void printDumpQueue()
{
    ESP_LOGI("MockSerial", "=== USB sentMessages ===");
    for (const auto &msg : mockUsbSerial.sentMessages) {
        ESP_LOGI("MockSerial", "USB: %s", msg.c_str());
    }

    ESP_LOGI("MockSerial", "=== Radio sentMessages ===");
    for (const auto &msg : mockRadioSerial.sentMessages) {
        ESP_LOGI("MockSerial", "Radio: %s", msg.c_str());
    }
}

void test_parseLocalRequest_PS()
{
    setUpTestRadioManager();

    // Check initial power state (should be off by default)
    TEST_ASSERT_EQUAL(0, testRadioManager->getPowerState());

    // Simulate radio response PS1; (power on)
    testRadioManager->getRemoteCATHandler().parseMessage("PS1;");
    TEST_ASSERT_EQUAL(1, testRadioManager->getPowerState());

    // Clear the cache to ensure PS query goes to radio instead of using cached response
    testRadioManager->clearCommandCache();
    mockRadioSerial.sentMessages.clear();

    // Test local PS query - should send query to radio since cache is cleared
    testRadioManager->getLocalCATHandler().parseMessage("PS;");

    // Verify the query was sent to radio
    TEST_ASSERT_EQUAL(1, mockRadioSerial.sentMessages.size());
    TEST_ASSERT_EQUAL_STRING("PS;", mockRadioSerial.sentMessages.back().c_str());

    // Simulate radio response PS0; (power off)
    testRadioManager->getRemoteCATHandler().parseMessage("PS0;");
    TEST_ASSERT_EQUAL(0, testRadioManager->getPowerState());
    tearDownTestRadioManager();
}

// Regression: a PC CAT client polling PS; after a user power-off must not be
// forwarded to the radio, otherwise the traffic wakes the RRC-1258 back up.
void test_localPSQuery_notForwardedAfterUserPowerOff()
{
    setUpTestRadioManager();

    testRadioManager->getRemoteCATHandler().parseMessage("PS1;");
    TEST_ASSERT_EQUAL(1, testRadioManager->getPowerState());

    // User powers off locally (sends PS0; x3 to the radio inline in unit tests)
    testRadioManager->getLocalCATHandler().parseMessage("PS0;");
    TEST_ASSERT_TRUE(testRadioManager->getState().powerOffRequestTime.load() > 0);

    // Expire the PS cache so the query would otherwise be forwarded
    testRadioManager->clearCommandCache();
    mockRadioSerial.sentMessages.clear();
    mockUsbSerial.sentMessages.clear();

    testRadioManager->getLocalCATHandler().parseMessage("PS;");

    const bool forwardedWhileOff = std::find(mockRadioSerial.sentMessages.begin(), mockRadioSerial.sentMessages.end(),
                                             "PS;") != mockRadioSerial.sentMessages.end();
    TEST_ASSERT_FALSE_MESSAGE(forwardedWhileOff, "PS; must not reach the radio after user power-off");
    const bool answeredOff = std::find(mockUsbSerial.sentMessages.begin(), mockUsbSerial.sentMessages.end(), "PS0;") !=
                             mockUsbSerial.sentMessages.end();
    TEST_ASSERT_TRUE_MESSAGE(answeredOff, "Requester should be answered PS0; from local state");

    // User powers on again: forwarding resumes
    testRadioManager->getLocalCATHandler().parseMessage("PS1;");
    TEST_ASSERT_TRUE(testRadioManager->getState().powerOffRequestTime.load() == 0);

    testRadioManager->clearCommandCache();
    mockRadioSerial.sentMessages.clear();

    testRadioManager->getLocalCATHandler().parseMessage("PS;");

    const bool forwardedAfterOn = std::find(mockRadioSerial.sentMessages.begin(), mockRadioSerial.sentMessages.end(),
                                            "PS;") != mockRadioSerial.sentMessages.end();
    TEST_ASSERT_TRUE_MESSAGE(forwardedAfterOn, "PS; should be forwarded to the radio after local PS1");

    // Leave the shared RadioManager powered off like test_parseLocalRequest_PS does
    testRadioManager->getRemoteCATHandler().parseMessage("PS0;");
    TEST_ASSERT_EQUAL(0, testRadioManager->getPowerState());
    tearDownTestRadioManager();
}

void test_parseRemoteResponse_RX()
{
    setUpTestRadioManager();
    testRadioManager->getRemoteCATHandler().parseMessage("RX;");
    // Verify the response was handled (exact behavior depends on implementation)
    tearDownTestRadioManager();
}

void test_parseRemoteResponse_TX()
{
    setUpTestRadioManager();
    testRadioManager->getRemoteCATHandler().parseMessage("TX0;");
    tearDownTestRadioManager();
    // Verify the response was handled (exact behavior depends on implementation)
}

void test_parseLocalRequest_FA()
{
    setUpTestRadioManager();

    // Clear cache and serial messages for clean test state
    testRadioManager->clearCommandCache();
    mockRadioSerial.sentMessages.clear();

    // Test FA set command
    testRadioManager->getLocalCATHandler().parseMessage("FA00014150000;");

    // Should send to radio
    TEST_ASSERT_FALSE(mockRadioSerial.sentMessages.empty());

    // Check that the FA set command was sent (may not be the last message)
    bool foundFACommand = false;
    for (const auto &msg : mockRadioSerial.sentMessages) {
        if (msg == "FA00014150000;") {
            foundFACommand = true;
            break;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(foundFACommand, "FA00014150000; command not found in sent messages");

    // Simulate radio response
    testRadioManager->getRemoteCATHandler().parseMessage("FA00014150000;");

    // Check frequency was updated in state (avoid Unity 64-bit issues)
    constexpr uint64_t expectedFreq = 14150000ULL;
    const uint64_t actualFreq = testRadioManager->getVfoAFrequency();
    TEST_ASSERT_EQUAL_UINT32(static_cast<uint32_t>(expectedFreq), static_cast<uint32_t>(actualFreq));
    tearDownTestRadioManager();
}

void test_parseLocalRequest_MD()
{
    setUpTestRadioManager();

    // Test MD set command
    testRadioManager->getLocalCATHandler().parseMessage("MD2;");

    // Should send to radio
    TEST_ASSERT_FALSE(mockRadioSerial.sentMessages.empty());

    // Check that the MD set command was sent (may not be the last message)
    bool foundMDCommand = false;
    for (const auto &msg : mockRadioSerial.sentMessages) {
        if (msg == "MD2;") {
            foundMDCommand = true;
            break;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(foundMDCommand, "MD2; command not found in sent messages");

    // Simulate radio response
    testRadioManager->getRemoteCATHandler().parseMessage("MD2;");

    // Check mode was updated
    TEST_ASSERT_EQUAL(2, testRadioManager->getState().vfo.mode.load());
    tearDownTestRadioManager();
}

void test_parseLocalRequest_AI()
{
    setUpTestRadioManager();

    // Test AI query
    testRadioManager->getLocalCATHandler().parseMessage("AI;");

    // AI queries are handled locally and do NOT get forwarded to radio
    // This is correct behavior - AI mode is managed independently for USB/Display/Radio
    TEST_ASSERT_TRUE(mockRadioSerial.sentMessages.empty());

    // Should respond to USB instead
    TEST_ASSERT_FALSE(mockUsbSerial.sentMessages.empty());
    TEST_ASSERT_EQUAL_STRING("AI0;", mockUsbSerial.sentMessages.back().c_str());
    tearDownTestRadioManager();
}

void test_IF_command_parsing_and_building()
{
    setUpTestRadioManager();

    // Prime the IF cache with a basic response
    const std::string basicIFResponse = "IF00014150000      000000022020000000;";
    testRadioManager->getRemoteCATHandler().parseMessage(basicIFResponse);
    mockRadioSerial.sentMessages.clear(); // Clear the setup messages

    // Test IF query - should respond from cache, NOT send to radio
    testRadioManager->getLocalCATHandler().parseMessage("IF;");

    // Should NOT send to radio (responds from cache)
    TEST_ASSERT_TRUE(mockRadioSerial.sentMessages.empty());

    // Should respond to USB with cached IF data
    TEST_ASSERT_FALSE(mockUsbSerial.sentMessages.empty());

    // Simulate complex IF response from radio
    const std::string ifResponse = "IF00028360000      000000014020010080;";

    // Clear cache and simulate USB query for IF to establish query tracking
    testRadioManager->clearCommandCache();
    mockRadioSerial.sentMessages.clear();
    mockUsbSerial.sentMessages.clear();
    testRadioManager->getLocalCATHandler().parseMessage("IF;");

    // Clear USB messages to isolate the radio response forwarding
    mockUsbSerial.sentMessages.clear();

    // Parse radio IF response - this should forward to USB
    testRadioManager->getRemoteCATHandler().parseMessage(ifResponse);

    // Verify the radio IF response was forwarded to USB
    TEST_ASSERT_FALSE(mockUsbSerial.sentMessages.empty());
    TEST_ASSERT_EQUAL_STRING(ifResponse.c_str(), mockUsbSerial.sentMessages.back().c_str());
    tearDownTestRadioManager();
}

void test_transverter_functions()
{
    setUpTestRadioManager();

    // Test transverter state tracking
    testRadioManager->getRemoteCATHandler().parseMessage("EX05600001;");

    // Check transverter state was updated
    TEST_ASSERT_TRUE(testRadioManager->getState().transverter);

    // Test turning off transverter
    testRadioManager->getRemoteCATHandler().parseMessage("EX05600000;");
    TEST_ASSERT_FALSE(testRadioManager->getState().transverter);
    tearDownTestRadioManager();
}

void test_data_mode_functions()
{
    setUpTestRadioManager();

    // Test data mode setting
    testRadioManager->setDataMode(1);
    TEST_ASSERT_EQUAL(1, testRadioManager->getState().vfo.dataMode.load());

    testRadioManager->setDataMode(0);
    TEST_ASSERT_EQUAL(0, testRadioManager->getState().vfo.dataMode.load());
    tearDownTestRadioManager();
}

void test_split_functions()
{
    setUpTestRadioManager();

    // Test split enable
    testRadioManager->enableSplit(true);

    // Should send VV; FR0; FT1; commands
    TEST_ASSERT_TRUE(mockRadioSerial.sentMessages.size() >= 3);

    // Test split disable
    testRadioManager->disableSplit();

    // Should send additional commands
    TEST_ASSERT_TRUE(mockRadioSerial.sentMessages.size() >= 5);
    tearDownTestRadioManager();
}

void test_gain_and_shift_functions()
{
    setUpTestRadioManager();

    // Test AF gain setting
    testRadioManager->setAfGain(50);
    TEST_ASSERT_FALSE(mockRadioSerial.sentMessages.empty());

    setUpTestRadioManager();

    // Test RF gain setting
    testRadioManager->setRfGain(75);
    TEST_ASSERT_FALSE(mockRadioSerial.sentMessages.empty());
    tearDownTestRadioManager();
}

void test_power_state_functions()
{
    setUpTestRadioManager();

    // Simulate power on response
    testRadioManager->getRemoteCATHandler().parseMessage("PS1;");
    TEST_ASSERT_EQUAL(1, testRadioManager->getOnOffState());
    TEST_ASSERT_EQUAL(radio::PowerState::On, testRadioManager->getPowerState());

    // Simulate power off response
    testRadioManager->getRemoteCATHandler().parseMessage("PS0;");
    TEST_ASSERT_EQUAL(0, testRadioManager->getOnOffState());
    TEST_ASSERT_EQUAL(radio::PowerState::Off, testRadioManager->getPowerState());
    tearDownTestRadioManager();
}

void test_utility_functions()
{
    // Test array conversion utilities
    constexpr std::array<char, 12> freqArray = {'1', '4', '1', '5', '0', '0', '0', '0', '\0'};
    const uint64_t freq = test_utils::arrayToUint64(freqArray);
    // Use compatible assertion for 64-bit values to avoid Unity 64-bit support issues
    TEST_ASSERT_EQUAL_UINT32(14150000UL, static_cast<uint32_t>(freq));

    constexpr std::array<char, 9> uint8Array3 = {'0', '5', '\0'};
    const uint8_t val3 = test_utils::arrayToUint8(uint8Array3);
    TEST_ASSERT_EQUAL(5, val3);
    tearDownTestRadioManager();
}

void test_forward_EX_query_response()
{
    setUpTestRadioManager();

    // Send local EX query
    testRadioManager->getLocalCATHandler().parseMessage("EX0060000;");

    // Should forward to radio
    TEST_ASSERT_FALSE(mockRadioSerial.sentMessages.empty());
    TEST_ASSERT_EQUAL_STRING("EX0060000;", mockRadioSerial.sentMessages.back().c_str());

    // Simulate radio response
    testRadioManager->getRemoteCATHandler().parseMessage("EX006000005;");

    // Should forward to USB - search through all messages
    TEST_ASSERT_FALSE(mockUsbSerial.sentMessages.empty());
    bool foundEXResponse = false;
    for (const auto &msg : mockUsbSerial.sentMessages) {
        if (msg == "EX006000005;") {
            foundEXResponse = true;
            break;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(foundEXResponse, "Expected EX006000005; in USB messages");
    tearDownTestRadioManager();
}

void test_transverter_state_transitions()
{
    setUpTestRadioManager();

    // Test transverter enable
    testRadioManager->getRemoteCATHandler().parseMessage("EX05600001;");
    TEST_ASSERT_EQUAL(1, testRadioManager->getState().transverter ? 1 : 0);

    // Test transverter disable
    testRadioManager->getRemoteCATHandler().parseMessage("EX05600000;");
    TEST_ASSERT_EQUAL(0, testRadioManager->getState().transverter ? 1 : 0);
    tearDownTestRadioManager();
}

// ============== COMPREHENSIVE CAT COMMAND TESTS ==============

void test_AC_antenna_tuner_commands()
{
    setUpTestRadioManager();

    // Prime cache with a simulated radio response first
    testRadioManager->getRemoteCATHandler().parseMessage("AC111;");
    mockRadioSerial.sentMessages.clear(); // Clear setup messages

    // Test AC read query - should use cached data, not query radio
    testRadioManager->getLocalCATHandler().parseMessage("AC;");

    // Should NOT send query to radio (cache is fresh)
    TEST_ASSERT_TRUE(mockRadioSerial.sentMessages.empty());
    // Should respond with cached data to USB
    TEST_ASSERT_FALSE(mockUsbSerial.sentMessages.empty());

    // Test AC set command
    testRadioManager->getLocalCATHandler().parseMessage("AC111;");
    TEST_ASSERT_EQUAL_STRING("AC111;", mockRadioSerial.sentMessages.back().c_str());

    // Simulate radio response
    testRadioManager->getRemoteCATHandler().parseMessage("AC111;");
    TEST_ASSERT_FALSE(mockUsbSerial.sentMessages.empty());
    tearDownTestRadioManager();
}

void test_AC_tuner_setting_follows_current_band()
{
    setUpTestRadioManager();
    auto &state = testRadioManager->getState();
    const bool previousPowerOn = state.powerOn.load();
    state.powerOn.store(true); // the band ATU policy is only applied while powered on
    state.vfo.currentRxVfo.store(0);
    testRadioManager->updateVfoAFrequency(14074000); // 20 m
    state.arci.tunerConfiguredBands.store(0);
    state.arci.tunerEnabledBands.store(0);
    mockRadioSerial.sentMessages.clear();

    // AC010; sets TX-AT IN; RX-AT is read-only on the TS-590SG.
    testRadioManager->getLocalCATHandler().parseMessage("AC010;");
    const uint16_t twentyMeters = static_cast<uint16_t>(1U << 4);
    TEST_ASSERT_EQUAL_UINT16(twentyMeters, state.arci.tunerConfiguredBands.load());
    TEST_ASSERT_EQUAL_UINT16(twentyMeters, state.arci.tunerEnabledBands.load());

    // An unconfigured band defaults to bypass and is applied on the RX band change.
    mockRadioSerial.sentMessages.clear();
    testRadioManager->updateVfoAFrequency(7100000);
    TEST_ASSERT_EQUAL_STRING("AC000;", mockRadioSerial.sentMessages.back().c_str());

    // Returning to the configured band restores TX-AT IN without attempting
    // to set RX-AT.
    mockRadioSerial.sentMessages.clear();
    testRadioManager->updateVfoAFrequency(14074000);
    TEST_ASSERT_EQUAL_STRING("AC010;", mockRadioSerial.sentMessages.back().c_str());
    state.powerOn.store(previousPowerOn);
    tearDownTestRadioManager();
}

void test_AC_tune_start_enables_band_and_does_not_block_band_change()
{
    setUpTestRadioManager();
    auto &state = testRadioManager->getState();
    const bool previousPowerOn = state.powerOn.load();
    state.powerOn.store(true); // the band ATU policy is only applied while powered on
    state.vfo.currentRxVfo.store(0);
    testRadioManager->updateVfoAFrequency(14074000); // 20 m
    state.arci.tunerConfiguredBands.store(0);
    state.arci.tunerEnabledBands.store(0);
    state.tx.atTuning.store(false);
    mockRadioSerial.sentMessages.clear();

    // The panel's long press sends AC111; it must record that this band uses ATU.
    testRadioManager->getLocalCATHandler().parseMessage("AC111;");
    const uint16_t twentyMeters = static_cast<uint16_t>(1U << 4);
    TEST_ASSERT_EQUAL_UINT16(twentyMeters, state.arci.tunerConfiguredBands.load());
    TEST_ASSERT_EQUAL_UINT16(twentyMeters, state.arci.tunerEnabledBands.load());
    TEST_ASSERT_TRUE(state.tx.atTuning.load());

    // An ATU completion response is optional. The later band policy uses AC...0
    // directly, so it is not blocked by the unresolved AC111 tune action.
    mockRadioSerial.sentMessages.clear();
    testRadioManager->updateVfoAFrequency(7100000);
    TEST_ASSERT_EQUAL_STRING("AC000;", mockRadioSerial.sentMessages.back().c_str());
    TEST_ASSERT_FALSE(state.tx.atTuning.load());
    state.powerOn.store(previousPowerOn);
    tearDownTestRadioManager();
}

// Regression: at startup the NVS load applied the ATU policy to a radio that was
// still off and marked the AC cache fresh, so the policy never reached the radio
// after power-on. While off the apply must neither send nor touch the cache.
void test_AC_tuner_setting_not_applied_while_powered_off()
{
    setUpTestRadioManager();
    auto &state = testRadioManager->getState();
    const bool previousPowerOn = state.powerOn.load();
    const uint16_t twentyMeters = static_cast<uint16_t>(1U << 4);
    state.vfo.currentRxVfo.store(0);
    state.powerOn.store(false);
    testRadioManager->updateVfoAFrequency(14074000); // 20 m
    state.arci.tunerConfiguredBands.store(twentyMeters);
    state.arci.tunerEnabledBands.store(twentyMeters);
    state.tx.txAtIn.store(false);
    testRadioManager->clearCommandCache();
    mockRadioSerial.sentMessages.clear();

    testRadioManager->applyCurrentBandTunerSetting();
    TEST_ASSERT_TRUE_MESSAGE(mockRadioSerial.sentMessages.empty(), "No AC set while the radio is off");
    TEST_ASSERT_TRUE(state.commandCache.get("AC") == 0);
    TEST_ASSERT_FALSE(state.tx.txAtIn.load());

    // Power-on (boot sequence) applies the saved policy.
    state.powerOn.store(true);
    testRadioManager->applyCurrentBandTunerSetting();
    TEST_ASSERT_FALSE(mockRadioSerial.sentMessages.empty());
    TEST_ASSERT_EQUAL_STRING("AC010;", mockRadioSerial.sentMessages.back().c_str());
    TEST_ASSERT_TRUE(state.tx.txAtIn.load());

    state.powerOn.store(previousPowerOn);
    tearDownTestRadioManager();
}

void test_AG_AF_gain_commands()
{
    setUpTestRadioManager();

    // Prime cache with a simulated radio response first
    testRadioManager->getRemoteCATHandler().parseMessage("AG0100;");
    mockRadioSerial.sentMessages.clear(); // Clear setup messages

    // Test AG read - should respond from cache, not send to radio
    testRadioManager->getLocalCATHandler().parseMessage("AG0;");
    TEST_ASSERT_TRUE(mockRadioSerial.sentMessages.empty());
    // Should respond with cached data to USB
    TEST_ASSERT_FALSE(mockUsbSerial.sentMessages.empty());

    // Test AG set with various values
    testRadioManager->getLocalCATHandler().parseMessage("AG0050;");
    test_utils::CATTestHelper::assertForwardedToRadio(mockRadioSerial, "AG0050;");

    testRadioManager->getLocalCATHandler().parseMessage("AG0255;");
    test_utils::CATTestHelper::assertForwardedToRadio(mockRadioSerial, "AG0255;");

    // The only spec read is AG0;. A bare AG; is answered with ?; and never reaches the radio.
    mockRadioSerial.clearSentMessages();
    mockUsbSerial.sentMessages.clear();
    testRadioManager->getLocalCATHandler().parseMessage("AG;");
    TEST_ASSERT_TRUE(mockRadioSerial.sentMessages.empty());
    TEST_ASSERT_FALSE(mockUsbSerial.sentMessages.empty());
    TEST_ASSERT_EQUAL_STRING("?;", mockUsbSerial.sentMessages.back().c_str());
    tearDownTestRadioManager();
}

void test_AI_auto_information_commands()
{
    setUpTestRadioManager();

    // Reset AI coordination state to prevent debouncing from previous tests
    testRadioManager->getState().lastAiCoordinationTime.store(0);
    testRadioManager->getState().catPorts[radio::CatPort::UsbCdc0].aiMode.store(radio::AiMode::Off);
    testRadioManager->getState().catPorts[radio::CatPort::UsbCdc1].aiMode.store(radio::AiMode::Off);
    testRadioManager->getState().catPorts[radio::CatPort::Display].aiMode.store(
        radio::AiMode::On); // Default display mode

    // The physical radio is an ARCI collector and therefore stays at least AI2.
    // So AI0 from USB still results in AI2 being sent to the radio.
    testRadioManager->getLocalCATHandler().parseMessage("AI0;");
    test_utils::CATTestHelper::assertForwardedToRadio(mockRadioSerial, "AI2;"); // Collector mode

    mockRadioSerial.clearSentMessages();

    // Reset debounce timer to allow immediate second AI command (debounce interval is 200ms)
    testRadioManager->getState().lastAiCoordinationTime.store(0);

    testRadioManager->getLocalCATHandler().parseMessage("AI2;");
    test_utils::CATTestHelper::assertForwardedToRadio(mockRadioSerial, "AI2;");

    // Simulate radio response
    testRadioManager->getRemoteCATHandler().parseMessage("AI2;");
    tearDownTestRadioManager();
}

// Test: AI0 is a SET, so the radio's internal AI answer must not leak back to
// that interface as a query response. Unsolicited state updates remain blocked.
void test_AI0_set_suppresses_internal_radio_AI_and_unsolicited_updates()
{
    setUpTestRadioManager();

    auto &state = testRadioManager->getState();
    state.lastAiCoordinationTime.store(0);
    state.catPorts[radio::CatPort::UsbCdc0].aiMode.store(radio::AiMode::Off);
    state.catPorts[radio::CatPort::UsbCdc1].aiMode.store(radio::AiMode::Off);
    state.catPorts[radio::CatPort::Tcp0].aiMode.store(radio::AiMode::Off);
    state.catPorts[radio::CatPort::Tcp1].aiMode.store(radio::AiMode::Off);
    state.catPorts[radio::CatPort::Display].aiMode.store(radio::AiMode::Off);
    mockRadioSerial.clearSentMessages();
    mockUsbSerial.clearSentMessages();

    // This is a SET on CDC0. ARCI still keeps the physical radio in collector mode.
    testRadioManager->getLocalCATHandler().parseMessage("AI0;");
    TEST_ASSERT_TRUE(state.catPorts.aiMode(radio::CatPort::UsbCdc0) == radio::AiMode::Off);
    test_utils::CATTestHelper::assertForwardedToRadio(mockRadioSerial, "AI2;");

    // The AI2 answer belongs to ARCI's internal coordination query, not to CDC0.
    mockUsbSerial.clearSentMessages();
    testRadioManager->getRemoteCATHandler().parseMessage("AI2;");
    testRadioManager->getRemoteCATHandler().parseMessage("FA00014074000;");
    TEST_ASSERT_TRUE_MESSAGE(mockUsbSerial.sentMessages.empty(),
                             "AI0 SET must not leak internal AI or unsolicited radio frames");

    // A real AI; query is still answered locally with the interface's virtual mode.
    mockRadioSerial.clearSentMessages();
    testRadioManager->getLocalCATHandler().parseMessage("AI;");
    TEST_ASSERT_TRUE_MESSAGE(mockRadioSerial.sentMessages.empty(), "AI; must remain local");
    TEST_ASSERT_FALSE(mockUsbSerial.sentMessages.empty());
    TEST_ASSERT_EQUAL_STRING("AI0;", mockUsbSerial.sentMessages.back().c_str());
    tearDownTestRadioManager();
}

void test_radio_AI_answer_is_not_exposed_to_CAT_clients()
{
    setUpTestRadioManager();

    auto &state = testRadioManager->getState();
    state.catPorts[radio::CatPort::UsbCdc0].aiMode.store(radio::AiMode::On);
    state.catPorts[radio::CatPort::UsbCdc1].aiMode.store(radio::AiMode::On);
    state.catPorts[radio::CatPort::Tcp0].aiMode.store(radio::AiMode::On);
    state.catPorts[radio::CatPort::Tcp1].aiMode.store(radio::AiMode::On);
    mockUsbSerial.clearSentMessages();

    // AI2; is the physical collector's acknowledgement, not an external
    // interface response, even when a client has AI2 enabled.
    testRadioManager->getRemoteCATHandler().parseMessage("AI2;");
    TEST_ASSERT_TRUE_MESSAGE(mockUsbSerial.sentMessages.empty(),
                             "Physical radio AI answer must remain internal to ARCI");
    state.catPorts[radio::CatPort::UsbCdc0].aiMode.store(radio::AiMode::Off);
    state.catPorts[radio::CatPort::UsbCdc1].aiMode.store(radio::AiMode::Off);
    state.catPorts[radio::CatPort::Tcp0].aiMode.store(radio::AiMode::Off);
    state.catPorts[radio::CatPort::Tcp1].aiMode.store(radio::AiMode::Off);
    tearDownTestRadioManager();
}

void test_query_origin_rejects_hash_collision()
{
    setUpTestRadioManager();
    mockUsbSerial.clearSentMessages();

    // EM and AI intentionally share the compact origin-table hash. The exact
    // prefix check must prevent an EM query from claiming an AI answer.
    testRadioManager->noteQueryOrigin("EM", radio::CommandSource::UsbCdc0, 1);
    const auto matched = testRadioManager->routeMatchedAnswerWithSource("AI", "AI2;", 2);
    TEST_ASSERT_FALSE_MESSAGE(matched.has_value(), "Origin hash collision must not route an AI answer");
    TEST_ASSERT_TRUE(mockUsbSerial.sentMessages.empty());
    tearDownTestRadioManager();
}

void test_BC_beat_cancel_commands()
{
    setUpTestRadioManager();

    // Test BC read and set
    testRadioManager->getLocalCATHandler().parseMessage("BC;");
    testRadioManager->getLocalCATHandler().parseMessage("BC1;");
    test_utils::CATTestHelper::assertForwardedToRadio(mockRadioSerial, "BC1;");
    tearDownTestRadioManager();
}

void test_BD_band_commands()
{
    setUpTestRadioManager();

    // Test band selection
    testRadioManager->getLocalCATHandler().parseMessage("BD03;"); // 40m
    TEST_ASSERT_EQUAL_STRING("BD03;", mockRadioSerial.sentMessages.back().c_str());

    testRadioManager->getLocalCATHandler().parseMessage("BD05;"); // 20m
    TEST_ASSERT_EQUAL_STRING("BD05;", mockRadioSerial.sentMessages.back().c_str());
    tearDownTestRadioManager();
}

void test_BU_band_up_down_commands()
{
    setUpTestRadioManager();

    // Test BU (Band Up) with valid band parameters per TS-590SG specification
    testRadioManager->getLocalCATHandler().parseMessage("BU05;"); // Band up to 20m
    TEST_ASSERT_FALSE(mockRadioSerial.sentMessages.empty());
    TEST_ASSERT_EQUAL_STRING("BU05;", mockRadioSerial.sentMessages.back().c_str());

    testRadioManager->getLocalCATHandler().parseMessage("BU03;"); // Band up to 40m
    TEST_ASSERT_EQUAL_STRING("BU03;", mockRadioSerial.sentMessages.back().c_str());

    TEST_ASSERT_TRUE(mockRadioSerial.sentMessages.size() >= 2);
    tearDownTestRadioManager();
}

void test_BY_busy_commands()
{
    setUpTestRadioManager();

    // Test busy status
    testRadioManager->getLocalCATHandler().parseMessage("BY;");

    // Simulate radio busy response
    testRadioManager->getRemoteCATHandler().parseMessage("BY10;");
    tearDownTestRadioManager();
}

void test_CA_CW_break_in_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("CA;");
    testRadioManager->getLocalCATHandler().parseMessage("CA1;");
    TEST_ASSERT_EQUAL_STRING("CA1;", mockRadioSerial.sentMessages.back().c_str());
    tearDownTestRadioManager();
}

void test_CG_carrier_gain_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("CG000;");
    testRadioManager->getLocalCATHandler().parseMessage("CG100;");
    TEST_ASSERT_EQUAL_STRING("CG100;", mockRadioSerial.sentMessages.back().c_str());
    tearDownTestRadioManager();
}

void test_CT_CTCSS_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("CT;");
    testRadioManager->getLocalCATHandler().parseMessage("CT1;");

    tearDownTestRadioManager();
}

void test_DA_data_mode_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("DA;");
    testRadioManager->getLocalCATHandler().parseMessage("DA1;");

    // Simulate response
    testRadioManager->getRemoteCATHandler().parseMessage("DA1;");
    TEST_ASSERT_EQUAL(1, testRadioManager->getState().vfo.dataMode.load());

    tearDownTestRadioManager();
}

void test_DN_microphone_down_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("DN;");
    testRadioManager->getLocalCATHandler().parseMessage("DN12;");
    tearDownTestRadioManager();
}

void test_FB_VFO_B_frequency_commands()
{
    setUpTestRadioManager();
    // Test FB read
    testRadioManager->getLocalCATHandler().parseMessage("FB;");

    // Test FB set
    testRadioManager->getLocalCATHandler().parseMessage("FB00007100000;");
    test_utils::CATTestHelper::assertForwardedToRadio(mockRadioSerial, "FB00007100000;");

    // Simulate radio response
    testRadioManager->getRemoteCATHandler().parseMessage("FB00007100000;");
    TEST_ASSERT_EQUAL_UINT32(static_cast<uint32_t>(7100000ULL),
                             static_cast<uint32_t>(testRadioManager->getVfoBFrequency()));
    tearDownTestRadioManager();
}

void test_FL_IF_filter_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("FL;");
    testRadioManager->getLocalCATHandler().parseMessage("FL1;");
    testRadioManager->getLocalCATHandler().parseMessage("FL2;");
    tearDownTestRadioManager();
}

// === UIFF: IF-filter follow on split + CW ===

// Put the radio into split CW with the given RX VFO while the policy is disabled,
// so no automatic filter change happens during setup.
void setUpAutoFilterScenario(const uint8_t rxVfo, const int initialFilter)
{
    auto &state = testRadioManager->getState();
    state.arci.autoFilterBSplitCw.store(false);
    state.vfo.currentTxVfo.store(rxVfo == 0 ? 1 : 0); // opposite VFO -> split active
    testRadioManager->updateRxVfo(rxVfo);
    testRadioManager->updateMode(3); // CW
    state.rx.ifFilter.store(initialFilter);
    testRadioManager->resetMockSerials();
}

bool sentFilterCommand(const std::string &expected)
{
    return std::any_of(mockRadioSerial.sentMessages.begin(), mockRadioSerial.sentMessages.end(),
                       [&expected](const std::string &msg) { return msg.find(expected) != std::string::npos; });
}

bool sentAnyFilterCommand()
{
    return sentFilterCommand("FL1;") || sentFilterCommand("FL2;");
}

void test_uiff_enable_applies_filter_immediately()
{
    setUpTestRadioManager();
    setUpAutoFilterScenario(1, 1); // RX on VFO B, filter currently A

    testRadioManager->getLocalCATHandler().parseMessage("UIFF1;");

    TEST_ASSERT_TRUE(testRadioManager->getState().arci.autoFilterBSplitCw.load());
    TEST_ASSERT_TRUE(sentFilterCommand("FL2;"));
    TEST_ASSERT_EQUAL_INT(2, testRadioManager->getState().rx.ifFilter.load());

    testRadioManager->getState().arci.autoFilterBSplitCw.store(false);
    tearDownTestRadioManager();
}

void test_uiff_filter_follows_rx_vfo()
{
    setUpTestRadioManager();
    setUpAutoFilterScenario(1, 2); // RX on VFO B, filter already B
    testRadioManager->getState().arci.autoFilterBSplitCw.store(true);
    testRadioManager->resetMockSerials();

    // Move RX to VFO A with TX on VFO B -> still split
    testRadioManager->getState().vfo.currentTxVfo.store(1);
    testRadioManager->updateRxVfo(0);
    TEST_ASSERT_TRUE(sentFilterCommand("FL1;"));
    TEST_ASSERT_EQUAL_INT(1, testRadioManager->getState().rx.ifFilter.load());

    // Back to VFO B
    testRadioManager->resetMockSerials();
    testRadioManager->getState().vfo.currentTxVfo.store(0);
    testRadioManager->updateRxVfo(1);
    TEST_ASSERT_TRUE(sentFilterCommand("FL2;"));
    TEST_ASSERT_EQUAL_INT(2, testRadioManager->getState().rx.ifFilter.load());

    testRadioManager->getState().arci.autoFilterBSplitCw.store(false);
    tearDownTestRadioManager();
}

void test_uiff_leaving_split_does_not_revert_filter()
{
    setUpTestRadioManager();
    setUpAutoFilterScenario(1, 2); // RX on VFO B, filter B
    testRadioManager->getState().arci.autoFilterBSplitCw.store(true);

    // TX follows RX -> simplex, split off
    testRadioManager->updateTxVfo(1);
    testRadioManager->resetMockSerials();
    testRadioManager->updateSplitEnabled(false);

    TEST_ASSERT_FALSE(sentAnyFilterCommand());
    TEST_ASSERT_EQUAL_INT(2, testRadioManager->getState().rx.ifFilter.load());

    testRadioManager->getState().arci.autoFilterBSplitCw.store(false);
    tearDownTestRadioManager();
}

void test_uiff_disabled_never_changes_filter()
{
    setUpTestRadioManager();
    setUpAutoFilterScenario(1, 1); // RX on VFO B, filter A, policy disabled

    testRadioManager->updateRxVfo(0);
    testRadioManager->getState().vfo.currentTxVfo.store(0);
    testRadioManager->updateRxVfo(1);
    testRadioManager->updateMode(3);

    TEST_ASSERT_FALSE(sentAnyFilterCommand());
    TEST_ASSERT_EQUAL_INT(1, testRadioManager->getState().rx.ifFilter.load());
    tearDownTestRadioManager();
}

void test_uiff_cw_rev_also_triggers()
{
    setUpTestRadioManager();
    setUpAutoFilterScenario(1, 1); // RX on VFO B, filter A (helper sets mode to CW)
    testRadioManager->getState().arci.autoFilterBSplitCw.store(true);
    testRadioManager->resetMockSerials();

    testRadioManager->updateMode(7); // CW-REV

    TEST_ASSERT_TRUE(sentFilterCommand("FL2;"));
    TEST_ASSERT_EQUAL_INT(2, testRadioManager->getState().rx.ifFilter.load());

    testRadioManager->getState().arci.autoFilterBSplitCw.store(false);
    tearDownTestRadioManager();
}

void test_FR_function_receive_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("FR;");
    testRadioManager->getLocalCATHandler().parseMessage("FR0;");
    testRadioManager->getLocalCATHandler().parseMessage("FR1;");
    tearDownTestRadioManager();
}

void test_FS_fine_step_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("FS;");
    testRadioManager->getLocalCATHandler().parseMessage("FS1;");
    tearDownTestRadioManager();
}

void test_FT_function_transmit_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("FT;");
    testRadioManager->getLocalCATHandler().parseMessage("FT0;");
    testRadioManager->getLocalCATHandler().parseMessage("FT1;");
    tearDownTestRadioManager();
}

void test_FW_DSP_filter_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("FW;");
    testRadioManager->getLocalCATHandler().parseMessage("FW1500;");
    tearDownTestRadioManager();
}

void test_GT_AGC_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("GT;");
    testRadioManager->getLocalCATHandler().parseMessage("GT03;");
    tearDownTestRadioManager();
}

void test_ID_radio_identification_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("ID;");

    // Simulate radio response
    testRadioManager->getRemoteCATHandler().parseMessage("ID023;");
    tearDownTestRadioManager();
}

void test_IS_DSP_filter_shift_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("IS;");
    testRadioManager->getLocalCATHandler().parseMessage("IS 0300;");
    testRadioManager->getLocalCATHandler().parseMessage("IS 1000;");
    tearDownTestRadioManager();
}

// IS sets are stored and sent as the shift the radio applies (CW: 300-1000 Hz,
// 50 Hz steps), so a cached IS; matches the radio. Outside CW/CW-R the radio
// rejects IS, so ARCI answers ?; without touching its state.
void test_IS_set_uses_radio_rounding_and_mode()
{
    setUpTestRadioManager();
    testRadioManager->clearCommandCache();
    auto &state = testRadioManager->getState();
    const auto sent = [](const MockSerialHandler &serial, const char *frame) {
        return std::find(serial.sentMessages.begin(), serial.sentMessages.end(), frame) != serial.sentMessages.end();
    };

    state.vfo.mode.store(3); // CW
    mockRadioSerial.clearSentMessages();
    testRadioManager->getLocalCATHandler().parseMessage("IS 0633;");
    testRadioManager->getLocalCATHandler().parseMessage("IS 0000;");
    testRadioManager->getLocalCATHandler().parseMessage("IS 9999;");
    TEST_ASSERT_TRUE(sent(mockRadioSerial, "IS 0600;"));
    TEST_ASSERT_TRUE(sent(mockRadioSerial, "IS 0300;"));
    TEST_ASSERT_TRUE(sent(mockRadioSerial, "IS 1000;"));
    TEST_ASSERT_EQUAL_INT(1000, state.rx.ifShiftValue.load());

    testRadioManager->getLocalCATHandler().parseMessage("IS 0633;");
    mockUsbSerial.clearSentMessages();
    testRadioManager->getLocalCATHandler().parseMessage("IS;");
    TEST_ASSERT_TRUE_MESSAGE(sent(mockUsbSerial, "IS 0600;"), "cached IS must be the applied 600 Hz");

    state.vfo.mode.store(2); // USB
    mockRadioSerial.clearSentMessages();
    mockUsbSerial.clearSentMessages();
    testRadioManager->getLocalCATHandler().parseMessage("IS 0500;");
    TEST_ASSERT_FALSE(sent(mockRadioSerial, "IS 0500;"));
    TEST_ASSERT_TRUE(sent(mockUsbSerial, "?;"));
    TEST_ASSERT_EQUAL_INT(600, state.rx.ifShiftValue.load());

    state.vfo.mode.store(-1); // unknown: left to the radio
    mockRadioSerial.clearSentMessages();
    testRadioManager->getLocalCATHandler().parseMessage("IS 0500;");
    TEST_ASSERT_TRUE(sent(mockRadioSerial, "IS 0500;"));
    tearDownTestRadioManager();
}

void test_KS_keying_speed_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("KS;");
    testRadioManager->getLocalCATHandler().parseMessage("KS020;");
}

void test_KY_keying_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("KY TEST                    ;");
    testRadioManager->getLocalCATHandler().parseMessage("KY0;");
    tearDownTestRadioManager();
}

void test_LK_lock_commands()
{
    setUpTestRadioManager();
    auto &panelLock = testRadioManager->getState().panelLock;
    panelLock.store(false);
    mockRadioSerial.clearSentMessages();
    mockUsbSerial.sentMessages.clear();

    // LK is ARCI's panel lock: answered locally, never sent to the radio
    testRadioManager->getLocalCATHandler().parseMessage("LK;");
    TEST_ASSERT_EQUAL_STRING("LK00;", mockUsbSerial.sentMessages.back().c_str());

    testRadioManager->getLocalCATHandler().parseMessage("LK10;");
    TEST_ASSERT_TRUE(panelLock.load());
    testRadioManager->getLocalCATHandler().parseMessage("LK;");
    TEST_ASSERT_EQUAL_STRING("LK10;", mockUsbSerial.sentMessages.back().c_str());

    // The ENT long-press lock is the same state, so LK; reports it too
    panelLock.store(false);
    testRadioManager->getLocalCATHandler().parseMessage("LK;");
    TEST_ASSERT_EQUAL_STRING("LK00;", mockUsbSerial.sentMessages.back().c_str());

    // LKP1P2; only: the one-digit form is answered with ?; and changes nothing
    testRadioManager->getLocalCATHandler().parseMessage("LK1;");
    TEST_ASSERT_EQUAL_STRING("?;", mockUsbSerial.sentMessages.back().c_str());
    TEST_ASSERT_FALSE(panelLock.load());

    // The radio's own LK answer is consumed: not routed, no effect on ARCI's lock
    const size_t usbCount = mockUsbSerial.sentMessages.size();
    testRadioManager->getRemoteCATHandler().parseMessage("LK10;");
    TEST_ASSERT_EQUAL_UINT32(usbCount, mockUsbSerial.sentMessages.size());
    TEST_ASSERT_FALSE(panelLock.load());

    TEST_ASSERT_FALSE(std::any_of(mockRadioSerial.sentMessages.begin(), mockRadioSerial.sentMessages.end(),
                                  [](const std::string &m) { return m.starts_with("LK"); }));

    // A change from the panel is announced to an AI2 client; one from that client is not
    // echoed back to it, and setting the current state announces nothing
    auto &state = testRadioManager->getState();
    const radio::AiMode savedAi = state.catPorts.aiMode(radio::CatPort::UsbCdc0);
    state.catPorts[radio::CatPort::UsbCdc0].aiMode.store(radio::AiMode::On);
    mockUsbSerial.sentMessages.clear();
    testRadioManager->setPanelLock(true, radio::CommandSource::Panel);
    TEST_ASSERT_EQUAL_UINT32(1, mockUsbSerial.sentMessages.size());
    TEST_ASSERT_EQUAL_STRING("LK10;", mockUsbSerial.sentMessages.back().c_str());
    testRadioManager->setPanelLock(true, radio::CommandSource::Panel);
    TEST_ASSERT_EQUAL_UINT32(1, mockUsbSerial.sentMessages.size());
    testRadioManager->getLocalCATHandler().parseMessage("LK00;");
    TEST_ASSERT_FALSE(panelLock.load());
    TEST_ASSERT_EQUAL_UINT32(1, mockUsbSerial.sentMessages.size());

    // An AI0 client never gets the announcement, even right after its own LK; read
    state.catPorts[radio::CatPort::UsbCdc0].aiMode.store(radio::AiMode::Off);
    testRadioManager->getLocalCATHandler().parseMessage("LK;");
    mockUsbSerial.sentMessages.clear();
    testRadioManager->setPanelLock(!panelLock.load(), radio::CommandSource::Panel);
    TEST_ASSERT_TRUE(mockUsbSerial.sentMessages.empty());
    state.catPorts[radio::CatPort::UsbCdc0].aiMode.store(savedAi);
    tearDownTestRadioManager();
}

void test_LM_load_message_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("LM;");
    testRadioManager->getLocalCATHandler().parseMessage("LM12;");
    tearDownTestRadioManager();
}

void test_MC_memory_channel_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("MC;");
    testRadioManager->getLocalCATHandler().parseMessage("MC001;");
    tearDownTestRadioManager();
}

void test_MG_microphone_gain_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("MG;");
    testRadioManager->getLocalCATHandler().parseMessage("MG050;");
    tearDownTestRadioManager();
}

void test_ML_monitor_level_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("ML;");
    testRadioManager->getLocalCATHandler().parseMessage("ML005;");
    tearDownTestRadioManager();
}

void test_MR_memory_read_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("MR0 01;");

    // Simulate complex memory response
    testRadioManager->getRemoteCATHandler().parseMessage("MR0 0100014150000200000000000000000000000;");
    tearDownTestRadioManager();
}

void test_MW_memory_write_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("MW000100014150000200000000000000000000000;");
    tearDownTestRadioManager();
}

void test_NB_noise_blanker_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("NB;");
    testRadioManager->getLocalCATHandler().parseMessage("NB1;");
    testRadioManager->getLocalCATHandler().parseMessage("NB2;");
    testRadioManager->getLocalCATHandler().parseMessage("NB3;");
    tearDownTestRadioManager();
}

void test_NL_noise_blanker_level_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("NL;");
    testRadioManager->getLocalCATHandler().parseMessage("NL010;");
    tearDownTestRadioManager();
}

void test_NR_noise_reduction_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("NR;");
    testRadioManager->getLocalCATHandler().parseMessage("NR1;");
    testRadioManager->getLocalCATHandler().parseMessage("NR2;");
    tearDownTestRadioManager();
}

void test_NT_notch_commands()
{
    setUpTestRadioManager();

    // Test query
    testRadioManager->getLocalCATHandler().parseMessage("NT;");

    // Test SET with mode only (P1) - Auto notch
    testRadioManager->getLocalCATHandler().parseMessage("NT10;");
    TEST_ASSERT_EQUAL_INT_MESSAGE(1, testRadioManager->getState().rx.notchFilterMode,
                                  "NT10; should set mode to 1 (Auto)");
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, testRadioManager->getState().rx.notchFilterBandwidth,
                                  "NT10; should set bandwidth to 0");

    // Test SET Manual Normal (mode=2, bw=0)
    testRadioManager->getLocalCATHandler().parseMessage("NT20;");
    TEST_ASSERT_EQUAL_INT_MESSAGE(2, testRadioManager->getState().rx.notchFilterMode,
                                  "NT20; should set mode to 2 (Manual)");
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, testRadioManager->getState().rx.notchFilterBandwidth,
                                  "NT20; should set bandwidth to 0 (Normal)");

    // CRITICAL: Test SET Manual Wide (mode=2, bw=1) - this was the bug!
    testRadioManager->getLocalCATHandler().parseMessage("NT21;");
    TEST_ASSERT_EQUAL_INT_MESSAGE(2, testRadioManager->getState().rx.notchFilterMode,
                                  "NT21; should set mode to 2 (Manual)");
    TEST_ASSERT_EQUAL_INT_MESSAGE(1, testRadioManager->getState().rx.notchFilterBandwidth,
                                  "NT21; should set bandwidth to 1 (Wide) - P2 must be parsed as separate param!");

    // Test SET OFF
    testRadioManager->getLocalCATHandler().parseMessage("NT00;");
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, testRadioManager->getState().rx.notchFilterMode,
                                  "NT00; should set mode to 0 (OFF)");
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, testRadioManager->getState().rx.notchFilterBandwidth,
                                  "NT00; should set bandwidth to 0");

    tearDownTestRadioManager();
}

void test_PA_preamp_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("PA;");
    testRadioManager->getLocalCATHandler().parseMessage("PA0;");
    testRadioManager->getLocalCATHandler().parseMessage("PA1;");
    tearDownTestRadioManager();
}

void test_PB_passband_tuning_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("PB;");
    testRadioManager->getLocalCATHandler().parseMessage("PB1;");
    testRadioManager->getLocalCATHandler().parseMessage("PB2;");
    testRadioManager->getLocalCATHandler().parseMessage("PB3;");
    testRadioManager->getLocalCATHandler().parseMessage("PB4;");
    testRadioManager->getLocalCATHandler().parseMessage("PB5;");
    tearDownTestRadioManager();
}

void test_PC_power_control_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("PC;");
    testRadioManager->getLocalCATHandler().parseMessage("PC050;");
    testRadioManager->getLocalCATHandler().parseMessage("PC100;");
    tearDownTestRadioManager();
}

void test_PL_speech_processor_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("PL;");
    testRadioManager->getLocalCATHandler().parseMessage("PL010050;"); // input 10, output 50
    tearDownTestRadioManager();
}

void test_PR_speech_processor_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("PR;");
    testRadioManager->getLocalCATHandler().parseMessage("PR1;");
    tearDownTestRadioManager();
}

void test_processor_and_data_modes_are_mutually_exclusive()
{
    setUpTestRadioManager();

    // A CAT DATA request must turn PROC off before it enables DATA.
    testRadioManager->getLocalCATHandler().parseMessage("PR1;");
    TEST_ASSERT_TRUE(testRadioManager->getState().tx.processor.load());
    mockRadioSerial.sentMessages.clear();

    testRadioManager->getLocalCATHandler().parseMessage("DA1;");
    TEST_ASSERT_EQUAL(1, testRadioManager->getState().vfo.dataMode.load());
    TEST_ASSERT_FALSE(testRadioManager->getState().tx.processor.load());

    bool sawProcessorOff = false;
    bool sawDataOnAfterProcessorOff = false;
    for (const auto &message : mockRadioSerial.sentMessages) {
        if (message == "PR0;") sawProcessorOff = true;
        if (message == "DA1;" && sawProcessorOff) sawDataOnAfterProcessorOff = true;
    }
    TEST_ASSERT_TRUE(sawDataOnAfterProcessorOff);

    // A CAT PROC request must similarly turn DATA off first.
    mockRadioSerial.sentMessages.clear();
    testRadioManager->getLocalCATHandler().parseMessage("PR1;");
    TEST_ASSERT_TRUE(testRadioManager->getState().tx.processor.load());
    TEST_ASSERT_EQUAL(0, testRadioManager->getState().vfo.dataMode.load());

    bool sawDataOff = false;
    bool sawProcessorOnAfterDataOff = false;
    for (const auto &message : mockRadioSerial.sentMessages) {
        if (message == "DA0;") sawDataOff = true;
        if (message == "PR1;" && sawDataOff) sawProcessorOnAfterDataOff = true;
    }
    TEST_ASSERT_TRUE(sawProcessorOnAfterDataOff);

    tearDownTestRadioManager();
}

void test_QI_QMB_inquiry_commands()
{
    setUpTestRadioManager();
    testRadioManager->getLocalCATHandler().parseMessage("QI;");
    tearDownTestRadioManager();
}

void test_QR_quick_memory_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("QR;");
    testRadioManager->getLocalCATHandler().parseMessage("QR12;");
    tearDownTestRadioManager();
}

void test_RA_attenuator_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("RA;");
    testRadioManager->getLocalCATHandler().parseMessage("RA01;");
    tearDownTestRadioManager();
}

void test_RC_RIT_clear_commands()
{
    setUpTestRadioManager();
    testRadioManager->getLocalCATHandler().parseMessage("RC;");
    tearDownTestRadioManager();
}

void test_RD_RIT_down_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("RD;");
    testRadioManager->getLocalCATHandler().parseMessage("RD0010;");
    tearDownTestRadioManager();
}

void test_RG_RF_gain_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("RG;");
    testRadioManager->getLocalCATHandler().parseMessage("RG100;");
    testRadioManager->getLocalCATHandler().parseMessage("RG255;");
    tearDownTestRadioManager();
}

void test_RL_noise_reduction_level_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("RL;");
    testRadioManager->getLocalCATHandler().parseMessage("RL05;");
    tearDownTestRadioManager();
}

// RL answers the NR1 level or the NR2 speed depending on the NR mode. After a mode
// change the cached RL belongs to the other mode, so the next RL; must reach the radio.
void test_RL_cache_invalidated_by_NR_mode_change()
{
    setUpTestRadioManager();
    testRadioManager->clearCommandCache();
    // The suite shares one RadioManager: the previous test's RL; is still inside
    // the 200 ms refresh guard and would suppress the query this test expects.
    testRadioManager->getState().queryTracker.clear();
    const auto sent = [](const MockSerialHandler &serial, const char *frame) {
        return std::find(serial.sentMessages.begin(), serial.sentMessages.end(), frame) != serial.sentMessages.end();
    };

    testRadioManager->getRemoteCATHandler().parseMessage("NR1;");
    testRadioManager->getRemoteCATHandler().parseMessage("RL03;");

    mockRadioSerial.clearSentMessages();
    mockUsbSerial.clearSentMessages();
    testRadioManager->getLocalCATHandler().parseMessage("RL;");
    TEST_ASSERT_TRUE_MESSAGE(sent(mockUsbSerial, "RL03;"), "fresh RL is answered from the cache");
    TEST_ASSERT_FALSE(sent(mockRadioSerial, "RL;"));

    testRadioManager->getLocalCATHandler().parseMessage("NR2;");
    mockRadioSerial.clearSentMessages();
    mockUsbSerial.clearSentMessages();
    testRadioManager->getLocalCATHandler().parseMessage("RL;");
    TEST_ASSERT_TRUE_MESSAGE(sent(mockRadioSerial, "RL;"), "RL after an NR mode change must query the radio");
    TEST_ASSERT_FALSE_MESSAGE(sent(mockUsbSerial, "RL05;"), "the unpopulated NR2 speed must not be served");
    tearDownTestRadioManager();
}

void test_RM_read_meter_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("RM;");
    testRadioManager->getLocalCATHandler().parseMessage("RM0;"); // No selection
    testRadioManager->getLocalCATHandler().parseMessage("RM1;"); // SWR
    testRadioManager->getLocalCATHandler().parseMessage("RM2;"); //COMP
    testRadioManager->getLocalCATHandler().parseMessage("RM3;"); // ALC
    tearDownTestRadioManager();
}

void test_RT_RIT_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("RT;");
    testRadioManager->getLocalCATHandler().parseMessage("RT1;");
    tearDownTestRadioManager();
}

void test_RU_RIT_up_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("RU;");
    testRadioManager->getLocalCATHandler().parseMessage("RU0010;");
    tearDownTestRadioManager();
}

void test_SC_scan_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("SC;");
    testRadioManager->getLocalCATHandler().parseMessage("SC1;");
    tearDownTestRadioManager();
}

void test_SD_CW_break_in_delay_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("SD;");
    testRadioManager->getLocalCATHandler().parseMessage("SD0250;");
    tearDownTestRadioManager();
}

void test_SH_slope_high_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("SH;");
    testRadioManager->getLocalCATHandler().parseMessage("SH12;");
    tearDownTestRadioManager();
}

void test_SL_slope_low_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("SL;");
    testRadioManager->getLocalCATHandler().parseMessage("SL03;");
    tearDownTestRadioManager();
}

void test_SM_S_meter_commands()
{
    setUpTestRadioManager();

    auto &state = testRadioManager->getState();

    // The physical radio's AI mode controls polling. Even an AI0 client must
    // be served from the unsolicited stream cache while the radio is in AI2.
    state.aiMode.store(2);
    state.catPorts[radio::CatPort::UsbCdc0].aiMode.store(radio::AiMode::Off);
    state.meters.meterSmRaw.store(12);
    testRadioManager->getLocalCATHandler().parseMessage("SM0;");
    TEST_ASSERT_TRUE_MESSAGE(mockRadioSerial.sentMessages.empty(), "Physical AI2 must suppress SM0 radio polling");
    TEST_ASSERT_EQUAL_UINT32(1, mockUsbSerial.sentMessages.size());
    TEST_ASSERT_EQUAL_STRING("SM00012;", mockUsbSerial.sentMessages.back().c_str());

    // With physical AI off and no cache, the normal query path polls the radio.
    mockRadioSerial.clearSentMessages();
    mockUsbSerial.clearSentMessages();
    testRadioManager->clearCommandCache();
    state.aiMode.store(0);
    testRadioManager->getLocalCATHandler().parseMessage("SM0;");
    TEST_ASSERT_EQUAL_UINT32(1, mockRadioSerial.sentMessages.size());
    TEST_ASSERT_EQUAL_STRING("SM0;", mockRadioSerial.sentMessages.back().c_str());
    TEST_ASSERT_TRUE(mockUsbSerial.sentMessages.empty());

    // Simulate S-meter response (P2 is 0-30 dots, zero-padded to 4 digits)
    testRadioManager->getRemoteCATHandler().parseMessage("SM00015;");
    TEST_ASSERT_EQUAL_INT(15, state.meters.meterSmRaw.load());
    TEST_ASSERT_EQUAL_UINT32(1, mockUsbSerial.sentMessages.size());
    TEST_ASSERT_EQUAL_STRING("SM00015;", mockUsbSerial.sentMessages.back().c_str());

    // P2 tops out at 30 dots: an out-of-range answer stores nothing and is not routed
    testRadioManager->getRemoteCATHandler().parseMessage("SM00050;");
    TEST_ASSERT_EQUAL_INT(15, state.meters.meterSmRaw.load());
    TEST_ASSERT_EQUAL_UINT32(1, mockUsbSerial.sentMessages.size());

    // The only spec read is SM0;. A bare SM; is answered with ?; and never reaches the radio.
    mockRadioSerial.clearSentMessages();
    testRadioManager->getLocalCATHandler().parseMessage("SM;");
    TEST_ASSERT_TRUE(mockRadioSerial.sentMessages.empty());
    TEST_ASSERT_EQUAL_STRING("?;", mockUsbSerial.sentMessages.back().c_str());
    tearDownTestRadioManager();
}

void test_SQ_squelch_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("SQ0;");
    testRadioManager->getLocalCATHandler().parseMessage("SQ0050;");
    testRadioManager->getLocalCATHandler().parseMessage("SQ0255;");
    tearDownTestRadioManager();
}

void test_TC_tone_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("TC;");
    testRadioManager->getLocalCATHandler().parseMessage("TC 1;");
    tearDownTestRadioManager();
}

void test_TN_tone_number_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("TN;");
    testRadioManager->getLocalCATHandler().parseMessage("TN08;");
    tearDownTestRadioManager();
}

void test_TO_tone_offset_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("TO;");
    testRadioManager->getLocalCATHandler().parseMessage("TO1;");
    tearDownTestRadioManager();
}

void test_TS_TF_set_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("TS;");
    testRadioManager->getLocalCATHandler().parseMessage("TS1;");
    tearDownTestRadioManager();
}

void test_TX_transmit_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("TX;");
    testRadioManager->getLocalCATHandler().parseMessage("TX1;");

    // Test should not keep radio in TX mode
    testRadioManager->getLocalCATHandler().parseMessage("RX;");
    tearDownTestRadioManager();
}

void test_UP_microphone_up_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("UP;");
    testRadioManager->getLocalCATHandler().parseMessage("UP12;");
    tearDownTestRadioManager();
}

void test_VD_VOX_delay_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("VD;");
    testRadioManager->getLocalCATHandler().parseMessage("VD0500;");
    tearDownTestRadioManager();
}

void test_VG_VOX_gain_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("VG;");
    testRadioManager->getLocalCATHandler().parseMessage("VG005;");
    tearDownTestRadioManager();
}

void test_VV_VFO_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("VV;");
    tearDownTestRadioManager();
}

void test_VX_VOX_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("VX;");
    testRadioManager->getLocalCATHandler().parseMessage("VX1;");
    tearDownTestRadioManager();
}

void test_XT_XIT_commands()
{
    setUpTestRadioManager();

    testRadioManager->getLocalCATHandler().parseMessage("XT;");
    testRadioManager->getLocalCATHandler().parseMessage("XT1;");
    tearDownTestRadioManager();
}

void test_UIDE_display_communication_enable()
{
    setUpTestRadioManager();

    // Setup display serial
    MockSerialHandler mockDisplaySerial;
    testRadioManager->setDisplaySerial(&mockDisplaySerial);

    // Initially, display communication should be enabled (default state)
    TEST_ASSERT_TRUE(testRadioManager->displayCommunicationEnabled());

    // Disable display communication via UIDE0
    testRadioManager->getLocalCATHandler().parseMessage("UIDE0;");
    TEST_ASSERT_FALSE(testRadioManager->displayCommunicationEnabled());
    // UIDE command itself should still go through (uses sendToDisplayOnly)
    TEST_ASSERT_EQUAL_STRING("UIDE0;", mockDisplaySerial.sentMessages.back().c_str());

    // Clear display messages to test blocking
    mockDisplaySerial.clearSentMessages();

    // Try to send a message to display - should be blocked
    testRadioManager->sendToDisplay("FA00014150000;");
    // Display should NOT receive FA response (communication disabled)
    TEST_ASSERT_TRUE(mockDisplaySerial.sentMessages.empty());

    // Query UIDE - should respond even when disabled
    mockDisplaySerial.clearSentMessages();
    testRadioManager->getLocalCATHandler().parseMessage("UIDE;");
    TEST_ASSERT_EQUAL_STRING("UIDE0;", mockDisplaySerial.sentMessages.back().c_str());

    // Re-enable display communication via UIDE1
    mockDisplaySerial.clearSentMessages();
    testRadioManager->getLocalCATHandler().parseMessage("UIDE1;");
    TEST_ASSERT_TRUE(testRadioManager->displayCommunicationEnabled());
    TEST_ASSERT_EQUAL_STRING("UIDE1;", mockDisplaySerial.sentMessages.back().c_str());

    // Clear and test that normal communication works again
    mockDisplaySerial.clearSentMessages();
    // Manually forward a response to display (simulating main task forwarding logic)
    testRadioManager->sendToDisplay("FB00007100000;");
    // Display SHOULD receive FB response now (communication enabled)
    TEST_ASSERT_FALSE(mockDisplaySerial.sentMessages.empty());

    // Clear display serial pointer to prevent dangling pointer in next test
    testRadioManager->setDisplaySerial(nullptr);

    tearDownTestRadioManager();
}

// --- Fix 2: display dedup must be invalidated when delivery actually fails ---
//
// shouldForwardTo() commits the dedup slot (FA/FB/IF/SM/RM) before the
// caller writes the frame to the display. If that write fails, the slot must be
// rolled back (ForwardingPolicy::invalidateDedup inside DisplaySink)
// so an identical follow-up value is not wrongly suppressed forever.

void test_display_dedup_invalidated_on_FA_forward_failure()
{
    setUpTestRadioManager(); // the display defaults to AI2 (dedup path)

    ErrorMockSerialHandler errorDisplaySerial;
    testRadioManager->setDisplaySerial(&errorDisplaySerial);

    auto &displayForwardState = testRadioManager->getState().catPorts[radio::CatPort::Display].forward;

    // Unsolicited FA answer from the radio; delivery to the display will fail.
    testRadioManager->getRemoteCATHandler().parseMessage("FA00014150000;");

    // Without invalidateDedup, the dedup slot would be left committed to
    // 14150000 even though the display never received it.
    TEST_ASSERT_TRUE(displayForwardState.lastFAMessage.load() == UINT64_MAX); // avoid Unity 64-bit assert issues

    // Swap in a working display serial and resend the SAME frequency. If the
    // slot had been left committed, this identical value would be wrongly
    // deduped away and never reach the display.
    MockSerialHandler workingDisplaySerial;
    testRadioManager->setDisplaySerial(&workingDisplaySerial);
    testRadioManager->getRemoteCATHandler().parseMessage("FA00014150000;");

    TEST_ASSERT_FALSE(workingDisplaySerial.sentMessages.empty());
    TEST_ASSERT_EQUAL_STRING("FA00014150000;", workingDisplaySerial.sentMessages.back().c_str());

    testRadioManager->setDisplaySerial(nullptr);
    tearDownTestRadioManager();
}

void test_display_dedup_invalidated_on_SM_forward_failure()
{
    setUpTestRadioManager(); // the display defaults to AI2 (dedup path)

    ErrorMockSerialHandler errorDisplaySerial;
    testRadioManager->setDisplaySerial(&errorDisplaySerial);

    auto &displayForwardState = testRadioManager->getState().catPorts[radio::CatPort::Display].forward;

    // Unsolicited SM (S-meter) answer from the radio; delivery to the display will fail.
    testRadioManager->getRemoteCATHandler().parseMessage("SM00005;");

    // Without invalidateDedup, the dedup slot would be left committed to 5
    // even though the display never received it.
    TEST_ASSERT_EQUAL_INT(-1, displayForwardState.lastSMValue.load());

    MockSerialHandler workingDisplaySerial;
    testRadioManager->setDisplaySerial(&workingDisplaySerial);
    testRadioManager->getRemoteCATHandler().parseMessage("SM00005;");

    TEST_ASSERT_FALSE(workingDisplaySerial.sentMessages.empty());
    TEST_ASSERT_EQUAL_STRING("SM00005;", workingDisplaySerial.sentMessages.back().c_str());

    testRadioManager->setDisplaySerial(nullptr);
    tearDownTestRadioManager();
}

// A radio answer paired back to the TCP client that queried it must consume that
// client's pending AI0 query, or later unsolicited updates of the same command leak to it.
void test_paired_answer_consumes_tcp_ai0_pending_query()
{
    setUpTestRadioManager();
    auto &state = testRadioManager->getState();
    auto &tracker = state.catPorts[radio::CatPort::Tcp0].forward.localQueryTracker;
    state.catPorts[radio::CatPort::Tcp0].aiMode.store(radio::AiMode::Off);

    const uint64_t queriedUs = esp_timer_get_time();
    tracker.recordQuery("SM", queriedUs);
    testRadioManager->noteQueryOrigin("SM", radio::CommandSource::Tcp0, queriedUs);
    testRadioManager->getRemoteCATHandler().parseMessage("SM00005;");

    const bool stillPending = tracker.wasRecentlyQueried("SM", esp_timer_get_time());
    tearDownTestRadioManager();

    TEST_ASSERT_FALSE_MESSAGE(stillPending, "paired answer must consume the TCP client's pending query");
}

// An answer paired to the display whose write fails is rolled back by DisplaySink;
// nothing may record it as delivered afterwards.
void test_paired_display_answer_failure_leaves_dedup_rolled_back()
{
    setUpTestRadioManager(); // the display defaults to AI2 (dedup path)
    ErrorMockSerialHandler errorDisplaySerial;
    testRadioManager->setDisplaySerial(&errorDisplaySerial);
    auto &displayForwardState = testRadioManager->getState().catPorts[radio::CatPort::Display].forward;

    testRadioManager->noteQueryOrigin("SM", radio::CommandSource::Display, esp_timer_get_time());
    testRadioManager->getRemoteCATHandler().parseMessage("SM00005;");

    const int lastSm = displayForwardState.lastSMValue.load();
    testRadioManager->setDisplaySerial(nullptr);
    tearDownTestRadioManager();

    TEST_ASSERT_EQUAL_INT_MESSAGE(-1, lastSm, "failed paired display write must stay rolled back");
}

void test_display_dedup_invalidated_on_IF_forward_failure()
{
    setUpTestRadioManager(); // the display defaults to AI2 (dedup path)

    ErrorMockSerialHandler errorDisplaySerial;
    testRadioManager->setDisplaySerial(&errorDisplaySerial);

    auto &displayForwardState = testRadioManager->getState().catPorts[radio::CatPort::Display].forward;

    const std::string ifFrame = "IF00014150000      000000003020010080;";

    // Unsolicited IF status answer from the radio; delivery to the display will fail.
    testRadioManager->getRemoteCATHandler().parseMessage(ifFrame);

    // Without invalidateDedup, the dedup slot would be left committed to this
    // frame's hash even though the display never received it.
    TEST_ASSERT_TRUE(displayForwardState.lastIFMessage.load() == 0); // avoid Unity 64-bit assert issues

    MockSerialHandler workingDisplaySerial;
    testRadioManager->setDisplaySerial(&workingDisplaySerial);
    testRadioManager->getRemoteCATHandler().parseMessage(ifFrame);

    TEST_ASSERT_FALSE(workingDisplaySerial.sentMessages.empty());
    TEST_ASSERT_EQUAL_STRING(ifFrame.c_str(), workingDisplaySerial.sentMessages.back().c_str());

    testRadioManager->setDisplaySerial(nullptr);
    tearDownTestRadioManager();
}

// --- Fix 1: shouldClearStuckTuning pure helper (stuck-tuning watchdog) ---
void test_shouldClearStuckTuning_helper()
{
    setUpTestRadioManager();
    auto &state = testRadioManager->getState();

    // Not tuning at all: never "stuck", regardless of activity age.
    state.panelActivity.vfoKnobActive.store(false);
    state.transmitOwnership.forceRelease();
    state.panelActivity.lastEncoderUs.store(0);
    TEST_ASSERT_FALSE(radio::RadioManager::shouldClearStuckTuning(state, 10'000'000));

    // The watchdog leaves knob state alone while transmitting.
    state.panelActivity.vfoKnobActive.store(true);
    state.transmitOwnership.tryAcquire(radio::CommandSource::Remote, 1);
    state.panelActivity.lastEncoderUs.store(0);
    TEST_ASSERT_FALSE(radio::RadioManager::shouldClearStuckTuning(state, 10'000'000));

    // Tuning, not transmitting, recent encoder activity (<1s ago): not yet stuck.
    state.transmitOwnership.forceRelease();
    state.panelActivity.lastEncoderUs.store(500'000);
    TEST_ASSERT_FALSE(radio::RadioManager::shouldClearStuckTuning(state, 900'000)); // 400ms elapsed

    // Tuning, not transmitting, encoder activity >1s ago: stuck, should clear.
    state.panelActivity.lastEncoderUs.store(0);
    TEST_ASSERT_TRUE(radio::RadioManager::shouldClearStuckTuning(state, 1'000'001));

    // Regression: the encoder ISR stamped activity after the watchdog sampled nowUs.
    // That is fresh activity; the unsigned age must not wrap and clear a live tune.
    state.panelActivity.lastEncoderUs.store(5'000'100);
    TEST_ASSERT_FALSE(radio::RadioManager::shouldClearStuckTuning(state, 5'000'000));
    state.panelActivity.lastEncoderUs.store(5'000'000);
    TEST_ASSERT_FALSE(radio::RadioManager::shouldClearStuckTuning(state, 5'000'000));
    state.panelActivity.vfoKnobActive.store(false);

    tearDownTestRadioManager();
}

// --- TX TUNE is not VFO-knob tuning ---
// TX2 (TUNE) and a turning VFO knob used to share one flag, so a TX TUNE
// suppressed the radio's frequency answers as if the knob were turning.

// Puts the radio into TX TUNE through its own TX2 answer, with no knob activity.
static bool enterTxTuneFromRadio(radio::RadioState &state)
{
    state.panelActivity.lastEncoderUs.store(0);
    state.panelActivity.vfoKnobStopUs.store(0);
    state.arci.transverterOffsetEnabled.store(false);
    state.vfo.vfoAFrequency.store(7'000'000);
    testRadioManager->getRemoteCATHandler().parseMessage("TX2;");
    return state.transmitOwnership.isTransmitting();
}

void test_fa_answer_during_tx_tune_updates_vfo_and_display()
{
    setUpTestRadioManager();
    auto &state = testRadioManager->getState();
    MockSerialHandler displaySerial;
    testRadioManager->setDisplaySerial(&displaySerial);
    const bool enteredTx = enterTxTuneFromRadio(state);
    displaySerial.sentMessages.clear();

    testRadioManager->getRemoteCATHandler().parseMessage("FA00014123000;");

    const bool vfoUpdated = state.vfo.vfoAFrequency.load() == 14'123'000ULL;
    bool displayGotFa = false;
    for (const auto &msg : displaySerial.sentMessages) {
        displayGotFa = displayGotFa || msg == "FA00014123000;";
    }

    testRadioManager->getRemoteCATHandler().parseMessage("RX;");
    testRadioManager->setDisplaySerial(nullptr);
    tearDownTestRadioManager();

    TEST_ASSERT_TRUE(enteredTx);
    TEST_ASSERT_TRUE(vfoUpdated);
    TEST_ASSERT_TRUE(displayGotFa);
}

void test_if_answer_during_tx_tune_reaches_display()
{
    setUpTestRadioManager();
    auto &state = testRadioManager->getState();
    MockSerialHandler displaySerial;
    testRadioManager->setDisplaySerial(&displaySerial);
    const bool enteredTx = enterTxTuneFromRadio(state);
    displaySerial.sentMessages.clear();

    // P1 frequency, P2 spaces, P3 RIT/XIT offset, P4 RIT, P5 XIT, P6+P7 memory channel,
    // P8 = 1 (TX), P9 mode USB, P10 VFO A, P11 no scan, P12 simplex, P13 tone off, P14, P15.
    const std::string ifFrame = std::string("IF") + "00014123000" + "     " + "+0000" + "0" + "0" + "0" + "00" + "1" +
                                "2" + "0" + "0" + "0" + "0" + "00" + "0" + ";";
    testRadioManager->getRemoteCATHandler().parseMessage(ifFrame);

    bool displayGotIf = false;
    for (const auto &msg : displaySerial.sentMessages) {
        displayGotIf = displayGotIf || msg == ifFrame;
    }

    testRadioManager->getRemoteCATHandler().parseMessage("RX;");
    testRadioManager->setDisplaySerial(nullptr);
    tearDownTestRadioManager();

    TEST_ASSERT_TRUE(enteredTx);
    TEST_ASSERT_TRUE(displayGotIf);
}

void test_vfo_gesture_end_preserves_transmit_tune_mode()
{
    setUpTestRadioManager();
    auto &state = testRadioManager->getState();
    const bool enteredTx = enterTxTuneFromRadio(state);
    state.panelActivity.vfoKnobActive.store(true);
    state.panelActivity.vfoKnobActive.store(false);
    const auto modeAfterGesture = state.transmitOwnership.snapshot().mode;
    testRadioManager->getRemoteCATHandler().parseMessage("RX;");
    const bool stillTransmitting = state.transmitOwnership.isTransmitting();
    const auto modeAfterRx = state.transmitOwnership.snapshot().mode;
    tearDownTestRadioManager();

    TEST_ASSERT_TRUE(enteredTx);
    TEST_ASSERT_TRUE(modeAfterGesture == radio::TransmitMode::Tune);
    TEST_ASSERT_FALSE(stillTransmitting);
    TEST_ASSERT_TRUE(modeAfterRx == radio::TransmitMode::Send);
}

void test_error_rate_warning_uses_live_rolling_window()
{
    radio::DispatcherStatistics stats;
    constexpr uint64_t startUs = 1'000'000;

    // Nine errors inside five seconds do not cross the warning threshold.
    for (size_t i = 0; i < 9; ++i) {
        TEST_ASSERT_FALSE(stats.recordError("?", "PS;", "Internal", startUs + i * 400'000ULL));
    }

    // The tenth recent sample starts the abnormal condition exactly once.
    TEST_ASSERT_TRUE(stats.recordError("?", "PS;", "Internal", startUs + 9ULL * 400'000));
    TEST_ASSERT_FALSE(stats.recordError("?", "PS;", "Internal", startUs + 9ULL * 400'000 + 10'000));
    TEST_ASSERT_EQUAL_UINT32(10, stats.recentErrorCount(startUs + 9ULL * 400'000 + 10'000));

    // An old burst ages out and cannot keep the condition active indefinitely.
    const uint64_t nextBurstUs = startUs + 10'000'000;
    TEST_ASSERT_FALSE(stats.recordError("?", "AI;", "Internal", nextBurstUs));
    TEST_ASSERT_EQUAL_UINT32(1, stats.recentErrorCount(nextBurstUs));

    // A genuinely new burst is allowed to warn once when it reaches ten samples.
    for (size_t i = 1; i < 9; ++i) {
        TEST_ASSERT_FALSE(stats.recordError("?", "AI;", "Internal", nextBurstUs + i * 100'000ULL));
    }
    TEST_ASSERT_TRUE(stats.recordError("?", "AI;", "Internal", nextBurstUs + 900'000));
}

void test_command_error_handling()
{
    setUpTestRadioManager();

    // Test invalid commands
    testRadioManager->getLocalCATHandler().parseMessage("XX;");
    testRadioManager->getLocalCATHandler().parseMessage("FA999999999999;"); // Invalid frequency
    testRadioManager->getLocalCATHandler().parseMessage("MD8;"); // Invalid mode: MD8 is unassigned (MD9 is FSK-R)

    // Radio should still respond to valid commands after errors
    testRadioManager->getLocalCATHandler().parseMessage("ID;");
    TEST_ASSERT_FALSE(mockRadioSerial.sentMessages.empty());
}

void test_command_sequencing()
{
    setUpTestRadioManager();

    // Test rapid command sequence
    // testRadioManager->clearCommandCache(); // might need to clear cache first?
    testRadioManager->getLocalCATHandler().parseMessage("FA00014150000;");
    testRadioManager->getLocalCATHandler().parseMessage("MD2;");
    testRadioManager->getLocalCATHandler().parseMessage("AG0100;");
    testRadioManager->getLocalCATHandler().parseMessage("RG200;");

    // All commands should be sent to radio
    TEST_ASSERT_TRUE(mockRadioSerial.sentMessages.size() >= 4);
    tearDownTestRadioManager();
}

void test_parameter_validation()
{
    setUpTestRadioManager();

    // Test parameter boundary conditions
    testRadioManager->getLocalCATHandler().parseMessage("AG0000;"); // Min AF gain
    testRadioManager->getLocalCATHandler().parseMessage("AG0255;"); // Max AF gain
    testRadioManager->getLocalCATHandler().parseMessage("RG000;");  // Min RF gain
    testRadioManager->getLocalCATHandler().parseMessage("RG255;");  // Max RF gain
    testRadioManager->getLocalCATHandler().parseMessage("PC005;");  // Min power
    testRadioManager->getLocalCATHandler().parseMessage("PC100;");  // Max power

    TEST_ASSERT_TRUE(mockRadioSerial.sentMessages.size() >= 6);
    tearDownTestRadioManager();
}

void test_memory_operations()
{
    setUpTestRadioManager();

    // Test memory channel operations
    testRadioManager->getLocalCATHandler().parseMessage("MC001;");  // Select memory 1
    testRadioManager->getLocalCATHandler().parseMessage("MR0 01;"); // Read memory 1

    // Simulate memory data response
    testRadioManager->getRemoteCATHandler().parseMessage("MR0 0100014150000200000000000000000000000;");

    // Test memory write
    testRadioManager->getLocalCATHandler().parseMessage("MW000200007100000100000000000000000000000;");

    TEST_ASSERT_TRUE(mockRadioSerial.sentMessages.size() >= 3);
    tearDownTestRadioManager();
}

void test_frequency_operations()
{
    setUpTestRadioManager();

    // Test various frequency operations
    testRadioManager->getLocalCATHandler().parseMessage("FA00003500000;"); // 80m
    testRadioManager->getLocalCATHandler().parseMessage("FB00007100000;"); // 40m VFO B
    testRadioManager->getLocalCATHandler().parseMessage("FR1;");           // Select VFO B
    testRadioManager->getLocalCATHandler().parseMessage("FT1;");           // Set TX VFO to B

    // Simulate responses
    testRadioManager->getRemoteCATHandler().parseMessage("FA00003500000;");
    testRadioManager->getRemoteCATHandler().parseMessage("FB00007100000;");

    // Check frequencies (avoid Unity 64-bit issues)
    TEST_ASSERT_EQUAL_UINT32(3500000UL, static_cast<uint32_t>(testRadioManager->getVfoAFrequency()));
    TEST_ASSERT_EQUAL_UINT32(7100000UL, static_cast<uint32_t>(testRadioManager->getVfoBFrequency()));
    tearDownTestRadioManager();
}

void test_mode_operations()
{
    setUpTestRadioManager();

    // Every settable mode (MD0 and MD8 are "setting failure" in the spec)
    const std::vector<std::string> modes = {"MD1;", "MD2;", "MD3;", "MD4;", "MD5;", "MD6;", "MD7;", "MD9;"};

    for (const auto &mode : modes) {
        testRadioManager->getLocalCATHandler().parseMessage(mode);
        // Simulate radio response
        testRadioManager->getRemoteCATHandler().parseMessage(mode);
    }

    TEST_ASSERT_TRUE(mockRadioSerial.sentMessages.size() >= modes.size());
    tearDownTestRadioManager();
}

void test_filter_operations()
{
    setUpTestRadioManager();

    // Test filter width operations
    testRadioManager->getLocalCATHandler().parseMessage("FW2400;"); // Wide filter
    testRadioManager->getLocalCATHandler().parseMessage("FW0500;"); // Narrow filter
    testRadioManager->getLocalCATHandler().parseMessage("SH12;");   // Slope high
    testRadioManager->getLocalCATHandler().parseMessage("SL03;");   // Slope low

    TEST_ASSERT_TRUE(mockRadioSerial.sentMessages.size() >= 4);
    tearDownTestRadioManager();
}

// ============== PROGRAMMER TOOL COMPATIBILITY TESTS ==============
// Tests for fixes enabling TS-590G Programmer and similar tools to work
// through ARCI. See: TC format fix, AI0 query forwarding, unhandled ?; response.

// Test: TC command uses correct "TC P1;" format (space before parameter)
void test_TC_format_has_space()
{
    setUpTestRadioManager();
    mockRadioSerial.sentMessages.clear();

    // Local SET: TC 1; should send "TC 1;" to radio (with space)
    testRadioManager->getLocalCATHandler().parseMessage("TC 1;");

    bool foundTC = false;
    for (const auto &msg : mockRadioSerial.sentMessages) {
        if (msg.find("TC") != std::string::npos) {
            // Must contain a space between TC and digit
            TEST_ASSERT_EQUAL_STRING("TC 1;", msg.c_str());
            foundTC = true;
            break;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(foundTC, "Expected TC command to be sent to radio");

    // TC query should respond locally with space format
    mockUsbSerial.sentMessages.clear();
    testRadioManager->getLocalCATHandler().parseMessage("TC;");
    bool foundTCResponse = false;
    for (const auto &msg : mockUsbSerial.sentMessages) {
        if (msg.find("TC ") != std::string::npos) {
            foundTCResponse = true;
            break;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(foundTCResponse, "Expected TC response with space format");
    tearDownTestRadioManager();
}

// Test: AI0 mode still forwards responses to explicit queries
void test_AI0_forwards_query_responses()
{
    setUpTestRadioManager();

    // CDC0 AI mode defaults to 0 (which is what programmers set)
    TEST_ASSERT_TRUE(testRadioManager->getState().catPorts.aiMode(radio::CatPort::UsbCdc0) == radio::AiMode::Off);

    // Clear cache so SC query goes to radio
    testRadioManager->clearCommandCache();
    mockRadioSerial.sentMessages.clear();
    mockUsbSerial.sentMessages.clear();

    // Programmer sends SC; query (source: UsbCdc0, AI mode 0)
    testRadioManager->getLocalCATHandler().parseMessage("SC;");

    // Should have been forwarded to radio
    bool sentToRadio = false;
    for (const auto &msg : mockRadioSerial.sentMessages) {
        if (msg == "SC;") {
            sentToRadio = true;
            break;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(sentToRadio, "SC; should be forwarded to radio");

    // Simulate radio response
    mockUsbSerial.sentMessages.clear();
    testRadioManager->getRemoteCATHandler().parseMessage("SC00;");

    // Response MUST be forwarded to USB even though AI mode is 0
    bool foundSCResponse = false;
    for (const auto &msg : mockUsbSerial.sentMessages) {
        if (msg == "SC00;") {
            foundSCResponse = true;
            break;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(foundSCResponse,
                             "SC00; response must be forwarded to CDC0 in AI0 mode when recently queried");
    tearDownTestRadioManager();
}

// Test: AI0 mode suppresses unsolicited responses (not queried)
void test_AI0_suppresses_unsolicited_responses()
{
    setUpTestRadioManager();

    // CDC0 AI mode defaults to 0
    TEST_ASSERT_TRUE(testRadioManager->getState().catPorts.aiMode(radio::CatPort::UsbCdc0) == radio::AiMode::Off);

    mockUsbSerial.sentMessages.clear();

    // Radio sends unsolicited FA update (no prior query from CDC0)
    testRadioManager->getRemoteCATHandler().parseMessage("FA00014074000;");

    // Should NOT be forwarded to USB in AI0 mode (unsolicited)
    bool foundFA = false;
    for (const auto &msg : mockUsbSerial.sentMessages) {
        if (msg.find("FA") != std::string::npos) {
            foundFA = true;
            break;
        }
    }
    TEST_ASSERT_FALSE_MESSAGE(foundFA, "Unsolicited FA should NOT be forwarded to CDC0 in AI0 mode");
    tearDownTestRadioManager();
}

// Test: Unhandled commands get ?; response back to originating interface
void test_unhandled_command_returns_error()
{
    setUpTestRadioManager();
    mockUsbSerial.sentMessages.clear();

    // Send a command with no handler (XX is not a real CAT command)
    testRadioManager->getLocalCATHandler().parseMessage("XX;");

    // Should receive ?; back on USB (like a real radio would)
    bool foundError = false;
    for (const auto &msg : mockUsbSerial.sentMessages) {
        if (msg == "?;") {
            foundError = true;
            break;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(foundError, "Unhandled command should return ?; to originating interface");
    tearDownTestRadioManager();
}

// Test: Simulates a TS-590G Programmer startup sequence
void test_programmer_startup_sequence()
{
    setUpTestRadioManager();

    // CDC0 AI mode defaults to 0 (programmer behavior)
    TEST_ASSERT_TRUE(testRadioManager->getState().catPorts.aiMode(radio::CatPort::UsbCdc0) == radio::AiMode::Off);

    // Step 1: Programmer sends TC 1; (terminal control on)
    testRadioManager->getLocalCATHandler().parseMessage("TC 1;");

    // Step 2: Programmer sends ID; (identification)
    mockUsbSerial.sentMessages.clear();
    testRadioManager->getLocalCATHandler().parseMessage("ID;");
    bool foundID = false;
    for (const auto &msg : mockUsbSerial.sentMessages) {
        if (msg.find("ID023") != std::string::npos) {
            foundID = true;
            break;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(foundID, "ID response should be returned locally");

    // Step 3: Programmer sends AI0; (disable auto-information)
    testRadioManager->getLocalCATHandler().parseMessage("AI0;");

    // Step 4: Programmer queries SC; — must get a response even in AI0
    testRadioManager->clearCommandCache();
    mockRadioSerial.sentMessages.clear();
    mockUsbSerial.sentMessages.clear();
    testRadioManager->getLocalCATHandler().parseMessage("SC;");

    // Simulate radio response
    mockUsbSerial.sentMessages.clear();
    testRadioManager->getRemoteCATHandler().parseMessage("SC00;");
    bool foundSC = false;
    for (const auto &msg : mockUsbSerial.sentMessages) {
        if (msg == "SC00;") {
            foundSC = true;
            break;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(foundSC, "Programmer must receive SC00; response after AI0 + SC; query");

    // Step 5: Programmer queries EX menu item — must get a response
    testRadioManager->clearCommandCache();
    mockRadioSerial.sentMessages.clear();
    mockUsbSerial.sentMessages.clear();
    testRadioManager->getLocalCATHandler().parseMessage("EX0060000;");

    // Simulate radio response
    mockUsbSerial.sentMessages.clear();
    testRadioManager->getRemoteCATHandler().parseMessage("EX006000005;");
    bool foundEX = false;
    for (const auto &msg : mockUsbSerial.sentMessages) {
        if (msg == "EX006000005;") {
            foundEX = true;
            break;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(foundEX, "Programmer must receive EX response after AI0 + EX query");

    tearDownTestRadioManager();
}

// Test: MR0 05; (spec read MRP1P2P2P2;, space-padded channel) is forwarded to the
// radio verbatim and the radio's answer is routed back to CDC0 in AI0 mode.
// MR, EQ, SS, SU and AS reads need a selector (spec MRP1P2P2P2;, EQP1P2;, SSP1P2;,
// SUP1;, ASP1P2P2;). A bare read is rejected locally, not forwarded for the radio's ?;.
void test_bare_selector_reads_rejected_locally()
{
    setUpTestRadioManager();
    for (const char *frame : {"MR;", "EQ;", "SS;", "SU;", "AS;"}) {
        mockRadioSerial.clearSentMessages();
        mockUsbSerial.clearSentMessages();
        testRadioManager->getLocalCATHandler().parseMessage(frame);
        TEST_ASSERT_TRUE_MESSAGE(std::find(mockRadioSerial.sentMessages.begin(), mockRadioSerial.sentMessages.end(),
                                           frame) == mockRadioSerial.sentMessages.end(),
                                 frame);
        TEST_ASSERT_TRUE_MESSAGE(std::find(mockUsbSerial.sentMessages.begin(), mockUsbSerial.sentMessages.end(),
                                           "?;") != mockUsbSerial.sentMessages.end(),
                                 frame);
    }

    mockRadioSerial.clearSentMessages();
    testRadioManager->getLocalCATHandler().parseMessage("SU0;");
    TEST_ASSERT_TRUE_MESSAGE(std::find(mockRadioSerial.sentMessages.begin(), mockRadioSerial.sentMessages.end(),
                                       "SU0;") != mockRadioSerial.sentMessages.end(),
                             "a spec read with its selector is still forwarded");
    tearDownTestRadioManager();
}

void test_MR_AI0_forwards_query_response()
{
    setUpTestRadioManager();

    TEST_ASSERT_TRUE(testRadioManager->getState().catPorts.aiMode(radio::CatPort::UsbCdc0) == radio::AiMode::Off);
    testRadioManager->clearCommandCache();
    mockRadioSerial.sentMessages.clear();
    mockUsbSerial.sentMessages.clear();

    testRadioManager->getLocalCATHandler().parseMessage("MR0 05;");

    bool sentToRadio = false;
    for (const auto &msg : mockRadioSerial.sentMessages) {
        if (msg == "MR0 05;") {
            sentToRadio = true;
            break;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(sentToRadio, "MR0 05; must be forwarded to the radio unchanged");

    bool answeredLocally = false;
    for (const auto &msg : mockUsbSerial.sentMessages) {
        if (msg.starts_with("MR")) {
            answeredLocally = true;
            break;
        }
    }
    TEST_ASSERT_FALSE_MESSAGE(answeredLocally, "MR must not be answered before the radio replies");

    const std::string answer = "MR0 0500014074000200000000000000000000000;";
    testRadioManager->getRemoteCATHandler().parseMessage(answer);

    bool foundMRResponse = false;
    for (const auto &msg : mockUsbSerial.sentMessages) {
        if (msg == answer) {
            foundMRResponse = true;
            break;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(foundMRResponse, "Radio MR answer must be routed to CDC0");
    tearDownTestRadioManager();
}

// Test: EX0060000; (read query classified as Set) gets forwarded in AI0 mode
void test_EX_parameterized_read_AI0()
{
    setUpTestRadioManager();

    TEST_ASSERT_TRUE(testRadioManager->getState().catPorts.aiMode(radio::CatPort::UsbCdc0) == radio::AiMode::Off);
    testRadioManager->clearCommandCache();
    mockRadioSerial.sentMessages.clear();
    mockUsbSerial.sentMessages.clear();

    // Programmer sends EX0060000; (read menu 006, sidetone volume)
    testRadioManager->getLocalCATHandler().parseMessage("EX0060000;");

    // Should have been forwarded to radio
    bool sentToRadio = false;
    for (const auto &msg : mockRadioSerial.sentMessages) {
        if (msg == "EX0060000;") {
            sentToRadio = true;
            break;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(sentToRadio, "EX0060000; must be forwarded to radio");

    // Simulate radio response
    mockUsbSerial.sentMessages.clear();
    testRadioManager->getRemoteCATHandler().parseMessage("EX006000005;");

    // Response MUST be forwarded in AI0 mode
    bool foundEXResponse = false;
    for (const auto &msg : mockUsbSerial.sentMessages) {
        if (msg == "EX006000005;") {
            foundEXResponse = true;
            break;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(foundEXResponse,
                             "EX response must be forwarded to CDC0 in AI0 mode for parameterized read");
    tearDownTestRadioManager();
}

// Test: AG0; (parameterized read) gets query-tracked in AI0 mode
void test_AG_parameterized_read_AI0()
{
    setUpTestRadioManager();

    TEST_ASSERT_TRUE(testRadioManager->getState().catPorts.aiMode(radio::CatPort::UsbCdc0) == radio::AiMode::Off);
    testRadioManager->clearCommandCache();
    mockRadioSerial.sentMessages.clear();
    mockUsbSerial.sentMessages.clear();

    // Programmer sends AG0; (read AF gain — P1=0)
    testRadioManager->getLocalCATHandler().parseMessage("AG0;");

    // Should have been forwarded to radio
    bool sentToRadio = false;
    for (const auto &msg : mockRadioSerial.sentMessages) {
        if (msg.find("AG") != std::string::npos) {
            sentToRadio = true;
            break;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(sentToRadio, "AG0; should be forwarded to radio");

    // Simulate radio response
    mockUsbSerial.sentMessages.clear();
    testRadioManager->getRemoteCATHandler().parseMessage("AG0128;");

    bool foundAGResponse = false;
    for (const auto &msg : mockUsbSerial.sentMessages) {
        if (msg.find("AG0") != std::string::npos) {
            foundAGResponse = true;
            break;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(foundAGResponse,
                             "AG response must be forwarded to CDC0 in AI0 mode for parameterized read");
    tearDownTestRadioManager();
}

// Test: SU0; (scan group read) gets query-tracked in AI0 mode
void test_SU_parameterized_read_AI0()
{
    setUpTestRadioManager();

    TEST_ASSERT_TRUE(testRadioManager->getState().catPorts.aiMode(radio::CatPort::UsbCdc0) == radio::AiMode::Off);
    testRadioManager->clearCommandCache();
    mockRadioSerial.sentMessages.clear();
    mockUsbSerial.sentMessages.clear();

    // Programmer sends SU0; (read scan group 0)
    testRadioManager->getLocalCATHandler().parseMessage("SU0;");

    // Should have been forwarded to radio
    bool sentToRadio = false;
    for (const auto &msg : mockRadioSerial.sentMessages) {
        if (msg.find("SU") != std::string::npos) {
            sentToRadio = true;
            break;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(sentToRadio, "SU0; should be forwarded to radio");

    // Simulate radio response (SU answer has many params)
    mockUsbSerial.sentMessages.clear();
    testRadioManager->getRemoteCATHandler().parseMessage("SU0100000000000;");

    bool foundSUResponse = false;
    for (const auto &msg : mockUsbSerial.sentMessages) {
        if (msg.find("SU0") != std::string::npos) {
            foundSUResponse = true;
            break;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(foundSUResponse,
                             "SU response must be forwarded to CDC0 in AI0 mode for parameterized read");
    tearDownTestRadioManager();
}

// Test: SS00; (program slow scan read) gets query-tracked in AI0 mode
void test_SS_parameterized_read_AI0()
{
    setUpTestRadioManager();

    TEST_ASSERT_TRUE(testRadioManager->getState().catPorts.aiMode(radio::CatPort::UsbCdc0) == radio::AiMode::Off);
    testRadioManager->clearCommandCache();
    mockRadioSerial.sentMessages.clear();
    mockUsbSerial.sentMessages.clear();

    // Programmer sends SS00; (read program slow scan channel 0, lower freq)
    testRadioManager->getLocalCATHandler().parseMessage("SS00;");

    // Should have been forwarded to radio
    bool sentToRadio = false;
    for (const auto &msg : mockRadioSerial.sentMessages) {
        if (msg.find("SS") != std::string::npos) {
            sentToRadio = true;
            break;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(sentToRadio, "SS00; should be forwarded to radio");

    // Simulate radio response
    mockUsbSerial.sentMessages.clear();
    testRadioManager->getRemoteCATHandler().parseMessage("SS0000014000000;");

    bool foundSSResponse = false;
    for (const auto &msg : mockUsbSerial.sentMessages) {
        if (msg.find("SS00") != std::string::npos) {
            foundSSResponse = true;
            break;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(foundSSResponse,
                             "SS response must be forwarded to CDC0 in AI0 mode for parameterized read");
    tearDownTestRadioManager();
}

// Test: Radio ?; response to SC query is forwarded to CDC0
void test_MR_error_response_forwarded_to_CDC0()
{
    setUpTestRadioManager();

    TEST_ASSERT_TRUE(testRadioManager->getState().catPorts.aiMode(radio::CatPort::UsbCdc0) == radio::AiMode::Off);
    testRadioManager->clearCommandCache();
    mockRadioSerial.sentMessages.clear();
    mockUsbSerial.sentMessages.clear();

    // Programmer sends SC; (scan query — forwarded to radio)
    testRadioManager->getLocalCATHandler().parseMessage("SC;");

    // Verify it was forwarded to radio
    bool sentToRadio = false;
    for (const auto &msg : mockRadioSerial.sentMessages) {
        if (msg.find("SC") != std::string::npos) {
            sentToRadio = true;
            break;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(sentToRadio, "SC; should be forwarded to radio");

    // Radio responds with ?; (e.g., unsupported in current state)
    mockUsbSerial.sentMessages.clear();
    testRadioManager->getRemoteCATHandler().parseMessage("?;");

    // ?; MUST be forwarded to CDC0 because SC was recently queried
    bool foundError = false;
    for (const auto &msg : mockUsbSerial.sentMessages) {
        if (msg == "?;") {
            foundError = true;
            break;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(foundError,
                             "Radio ?; response must be forwarded to CDC0 when there is a pending query (SC)");
    tearDownTestRadioManager();
}

// Test: Unsolicited ?; from radio is NOT forwarded to CDC0 (no pending query)
void test_unsolicited_error_suppressed()
{
    setUpTestRadioManager();

    TEST_ASSERT_TRUE(testRadioManager->getState().catPorts.aiMode(radio::CatPort::UsbCdc0) == radio::AiMode::Off);
    testRadioManager->clearCommandCache();
    // Clear the query tracker so prior tests don't leave stale pending queries
    testRadioManager->getState().queryTracker.clear();
    mockUsbSerial.sentMessages.clear();

    // No query sent — just a stray ?; from the radio
    testRadioManager->getRemoteCATHandler().parseMessage("?;");

    // ?; should NOT appear on CDC0 (no pending query context)
    bool foundError = false;
    for (const auto &msg : mockUsbSerial.sentMessages) {
        if (msg == "?;") {
            foundError = true;
            break;
        }
    }
    TEST_ASSERT_FALSE_MESSAGE(foundError, "Unsolicited ?; should NOT be forwarded to CDC0 when no query is pending");
    tearDownTestRadioManager();
}

// ============== FIX 7: ORIGIN TABLE ONE-SHOT CONSUMPTION ==============

// Test: routeMatchedAnswerWithSource() must consume the origin slot on its
// first match. Before this fix, an AI0 client's cold-cache query stayed
// "matched" for the full ORIGIN_TTL_US window, so every further answer with
// the same prefix (e.g. the display re-polling) was also delivered to that
// client even though it never asked again.
void test_origin_consumed_after_first_matched_answer()
{
    setUpTestRadioManager();
    testRadioManager->clearCommandCache();
    mockUsbSerial.sentMessages.clear();

    // Manually record the origin (mirrors test_query_origin_rejects_hash_collision
    // above) using a real "now" so the subsequent full dispatch round-trips
    // (which stamp their own esp_timer_get_time()) fall inside ORIGIN_TTL_US.
    const uint64_t now = esp_timer_get_time();
    testRadioManager->noteQueryOrigin("SC", radio::CommandSource::UsbCdc0, now);

    // First remote answer: strict pairing must route it to CDC0. CDC0's AI
    // mode defaults to 0 and no real SC; query was issued from CDC0, so the
    // ordinary AI-forwarding policy (localQueryTracker) would NOT deliver
    // this on its own -- only the manually-recorded origin can.
    testRadioManager->getRemoteCATHandler().parseMessage("SC00;");
    const int firstCount = static_cast<int>(
        std::count(mockUsbSerial.sentMessages.begin(), mockUsbSerial.sentMessages.end(), std::string("SC00;")));
    TEST_ASSERT_EQUAL_MESSAGE(1, firstCount, "First matched answer must reach CDC0 via strict pairing");

    // Assert the mechanism directly, not just the end-to-end symptom:
    // ForwardingPolicy has its own dedup (identical repeated SC00; values)
    // that could independently swallow the second dispatch below and make
    // this test pass even without the Fix 7 CAS. Calling
    // routeMatchedAnswerWithSource() again proves the origin slot itself
    // is gone.
    const auto reMatch = testRadioManager->routeMatchedAnswerWithSource("SC", "SC00;", esp_timer_get_time());
    TEST_ASSERT_FALSE_MESSAGE(reMatch.has_value(), "Origin slot must be consumed by the first match");

    // Second identical remote answer, still within ORIGIN_TTL_US: the origin
    // slot must already be consumed, so this must NOT reach CDC0 again.
    mockUsbSerial.sentMessages.clear();
    testRadioManager->getRemoteCATHandler().parseMessage("SC00;");
    const bool foundSecond = std::find(mockUsbSerial.sentMessages.begin(), mockUsbSerial.sentMessages.end(),
                                       std::string("SC00;")) != mockUsbSerial.sentMessages.end();
    TEST_ASSERT_FALSE_MESSAGE(
        foundSecond, "Origin slot must be consumed after first match; a second answer must not be re-routed to CDC0");
    tearDownTestRadioManager();
}

// Test: a burst of same-prefix queries from the same source before any
// answer arrives (e.g. an AI0 client sending EX001;EX002;EX003; back to
// back) must each get their own answer delivered -- noteQueryOrigin's
// burst-accumulation path is what lets this differ from the single-query
// one-shot case above.
void test_origin_pending_count_delivers_each_answer_in_burst()
{
    setUpTestRadioManager();
    testRadioManager->clearCommandCache();
    mockUsbSerial.sentMessages.clear();

    const uint64_t now = esp_timer_get_time();
    // Three queued queries for the same prefix from the same source,
    // mirroring three EX; reads sent back to back before any answer came in.
    testRadioManager->noteQueryOrigin("EX", radio::CommandSource::UsbCdc0, now);
    testRadioManager->noteQueryOrigin("EX", radio::CommandSource::UsbCdc0, now);
    testRadioManager->noteQueryOrigin("EX", radio::CommandSource::UsbCdc0, now);

    // Three matching answers arrive (same EX answer format used by
    // test_forward_EX_query_response above); each must be routed to CDC0.
    testRadioManager->getRemoteCATHandler().parseMessage("EX006000005;");
    testRadioManager->getRemoteCATHandler().parseMessage("EX006000005;");
    testRadioManager->getRemoteCATHandler().parseMessage("EX006000005;");

    const int deliveredCount = static_cast<int>(
        std::count(mockUsbSerial.sentMessages.begin(), mockUsbSerial.sentMessages.end(), std::string("EX006000005;")));
    TEST_ASSERT_EQUAL_MESSAGE(3, deliveredCount,
                              "All three queued queries from the same source must each get an answer delivered");

    // The pending count must have reached 0 and released the slot: a
    // fourth match (no corresponding fourth query) must miss.
    const auto reMatch = testRadioManager->routeMatchedAnswerWithSource("EX", "EX006000005;", esp_timer_get_time());
    TEST_ASSERT_FALSE_MESSAGE(reMatch.has_value(),
                              "Origin slot must be released once the pending count reaches 0 after the third match");
    tearDownTestRadioManager();
}

// ============== FIX 8: LIGHTQUERYTRACKER SLOT COLLISIONS ==============

// Test: "VD" and "MD" collide on cmdHash(cmd) % 16 (both land on the same
// slot under direct indexing), so recording one used to silently overwrite
// the other's pending query. The linear-scan tracker must keep both.
void test_light_query_tracker_no_collision_between_vd_and_md()
{
    radio::LightQueryTracker tracker;
    const uint64_t t = 1000;

    tracker.recordQuery("VD", t);
    tracker.recordQuery("MD", t);
    TEST_ASSERT_TRUE_MESSAGE(tracker.wasRecentlyQueried("VD", t),
                             "VD entry must survive recording MD (no slot collision)");
    TEST_ASSERT_TRUE_MESSAGE(tracker.wasRecentlyQueried("MD", t), "MD entry must be recorded");

    tracker.invalidate("MD");
    TEST_ASSERT_TRUE_MESSAGE(tracker.wasRecentlyQueried("VD", t), "Invalidating MD must not affect VD's slot");
    TEST_ASSERT_FALSE_MESSAGE(tracker.wasRecentlyQueried("MD", t), "MD must be invalidated");
}

// Test: once all 16 slots hold live (unexpired) entries, recording a 17th
// distinct prefix must evict the globally oldest entry and keep the other 16.
void test_light_query_tracker_saturation_overwrites_oldest()
{
    radio::LightQueryTracker tracker;
    static const char *const prefixes[] = {"AA", "AB", "AC", "AD", "AE", "AF", "AG", "AH", "AI",
                                           "AJ", "AK", "AL", "AM", "AN", "AO", "AP", "AQ"};
    const uint64_t base = 1000;
    for (int i = 0; i < 17; ++i) {
        tracker.recordQuery(prefixes[i], base + static_cast<uint64_t>(i));
    }

    TEST_ASSERT_FALSE_MESSAGE(tracker.wasRecentlyQueried("AA", base + 16),
                              "Oldest entry must be evicted once the tracker saturates with 17 distinct prefixes");
    for (int i = 1; i < 17; ++i) {
        TEST_ASSERT_TRUE_MESSAGE(tracker.wasRecentlyQueried(prefixes[i], base + 16),
                                 "The 16 most recently recorded entries must all still be present after saturation");
    }
}

// ============== FIX 9: ERROR REPLIES ROUTE TO THE REQUESTING INTERFACE ==============

// Test: a Set/Read from CDC1 that elicits a radio '?;' must have that '?;'
// routed back to CDC1, not CDC0. Drives the flow through a second CATHandler
// wired to CommandSource::UsbCdc1 (the shared test harness otherwise only
// exposes a CDC0 local handler), with a dedicated mock serial registered via
// RadioManager::setUsbCdc1Serial so the destination is observable and
// distinguishable from CDC0's mock.
void test_error_reply_routes_to_requesting_interface()
{
    setUpTestRadioManager();
    testRadioManager->clearCommandCache();
    mockRadioSerial.sentMessages.clear();
    mockUsbSerial.sentMessages.clear();
    mockCdc1Serial.clearSentMessages();
    testRadioManager->setUsbCdc1Serial(&mockCdc1Serial);

    // Wired like production (main.cpp): radio writes go through the paced channel,
    // so the error attribution sees them.
    radio::PacedRadioChannel pacedRadio(*testRadioManager, mockRadioSerial);
    radio::CATHandler cdc1Handler(testRadioManager->getCommandDispatcher(), *testRadioManager, pacedRadio,
                                  mockCdc1Serial, radio::CommandSource::UsbCdc1);

    // CDC1 sends SC; (scan query) -- forwarded to the radio like any local read.
    cdc1Handler.parseMessage("SC;");
    bool sentToRadio = false;
    for (const auto &msg : mockRadioSerial.sentMessages) {
        if (msg.find("SC") != std::string::npos) {
            sentToRadio = true;
            break;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(sentToRadio, "SC; from CDC1 should be forwarded to radio");

    // Radio rejects with ?; -- must be routed back to CDC1, not CDC0.
    mockUsbSerial.sentMessages.clear();
    mockCdc1Serial.clearSentMessages();
    testRadioManager->getRemoteCATHandler().parseMessage("?;");

    bool foundOnCdc1 = false;
    for (const auto &msg : mockCdc1Serial.sentMessages) {
        if (msg == "?;") {
            foundOnCdc1 = true;
            break;
        }
    }
    bool foundOnCdc0 = false;
    for (const auto &msg : mockUsbSerial.sentMessages) {
        if (msg == "?;") {
            foundOnCdc0 = true;
            break;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(foundOnCdc1, "?; response to CDC1's SC query must reach CDC1");
    TEST_ASSERT_FALSE_MESSAGE(foundOnCdc0, "?; response to CDC1's SC query must NOT leak to CDC0");

    testRadioManager->setUsbCdc1Serial(nullptr);
    tearDownTestRadioManager();
}

// R8: a radio error is attributed to the last frame written to the radio, not to the
// last dispatched command. CDC0's AG; is answered from the cache after CDC1's SC; was
// written, so it never reaches the radio and must not take the '?;' (or the blame).
void test_error_attributed_to_last_wire_write_not_cached_query()
{
    setUpTestRadioManager();
    testRadioManager->clearCommandCache();
    testRadioManager->getState().queryTracker.clear();
    mockCdc1Serial.clearSentMessages();
    testRadioManager->setUsbCdc1Serial(&mockCdc1Serial);

    radio::PacedRadioChannel pacedRadio(*testRadioManager, mockRadioSerial);
    radio::CATHandler cdc1Handler(testRadioManager->getCommandDispatcher(), *testRadioManager, pacedRadio,
                                  mockCdc1Serial, radio::CommandSource::UsbCdc1);

    // A local SET fills the AG cache, so the AG; read below is answered locally.
    testRadioManager->getLocalCATHandler().parseMessage("AG0050;");
    cdc1Handler.parseMessage("SC;");
    const radio::LastRadioWrite afterScan = testRadioManager->lastRadioWrite();
    TEST_ASSERT_TRUE_MESSAGE(afterScan.frame() == "SC;", "SC; must be the last frame written to the radio");

    mockRadioSerial.sentMessages.clear();
    testRadioManager->getLocalCATHandler().parseMessage("AG0;");
    TEST_ASSERT_TRUE_MESSAGE(mockRadioSerial.sentMessages.empty(), "cached AG; must not reach the radio");
    TEST_ASSERT_TRUE(testRadioManager->lastRadioWrite().writeUs() == afterScan.writeUs());

    mockUsbSerial.sentMessages.clear();
    mockCdc1Serial.clearSentMessages();
    testRadioManager->getRemoteCATHandler().parseMessage("?;");

    const auto contains = [](const std::vector<std::string> &messages, const char *frame) {
        return std::find(messages.begin(), messages.end(), frame) != messages.end();
    };
    TEST_ASSERT_TRUE_MESSAGE(contains(mockCdc1Serial.sentMessages, "?;"), "?; must reach CDC1, which sent SC;");
    TEST_ASSERT_FALSE_MESSAGE(contains(mockUsbSerial.sentMessages, "?;"), "?; must not reach CDC0 (cached AG;)");

    const radio::DispatcherStatistics stats = testRadioManager->getCommandDispatcher().getStatistics();
    TEST_ASSERT_TRUE_MESSAGE(stats.lastCommandBeforeErrorView() == "SC;", "error must be attributed to SC;");
    TEST_ASSERT_TRUE_MESSAGE(stats.lastCommandSourceView() == "UsbCdc1", "SC; was requested by CDC1");

    testRadioManager->setUsbCdc1Serial(nullptr);
    tearDownTestRadioManager();
}

namespace {
bool sentTo(const std::vector<std::string> &messages, const char *frame)
{
    return std::find(messages.begin(), messages.end(), frame) != messages.end();
}
} // namespace

// An EX answer in AI mode goes only to the port that queried EX, once per query.
// Previously any EX query opened a 5 s window in which every AI client got every
// EX answer.
void test_ex_answer_in_ai_mode_reaches_only_the_querying_port()
{
    setUpTestRadioManager();
    testRadioManager->getState().queryTracker.clear();
    mockCdc1Serial.clearSentMessages();
    testRadioManager->setUsbCdc1Serial(&mockCdc1Serial);
    auto &state = testRadioManager->getState();
    state.catPorts[radio::CatPort::UsbCdc0].aiMode.store(radio::AiMode::On);
    state.catPorts[radio::CatPort::UsbCdc1].aiMode.store(radio::AiMode::On);

    testRadioManager->getLocalCATHandler().parseMessage("EX0060000;");
    const bool queried = sentTo(mockRadioSerial.sentMessages, "EX0060000;");

    mockUsbSerial.clearSentMessages();
    mockCdc1Serial.clearSentMessages();
    testRadioManager->getRemoteCATHandler().parseMessage("EX006000005;");
    const bool cdc0Answered = sentTo(mockUsbSerial.sentMessages, "EX006000005;");
    const bool cdc1Leaked = sentTo(mockCdc1Serial.sentMessages, "EX006000005;");

    mockUsbSerial.clearSentMessages();
    mockCdc1Serial.clearSentMessages();
    testRadioManager->getRemoteCATHandler().parseMessage("EX006000006;");
    const bool secondReachedCdc0 = sentTo(mockUsbSerial.sentMessages, "EX006000006;");
    const bool secondReachedCdc1 = sentTo(mockCdc1Serial.sentMessages, "EX006000006;");

    testRadioManager->setUsbCdc1Serial(nullptr);
    TEST_ASSERT_TRUE_MESSAGE(queried, "CDC0's EX read must reach the radio");
    TEST_ASSERT_TRUE_MESSAGE(cdc0Answered, "EX answer must reach CDC0, which queried it");
    TEST_ASSERT_FALSE_MESSAGE(cdc1Leaked, "EX answer must not reach AI2 CDC1, which did not query it");
    TEST_ASSERT_FALSE_MESSAGE(secondReachedCdc0, "one EX answer per query: a second EX answer is unsolicited");
    TEST_ASSERT_FALSE(secondReachedCdc1);
    tearDownTestRadioManager();
}

// TS, BY and XO answers, and radio frames no handler takes, used to reach CDC0
// only. They now follow the ForwardingPolicy for every port: an AI2 CDC1 gets
// them, an AI0 CDC0 that never asked does not.
void test_radio_answers_reach_ai2_cdc1()
{
    setUpTestRadioManager();
    testRadioManager->getState().queryTracker.clear();
    mockCdc1Serial.clearSentMessages();
    testRadioManager->setUsbCdc1Serial(&mockCdc1Serial);
    testRadioManager->getState().catPorts[radio::CatPort::UsbCdc1].aiMode.store(radio::AiMode::On);
    // The suite shares one RadioManager: drop any CDC0 query an earlier test left pending.
    auto &cdc0Queries = testRadioManager->getState().catPorts[radio::CatPort::UsbCdc0].forward.localQueryTracker;
    for (const char *prefix : {"TS", "BY", "XO", "ZZ"}) {
        cdc0Queries.invalidate(prefix);
    }

    auto &radioHandler = testRadioManager->getRemoteCATHandler();
    radioHandler.parseMessage("TS1;");
    radioHandler.parseMessage("BY10;");
    radioHandler.parseMessage("XO000116000000;");
    testRadioManager->forwardUnhandledRadioFrame("ZZ1;");

    const std::vector<std::string> cdc0 = mockUsbSerial.sentMessages;
    const std::vector<std::string> cdc1 = mockCdc1Serial.sentMessages;
    testRadioManager->setUsbCdc1Serial(nullptr);

    TEST_ASSERT_TRUE_MESSAGE(sentTo(cdc1, "TS1;"), "TS answer must reach AI2 CDC1");
    TEST_ASSERT_TRUE_MESSAGE(sentTo(cdc1, "BY10;"), "BY answer must reach AI2 CDC1");
    TEST_ASSERT_TRUE_MESSAGE(sentTo(cdc1, "XO000116000000;"), "XO answer must reach AI2 CDC1");
    TEST_ASSERT_TRUE_MESSAGE(sentTo(cdc1, "ZZ1;"), "unhandled radio frame must reach AI2 CDC1");
    TEST_ASSERT_FALSE_MESSAGE(sentTo(cdc0, "TS1;"), "AI0 CDC0 did not ask for TS");
    TEST_ASSERT_FALSE_MESSAGE(sentTo(cdc0, "BY10;"), "AI0 CDC0 did not ask for BY");
    TEST_ASSERT_FALSE_MESSAGE(sentTo(cdc0, "XO000116000000;"), "AI0 CDC0 did not ask for XO");
    TEST_ASSERT_FALSE_MESSAGE(sentTo(cdc0, "ZZ1;"), "AI0 CDC0 did not ask for ZZ");
    tearDownTestRadioManager();
}

// In AI0 the radio's answer goes back to the port that asked, once, and not to
// another AI0 port.
void test_radio_answer_returns_to_ai0_cdc1_that_queried()
{
    setUpTestRadioManager();
    testRadioManager->getState().queryTracker.clear();
    mockCdc1Serial.clearSentMessages();
    testRadioManager->setUsbCdc1Serial(&mockCdc1Serial);

    radio::PacedRadioChannel pacedRadio(*testRadioManager, mockRadioSerial);
    radio::CATHandler cdc1Handler(testRadioManager->getCommandDispatcher(), *testRadioManager, pacedRadio,
                                  mockCdc1Serial, radio::CommandSource::UsbCdc1);
    cdc1Handler.parseMessage("XO;");
    const bool queried = sentTo(mockRadioSerial.sentMessages, "XO;");

    mockUsbSerial.clearSentMessages();
    mockCdc1Serial.clearSentMessages();
    testRadioManager->getRemoteCATHandler().parseMessage("XO000116000000;");
    const auto cdc1Answers =
        std::count(mockCdc1Serial.sentMessages.begin(), mockCdc1Serial.sentMessages.end(), "XO000116000000;");
    const bool leakedToCdc0 = sentTo(mockUsbSerial.sentMessages, "XO000116000000;");

    testRadioManager->setUsbCdc1Serial(nullptr);
    TEST_ASSERT_TRUE_MESSAGE(queried, "CDC1's XO read must reach the radio");
    TEST_ASSERT_EQUAL_MESSAGE(1, cdc1Answers, "XO answer must reach CDC1, which queried it, exactly once");
    TEST_ASSERT_FALSE_MESSAGE(leakedToCdc0, "XO answer must not reach AI0 CDC0, which did not query it");
    tearDownTestRadioManager();
}

// The radio's "...?;" error quirk fails parsing, so it comes back Unhandled.
// It must not be passed on to AI clients or the display.
void test_malformed_radio_frame_is_not_forwarded()
{
    setUpTestRadioManager();
    mockCdc1Serial.clearSentMessages();
    testRadioManager->setUsbCdc1Serial(&mockCdc1Serial);
    testRadioManager->getState().catPorts[radio::CatPort::UsbCdc0].aiMode.store(radio::AiMode::On);
    testRadioManager->getState().catPorts[radio::CatPort::UsbCdc1].aiMode.store(radio::AiMode::On);
    MockSerialHandler mockDisplaySerial;
    testRadioManager->setDisplaySerial(&mockDisplaySerial);

    testRadioManager->forwardUnhandledRadioFrame("FA00014070000?;");

    const bool reachedCdc0 = sentTo(mockUsbSerial.sentMessages, "FA00014070000?;");
    const bool reachedCdc1 = sentTo(mockCdc1Serial.sentMessages, "FA00014070000?;");
    const bool reachedDisplay = sentTo(mockDisplaySerial.sentMessages, "FA00014070000?;");
    testRadioManager->setUsbCdc1Serial(nullptr);
    testRadioManager->setDisplaySerial(nullptr);

    TEST_ASSERT_FALSE_MESSAGE(reachedCdc0, "malformed frame must not reach AI2 CDC0");
    TEST_ASSERT_FALSE_MESSAGE(reachedCdc1, "malformed frame must not reach AI2 CDC1");
    TEST_ASSERT_FALSE_MESSAGE(reachedDisplay, "malformed frame must not reach the display");
    tearDownTestRadioManager();
}

// A stale-cache TS read is answered from the cache and refreshed in the
// background. The radio's refresh answer must not reach the AI2 client again.
void test_stale_ts_read_answers_ai2_cdc1_once()
{
    setUpTestRadioManager();
    testRadioManager->getState().queryTracker.clear();
    mockCdc1Serial.clearSentMessages();
    testRadioManager->setUsbCdc1Serial(&mockCdc1Serial);
    testRadioManager->getState().catPorts[radio::CatPort::UsbCdc1].aiMode.store(radio::AiMode::On);
    testRadioManager->getState().vfo.tfSet = true;

    radio::PacedRadioChannel pacedRadio(*testRadioManager, mockRadioSerial);
    radio::CATHandler cdc1Handler(testRadioManager->getCommandDispatcher(), *testRadioManager, pacedRadio,
                                  mockCdc1Serial, radio::CommandSource::UsbCdc1);
    cdc1Handler.parseMessage("TS;");
    const bool refreshed = sentTo(mockRadioSerial.sentMessages, "TS;");
    testRadioManager->getRemoteCATHandler().parseMessage("TS1;");

    const auto cdc1Answers =
        std::count(mockCdc1Serial.sentMessages.begin(), mockCdc1Serial.sentMessages.end(), "TS1;");
    testRadioManager->setUsbCdc1Serial(nullptr);

    TEST_ASSERT_TRUE_MESSAGE(refreshed, "stale TS read must refresh from the radio");
    TEST_ASSERT_EQUAL_MESSAGE(1, cdc1Answers, "AI2 CDC1 must get exactly one TS answer per read");
    tearDownTestRadioManager();
}

// The display needs XO in every AI mode, exactly once: sent directly in AI0,
// by the answer router in AI2.
void test_xo_answer_reaches_display_once_in_ai0_and_ai2()
{
    setUpTestRadioManager();
    testRadioManager->getState().queryTracker.clear();
    MockSerialHandler mockDisplaySerial;
    testRadioManager->setDisplaySerial(&mockDisplaySerial);
    auto &displayAi = testRadioManager->getState().catPorts[radio::CatPort::Display].aiMode;

    displayAi.store(radio::AiMode::Off);
    testRadioManager->getRemoteCATHandler().parseMessage("XO000116000000;");
    const auto ai0Count =
        std::count(mockDisplaySerial.sentMessages.begin(), mockDisplaySerial.sentMessages.end(), "XO000116000000;");

    // A different offset, so display dedup cannot hide a missing or extra send.
    displayAi.store(radio::AiMode::On);
    testRadioManager->getRemoteCATHandler().parseMessage("XO000144000000;");
    const auto ai2Count =
        std::count(mockDisplaySerial.sentMessages.begin(), mockDisplaySerial.sentMessages.end(), "XO000144000000;");
    testRadioManager->setDisplaySerial(nullptr);

    TEST_ASSERT_EQUAL_MESSAGE(1, ai0Count, "AI0 display must get the XO answer exactly once");
    TEST_ASSERT_EQUAL_MESSAGE(1, ai2Count, "AI2 display must get the XO answer exactly once");
    tearDownTestRadioManager();
}

// A macro EX read must not make an AI2 client receive EX answers it never asked for.
void test_macro_ex_read_does_not_reach_ai_client()
{
    setUpTestRadioManager();
    testRadioManager->getState().queryTracker.clear();
    testRadioManager->getState().catPorts[radio::CatPort::UsbCdc0].aiMode.store(radio::AiMode::On);

    testRadioManager->getMacroCATHandler().parseMessage("EX0060000;");
    const bool queried = sentTo(mockRadioSerial.sentMessages, "EX0060000;");
    mockUsbSerial.clearSentMessages();
    testRadioManager->getRemoteCATHandler().parseMessage("EX006000005;");

    TEST_ASSERT_TRUE_MESSAGE(queried, "the macro EX read must reach the radio");
    TEST_ASSERT_FALSE_MESSAGE(sentTo(mockUsbSerial.sentMessages, "EX006000005;"),
                              "a macro EX answer must not reach AI2 CDC0");
    tearDownTestRadioManager();
}

// '?;' goes only to a client found in the pending-request ring. Once that entry is
// consumed, a second '?;' for the same frame is suppressed even though the radio
// query log still holds a recent SC query.
void test_question_mark_without_ring_entry_is_suppressed()
{
    setUpTestRadioManager();
    testRadioManager->clearCommandCache();

    testRadioManager->getLocalCATHandler().parseMessage("SC;");
    const bool logged = testRadioManager->getState().queryTracker.wasRecentlyQueried("SC", esp_timer_get_time());
    mockUsbSerial.clearSentMessages();
    testRadioManager->getRemoteCATHandler().parseMessage("?;");
    const bool firstForwarded = sentTo(mockUsbSerial.sentMessages, "?;");

    mockUsbSerial.clearSentMessages();
    testRadioManager->getRemoteCATHandler().parseMessage("?;");

    TEST_ASSERT_TRUE_MESSAGE(logged, "SC; must be in the radio query log");
    TEST_ASSERT_TRUE_MESSAGE(firstForwarded, "the first ?; must reach CDC0 through the ring");
    TEST_ASSERT_FALSE_MESSAGE(sentTo(mockUsbSerial.sentMessages, "?;"), "a ?; with no ring entry must be suppressed");
    tearDownTestRadioManager();
}

// Every query sent to the radio is logged, whatever its source: the refresh
// debounce relies on it. KY used to be logged only for CAT clients.
void test_macro_query_is_logged_as_sent_to_radio()
{
    setUpTestRadioManager();
    testRadioManager->getState().queryTracker.clear();

    testRadioManager->getMacroCATHandler().parseMessage("KY;");

    TEST_ASSERT_TRUE(sentTo(mockRadioSerial.sentMessages, "KY;"));
    TEST_ASSERT_TRUE(testRadioManager->getState().queryTracker.wasRecentlyQueried("KY", esp_timer_get_time()));
    tearDownTestRadioManager();
}

// IF answer frame with the given P13 (tone function) and P14 (frequency index);
// everything else idle on 14.150 MHz USB
std::string ifAnswerWithToneFunction(const char p13, const char *p14 = "08")
{
    return std::string("IF00014150000     +00000000020000") + p13 + p14 + "0;";
}

// CT; from a CAT client used to get no answer at all: neither a cached reply nor a
// radio query.
void test_ct_query_is_answered()
{
    setUpTestRadioManager();
    testRadioManager->getState().queryTracker.clear();

    testRadioManager->getLocalCATHandler().parseMessage("CT;");
    const bool askedRadio = sentTo(mockRadioSerial.sentMessages, "CT;");

    mockUsbSerial.clearSentMessages();
    testRadioManager->getRemoteCATHandler().parseMessage("CT1;");
    const bool answerForwarded = sentTo(mockUsbSerial.sentMessages, "CT1;");

    mockRadioSerial.clearSentMessages();
    mockUsbSerial.clearSentMessages();
    testRadioManager->getLocalCATHandler().parseMessage("CT;");
    const bool servedFromCache = sentTo(mockUsbSerial.sentMessages, "CT1;");
    const bool askedAgain = sentTo(mockRadioSerial.sentMessages, "CT;");

    TEST_ASSERT_TRUE_MESSAGE(askedRadio, "cold CT; must be sent to the radio");
    TEST_ASSERT_TRUE_MESSAGE(answerForwarded, "the radio's CT answer must reach the client that asked");
    TEST_ASSERT_TRUE_MESSAGE(servedFromCache, "a fresh CT; must be answered from the cache");
    TEST_ASSERT_FALSE(askedAgain);
    tearDownTestRadioManager();
}

// IF P13 is the combined tone function (0 off, 1 Tone, 2 CTCSS, 3 Cross Tone). It used
// to be stored in TO's on/off mirror, so TO; could answer an invalid TO2;.
void test_if_tone_function_feeds_to_and_ct()
{
    setUpTestRadioManager();
    auto &state = testRadioManager->getState();

    testRadioManager->getRemoteCATHandler().parseMessage(ifAnswerWithToneFunction('2').c_str());
    const bool ctcssFromIf = state.tone.function.load() == radio::ToneFunction::Ctcss;
    mockUsbSerial.clearSentMessages();
    testRadioManager->getLocalCATHandler().parseMessage("TO;");
    const bool toReportsOff = sentTo(mockUsbSerial.sentMessages, "TO0;");

    testRadioManager->getLocalCATHandler().parseMessage("TO1;");
    const bool toneAfterTo1 = state.tone.function.load() == radio::ToneFunction::Tone;
    const std::string ifFrame = radio::StatusInfoCommandHandler::formatIFResponse(state);

    mockRadioSerial.clearSentMessages();
    mockUsbSerial.clearSentMessages();
    testRadioManager->getLocalCATHandler().parseMessage("CT;");
    const bool ctReportsOff = sentTo(mockUsbSerial.sentMessages, "CT0;");

    testRadioManager->getLocalCATHandler().parseMessage("CT0;");
    const bool toneKeptByCt0 = state.tone.function.load() == radio::ToneFunction::Tone;

    TEST_ASSERT_TRUE_MESSAGE(ctcssFromIf, "IF P13=2 is CTCSS");
    TEST_ASSERT_TRUE_MESSAGE(toReportsOff, "CTCSS is not Tone: TO; must report TO0;");
    TEST_ASSERT_TRUE(toneAfterTo1);
    TEST_ASSERT_EQUAL_CHAR_MESSAGE('1', ifFrame[33], "local IF P13 must report Tone");
    TEST_ASSERT_TRUE_MESSAGE(ctReportsOff, "TO1 turned CTCSS off: CT; answers CT0 from the cache");
    TEST_ASSERT_TRUE_MESSAGE(toneKeptByCt0, "CT0 must not turn Tone off");
    tearDownTestRadioManager();
}

// TN (Tone frequency) and CN (CTCSS frequency) are separate settings. IF P14 carries
// the one P13 selects: Tone frequency when off or Tone, CTCSS frequency when CTCSS,
// and is not decoded for Cross Tone.
void test_if_p14_follows_tone_function()
{
    setUpTestRadioManager();
    auto &tone = testRadioManager->getState().tone;
    testRadioManager->getLocalCATHandler().parseMessage("TN08;");
    testRadioManager->getLocalCATHandler().parseMessage("CN12;");
    const bool cnKeptTn = tone.toneFrequency.load() == 8 && tone.ctcssFrequency.load() == 12;

    testRadioManager->getRemoteCATHandler().parseMessage(ifAnswerWithToneFunction('2', "20").c_str());
    const bool ctcssUpdated = tone.ctcssFrequency.load() == 20 && tone.toneFrequency.load() == 8;
    const std::string ctcssFrame = radio::StatusInfoCommandHandler::formatIFResponse(testRadioManager->getState());

    testRadioManager->getRemoteCATHandler().parseMessage(ifAnswerWithToneFunction('1', "05").c_str());
    const bool toneUpdated = tone.toneFrequency.load() == 5 && tone.ctcssFrequency.load() == 20;

    testRadioManager->getRemoteCATHandler().parseMessage(ifAnswerWithToneFunction('3', "33").c_str());
    const bool crossToneIgnored = tone.toneFrequency.load() == 5 && tone.ctcssFrequency.load() == 20;
    const std::string crossFrame = radio::StatusInfoCommandHandler::formatIFResponse(testRadioManager->getState());

    TEST_ASSERT_TRUE_MESSAGE(cnKeptTn, "CN must not overwrite the Tone frequency");
    TEST_ASSERT_TRUE_MESSAGE(ctcssUpdated, "P13=2: P14 is the CTCSS frequency");
    TEST_ASSERT_EQUAL_STRING_MESSAGE("20", ctcssFrame.substr(34, 2).c_str(), "local IF P14 is CN while CTCSS is on");
    TEST_ASSERT_TRUE_MESSAGE(toneUpdated, "P13=1: P14 is the Tone frequency");
    TEST_ASSERT_TRUE_MESSAGE(crossToneIgnored, "P13=3: P14 is not decoded");
    TEST_ASSERT_EQUAL_STRING_MESSAGE("05", crossFrame.substr(34, 2).c_str(), "Cross Tone reports the Tone frequency");
    tearDownTestRadioManager();
}

// VS0 is stored only from the radio's answers: a start can be refused (AI off, not in
// VFO mode, transmitting), so a set is forwarded and read back, never assumed.
void test_vs0_status_follows_radio_answers()
{
    setUpTestRadioManager();
    auto &state = testRadioManager->getState();
    state.memory.visualScan.store(radio::VisualScan::Off);

    testRadioManager->getLocalCATHandler().parseMessage("VS01;");
    const bool forwarded = sentTo(mockRadioSerial.sentMessages, "VS01;");
    const bool readBack = sentTo(mockRadioSerial.sentMessages, "VS0;");
    const bool setNotStored = state.memory.visualScan.load() == radio::VisualScan::Off;

    testRadioManager->getRemoteCATHandler().parseMessage("VS02;");
    const bool pausedFromAnswer = state.memory.visualScan.load() == radio::VisualScan::Paused;

    mockRadioSerial.clearSentMessages();
    mockUsbSerial.clearSentMessages();
    testRadioManager->getLocalCATHandler().parseMessage("VS0;");
    const bool servedLocally = sentTo(mockUsbSerial.sentMessages, "VS02;");
    const bool askedRadio = sentTo(mockRadioSerial.sentMessages, "VS0;");

    testRadioManager->getRemoteCATHandler().parseMessage("VS03;");
    const bool restartNotAStatus = state.memory.visualScan.load() == radio::VisualScan::Paused;

    state.memory.visualScan.store(radio::VisualScan::Off);
    TEST_ASSERT_TRUE_MESSAGE(forwarded, "VS01 must reach the radio");
    TEST_ASSERT_TRUE_MESSAGE(readBack, "a VS0 set must be read back with VS0;");
    TEST_ASSERT_TRUE_MESSAGE(setNotStored, "a VS0 set must not change the stored status");
    TEST_ASSERT_TRUE_MESSAGE(pausedFromAnswer, "VS02 answer stores Paused");
    TEST_ASSERT_TRUE_MESSAGE(servedLocally, "VS0; is answered from the stored status");
    TEST_ASSERT_FALSE_MESSAGE(askedRadio, "a fresh VS0 status needs no radio query");
    TEST_ASSERT_TRUE_MESSAGE(restartNotAStatus, "VS03 (restart) is not a status and is not stored");
    tearDownTestRadioManager();
}

// The radio turns Visual Scan off at power-off.
void test_vs0_status_cleared_at_power_off()
{
    setUpTestRadioManager();
    auto &state = testRadioManager->getState();
    const bool previousPowerOn = state.powerOn.load();
    state.powerOn.store(true);
    state.memory.visualScan.store(radio::VisualScan::On);

    testRadioManager->updatePowerState(false);
    const bool cleared = state.memory.visualScan.load() == radio::VisualScan::Off;
    const bool known = state.commandCache.get("VS0") != 0;

    state.powerOn.store(previousPowerOn);
    state.memory.visualScan.store(radio::VisualScan::Off);
    TEST_ASSERT_TRUE_MESSAGE(cleared, "power-off must clear the Visual Scan status");
    TEST_ASSERT_TRUE_MESSAGE(known, "the cleared status is known, not stale");
    tearDownTestRadioManager();
}

// Background producers (boot sequence, transverter sync) may only enqueue while
// more than RadioTxScheduler::INTERACTIVE_RESERVE slots are free.
void test_background_tx_headroom_leaves_interactive_reserve()
{
    constexpr size_t reserve = RadioTxScheduler::INTERACTIVE_RESERVE;
    TEST_ASSERT_FALSE(RadioTxScheduler::hasBackgroundHeadroom(0));
    TEST_ASSERT_FALSE(RadioTxScheduler::hasBackgroundHeadroom(reserve));
    TEST_ASSERT_TRUE(RadioTxScheduler::hasBackgroundHeadroom(reserve + 1));
    TEST_ASSERT_TRUE(RadioTxScheduler::hasBackgroundHeadroom(RadioTxScheduler::QUEUE_DEPTH));
}

// Regression: a boot sequence started just before a user power-off must stop
// sending, otherwise its traffic wakes the RRC-1258 back up.
void test_background_send_stops_when_powered_off()
{
    setUpTestRadioManager();
    auto &powerOn = testRadioManager->getState().powerOn;
    const bool previousPowerOn = powerOn.load();

    powerOn.store(false);
    TEST_ASSERT_FALSE(testRadioManager->sendBackgroundRadioCommand("EX0560000;"));
    TEST_ASSERT_TRUE_MESSAGE(mockRadioSerial.sentMessages.empty(),
                             "Background send must not reach the radio while powered off");

    powerOn.store(true);
    TEST_ASSERT_TRUE(testRadioManager->sendBackgroundRadioCommand("EX0560000;"));
    TEST_ASSERT_EQUAL(1, mockRadioSerial.sentMessages.size());
    TEST_ASSERT_EQUAL_STRING("EX0560000;", mockRadioSerial.sentMessages.front().c_str());

    powerOn.store(previousPowerOn);
    tearDownTestRadioManager();
}

// After a user power-off only power control and RX; may reach the radio.
void test_power_off_gate_allow_list()
{
    TEST_ASSERT_TRUE(RadioTxScheduler::isAllowedWhilePoweredOff("PS0;"));
    TEST_ASSERT_TRUE(RadioTxScheduler::isAllowedWhilePoweredOff("RX;"));
    TEST_ASSERT_FALSE(RadioTxScheduler::isAllowedWhilePoweredOff("PS1;"));
    TEST_ASSERT_FALSE(RadioTxScheduler::isAllowedWhilePoweredOff("PS;"));
    TEST_ASSERT_FALSE(RadioTxScheduler::isAllowedWhilePoweredOff("FA;"));
    TEST_ASSERT_FALSE(RadioTxScheduler::isAllowedWhilePoweredOff("IF;"));
    TEST_ASSERT_FALSE(RadioTxScheduler::isAllowedWhilePoweredOff("FR;"));
    TEST_ASSERT_FALSE(RadioTxScheduler::isAllowedWhilePoweredOff("FA00014070000;"));
    TEST_ASSERT_FALSE(RadioTxScheduler::isAllowedWhilePoweredOff("EX0560000;"));
    TEST_ASSERT_FALSE(RadioTxScheduler::isAllowedWhilePoweredOff("AI2;"));
}

// Regression: a PC CAT client polling/setting after a user power-off must not
// reach the radio, otherwise the traffic wakes the RRC-1258 back up.
void test_radio_traffic_suppressed_after_user_power_off()
{
    setUpTestRadioManager();
    const auto sentToRadio = [](const char *frame) {
        return std::find(mockRadioSerial.sentMessages.begin(), mockRadioSerial.sentMessages.end(), frame) !=
               mockRadioSerial.sentMessages.end();
    };

    testRadioManager->getRemoteCATHandler().parseMessage("PS1;");
    TEST_ASSERT_EQUAL(1, testRadioManager->getPowerState());

    testRadioManager->getLocalCATHandler().parseMessage("PS0;");
    TEST_ASSERT_TRUE(testRadioManager->getState().powerOffRequestTime.load() > 0);

    testRadioManager->clearCommandCache();
    mockRadioSerial.sentMessages.clear();

    testRadioManager->getLocalCATHandler().parseMessage("FA;");
    testRadioManager->getLocalCATHandler().parseMessage("IF;");
    testRadioManager->getLocalCATHandler().parseMessage("FR;");
    testRadioManager->getLocalCATHandler().parseMessage("FA00014070000;");
    testRadioManager->sendRawRadioCommand("AI2;");
    TEST_ASSERT_FALSE_MESSAGE(sentToRadio("FA;"), "FA; must not reach the radio after user power-off");
    TEST_ASSERT_FALSE_MESSAGE(sentToRadio("IF;"), "IF; must not reach the radio after user power-off");
    TEST_ASSERT_FALSE_MESSAGE(sentToRadio("FR;"), "FR; must not reach the radio after user power-off");
    TEST_ASSERT_FALSE_MESSAGE(sentToRadio("FA00014070000;"), "FA set must not reach the radio after user power-off");
    TEST_ASSERT_FALSE_MESSAGE(sentToRadio("AI2;"), "Raw sends must not reach the radio after user power-off");

    // The RRC's own PS; poll must still be answered so it learns we are off
    testRadioManager->getRemoteCATHandler().parseMessage("PS;");
    TEST_ASSERT_TRUE_MESSAGE(sentToRadio("PS0;"), "RRC PS; poll must still be answered with PS0;");

    // A stale radio PS1; inside the debounce window must not be echoed back to the RRC
    testRadioManager->getRemoteCATHandler().parseMessage("PS1;");
    TEST_ASSERT_FALSE_MESSAGE(sentToRadio("PS1;"), "Debounced PS1; echo must not reach the RRC");
    TEST_ASSERT_FALSE(testRadioManager->getState().keepAlive.load());

    // User powers on again: forwarding resumes
    testRadioManager->getLocalCATHandler().parseMessage("PS1;");
    TEST_ASSERT_TRUE(testRadioManager->getState().powerOffRequestTime.load() == 0);

    testRadioManager->clearCommandCache();
    mockRadioSerial.sentMessages.clear();

    testRadioManager->getLocalCATHandler().parseMessage("FA;");
    TEST_ASSERT_TRUE_MESSAGE(sentToRadio("FA;"), "FA; should be forwarded to the radio after local PS1");

    // Leave the shared RadioManager powered off like test_parseLocalRequest_PS does
    testRadioManager->getRemoteCATHandler().parseMessage("PS0;");
    TEST_ASSERT_EQUAL(0, testRadioManager->getPowerState());
    tearDownTestRadioManager();
}

// --- Radio-TX FA/FB coalescing ---
void test_radio_tx_coalescer_classify()
{
    using Kind = radio::RadioTxCoalescer::Kind;
    TEST_ASSERT_TRUE(radio::RadioTxCoalescer::classify("FA00014074000;") == Kind::VfoA);
    TEST_ASSERT_TRUE(radio::RadioTxCoalescer::classify("FB00007100000;") == Kind::VfoB);
    // Queries, malformed or other commands are never coalesced
    TEST_ASSERT_TRUE(radio::RadioTxCoalescer::classify("FA;") == Kind::None);
    TEST_ASSERT_TRUE(radio::RadioTxCoalescer::classify("FB;") == Kind::None);
    TEST_ASSERT_TRUE(radio::RadioTxCoalescer::classify("FA0001407400;") == Kind::None);
    TEST_ASSERT_TRUE(radio::RadioTxCoalescer::classify("FA000140740000;") == Kind::None);
    TEST_ASSERT_TRUE(radio::RadioTxCoalescer::classify("FA0001407400X;") == Kind::None);
    TEST_ASSERT_TRUE(radio::RadioTxCoalescer::classify("FR00000000000;") == Kind::None);
    TEST_ASSERT_TRUE(radio::RadioTxCoalescer::classify("PS1;") == Kind::None);
    TEST_ASSERT_TRUE(radio::RadioTxCoalescer::classify("") == Kind::None);
}

void test_radio_tx_coalescer_latest_value_wins()
{
    using Kind = radio::RadioTxCoalescer::Kind;
    using Offer = radio::RadioTxCoalescer::Offer;
    radio::RadioTxCoalescer coalescer;
    radio::RadioTxCoalescer::Frame frame;

    TEST_ASSERT_FALSE(coalescer.take(Kind::VfoA, frame));

    // First offer needs a queue marker; later offers replace in place
    TEST_ASSERT_TRUE(coalescer.offer(Kind::VfoA, "FA00014074000;", 100) == Offer::NeedsMarker);
    TEST_ASSERT_TRUE(coalescer.offer(Kind::VfoA, "FA00014074010;", 200) == Offer::Replaced);
    TEST_ASSERT_TRUE(coalescer.offer(Kind::VfoA, "FA00014074020;", 300) == Offer::Replaced);
    TEST_ASSERT_TRUE(coalescer.isPending(Kind::VfoA));
    TEST_ASSERT_FALSE(coalescer.isPending(Kind::VfoB));

    TEST_ASSERT_TRUE(coalescer.take(Kind::VfoA, frame));
    TEST_ASSERT_EQUAL_UINT8(radio::RadioTxCoalescer::FREQUENCY_SET_LEN, frame.len);
    TEST_ASSERT_EQUAL_STRING_LEN("FA00014074020;", frame.data, frame.len);
    // Queue latency is measured from the oldest superseded set
    TEST_ASSERT_TRUE(frame.firstOfferUs == 100);
    TEST_ASSERT_FALSE(coalescer.isPending(Kind::VfoA));
    TEST_ASSERT_FALSE(coalescer.take(Kind::VfoA, frame));

    // After the drainer took it, the next offer needs a new marker
    TEST_ASSERT_TRUE(coalescer.offer(Kind::VfoA, "FA00014074030;", 400) == Offer::NeedsMarker);
    TEST_ASSERT_TRUE(coalescer.take(Kind::VfoA, frame));
    TEST_ASSERT_TRUE(frame.firstOfferUs == 400);
}

void test_radio_tx_coalescer_vfos_independent_and_discard()
{
    using Kind = radio::RadioTxCoalescer::Kind;
    using Offer = radio::RadioTxCoalescer::Offer;
    radio::RadioTxCoalescer coalescer;
    radio::RadioTxCoalescer::Frame frame;

    TEST_ASSERT_TRUE(coalescer.offer(Kind::VfoA, "FA00014074000;", 1) == Offer::NeedsMarker);
    TEST_ASSERT_TRUE(coalescer.offer(Kind::VfoB, "FB00007100000;", 2) == Offer::NeedsMarker);
    // An FB marker queued after the FA marker does not close the FA slot (independent VFOs)
    TEST_ASSERT_TRUE(coalescer.offer(Kind::VfoA, "FA00014074005;", 2) == Offer::Replaced);
    TEST_ASSERT_TRUE(coalescer.offer(Kind::VfoB, "FB00007100100;", 3) == Offer::Replaced);

    TEST_ASSERT_TRUE(coalescer.take(Kind::VfoB, frame));
    TEST_ASSERT_EQUAL_STRING_LEN("FB00007100100;", frame.data, frame.len);
    TEST_ASSERT_TRUE(coalescer.isPending(Kind::VfoA));

    // A failed marker enqueue discards the slot; the next offer needs a marker again
    coalescer.discard(Kind::VfoA);
    TEST_ASSERT_FALSE(coalescer.isPending(Kind::VfoA));
    TEST_ASSERT_FALSE(coalescer.take(Kind::VfoA, frame));
    TEST_ASSERT_TRUE(coalescer.offer(Kind::VfoA, "FA00014075000;", 4) == Offer::NeedsMarker);
}

// R2: a set offered after a normal frame was queued behind the marker must not be
// sent at the marker's position. close() freezes the slot; later sets queue plain.
void test_radio_tx_coalescer_close_keeps_order()
{
    using Kind = radio::RadioTxCoalescer::Kind;
    using Offer = radio::RadioTxCoalescer::Offer;
    radio::RadioTxCoalescer coalescer;
    radio::RadioTxCoalescer::Frame frame;

    TEST_ASSERT_TRUE(coalescer.offer(Kind::VfoA, "FA00014074000;", 1) == Offer::NeedsMarker);
    // Nothing queued behind the marker yet: replace in place
    TEST_ASSERT_TRUE(coalescer.offer(Kind::VfoA, "FA00014074010;", 2) == Offer::Replaced);
    TEST_ASSERT_TRUE(coalescer.isOpen(Kind::VfoA));

    // VV; enqueued behind the marker
    coalescer.close();
    TEST_ASSERT_FALSE(coalescer.isOpen(Kind::VfoA));
    TEST_ASSERT_TRUE(coalescer.isPending(Kind::VfoA));

    // FA<Y> after VV; must queue behind it, not replace the marker's frame
    TEST_ASSERT_TRUE(coalescer.offer(Kind::VfoA, "FA00014099000;", 3) == Offer::SendPlain);
    TEST_ASSERT_TRUE(coalescer.offer(Kind::VfoA, "FA00014099010;", 4) == Offer::SendPlain);

    // The marker still sends the newest value offered before the close
    TEST_ASSERT_TRUE(coalescer.take(Kind::VfoA, frame));
    TEST_ASSERT_EQUAL_STRING_LEN("FA00014074010;", frame.data, frame.len);
    TEST_ASSERT_TRUE(frame.firstOfferUs == 1);

    // Slot free again: the next set gets a fresh marker that coalesces
    TEST_ASSERT_TRUE(coalescer.offer(Kind::VfoA, "FA00014099020;", 5) == Offer::NeedsMarker);
    TEST_ASSERT_TRUE(coalescer.offer(Kind::VfoA, "FA00014099030;", 6) == Offer::Replaced);
    TEST_ASSERT_TRUE(coalescer.take(Kind::VfoA, frame));
    TEST_ASSERT_EQUAL_STRING_LEN("FA00014099030;", frame.data, frame.len);
}

// R2: close() applies to both VFO slots; a closed-and-discarded slot opens fresh.
void test_radio_tx_coalescer_close_both_vfos()
{
    using Kind = radio::RadioTxCoalescer::Kind;
    using Offer = radio::RadioTxCoalescer::Offer;
    radio::RadioTxCoalescer coalescer;
    radio::RadioTxCoalescer::Frame frame;

    coalescer.close(); // no slot open: no effect
    TEST_ASSERT_TRUE(coalescer.offer(Kind::VfoA, "FA00014074000;", 1) == Offer::NeedsMarker);
    TEST_ASSERT_TRUE(coalescer.offer(Kind::VfoB, "FB00007100000;", 2) == Offer::NeedsMarker);
    coalescer.close();
    TEST_ASSERT_TRUE(coalescer.offer(Kind::VfoA, "FA00014074010;", 3) == Offer::SendPlain);
    TEST_ASSERT_TRUE(coalescer.offer(Kind::VfoB, "FB00007100010;", 4) == Offer::SendPlain);

    TEST_ASSERT_TRUE(coalescer.take(Kind::VfoB, frame));
    TEST_ASSERT_EQUAL_STRING_LEN("FB00007100000;", frame.data, frame.len);
    coalescer.discard(Kind::VfoA);
    TEST_ASSERT_TRUE(coalescer.offer(Kind::VfoA, "FA00014074020;", 5) == Offer::NeedsMarker);
    TEST_ASSERT_TRUE(coalescer.isOpen(Kind::VfoA));
}

// R1: RX jumps the queue, so it must cancel every TX frame enqueued before it,
// queued or already held by the drainer, and nothing else.
void test_radio_tx_barrier_rx_cancels_earlier_tx()
{
    using radio::RadioTxBarrier;
    TEST_ASSERT_TRUE(RadioTxBarrier::isKeyingFrame("TX;"));
    TEST_ASSERT_TRUE(RadioTxBarrier::isKeyingFrame("TX0;"));
    TEST_ASSERT_TRUE(RadioTxBarrier::isKeyingFrame("TX1;"));
    TEST_ASSERT_TRUE(RadioTxBarrier::isKeyingFrame("TX2;"));
    TEST_ASSERT_FALSE(RadioTxBarrier::isKeyingFrame("RX;"));
    TEST_ASSERT_FALSE(RadioTxBarrier::isKeyingFrame("TS1;"));
    TEST_ASSERT_FALSE(RadioTxBarrier::isKeyingFrame("TX"));
    TEST_ASSERT_FALSE(RadioTxBarrier::isKeyingFrame(""));
    TEST_ASSERT_TRUE(RadioTxBarrier::isUnkeyFrame("RX;"));
    TEST_ASSERT_FALSE(RadioTxBarrier::isUnkeyFrame("RA00;"));
    TEST_ASSERT_FALSE(RadioTxBarrier::isUnkeyFrame("TX;"));

    RadioTxBarrier barrier;
    const uint64_t txSeq = barrier.stamp();           // TX; queued at the back
    const uint64_t heldSeq = barrier.stamp();         // TX1; dequeued, drainer in pacing sleep
    const uint64_t faSeq = barrier.stamp();           // FA set queued
    TEST_ASSERT_FALSE(barrier.cancels("TX;", txSeq)); // no RX yet

    barrier.raise(); // RX; sent to the front
    const uint64_t rxSeq = barrier.stamp();
    TEST_ASSERT_TRUE(barrier.cancels("TX;", txSeq));
    TEST_ASSERT_TRUE(barrier.cancels("TX1;", heldSeq));
    TEST_ASSERT_FALSE(barrier.cancels("FA00014074000;", faSeq));
    TEST_ASSERT_FALSE(barrier.cancels("RX;", rxSeq));

    // A TX requested after the RX is a new key-down: it goes out
    const uint64_t laterTxSeq = barrier.stamp();
    TEST_ASSERT_FALSE(barrier.cancels("TX;", laterTxSeq));

    // A second RX cancels it as well
    barrier.raise();
    TEST_ASSERT_TRUE(barrier.cancels("TX;", laterTxSeq));
}

// R11: a power-on while a boot sync is in flight requests a re-run instead of
// being dropped; the gate is free again once no re-run is pending.
void test_boot_sync_gate_rerun_on_request_in_flight()
{
    radio::BootSyncGate gate;
    TEST_ASSERT_FALSE(gate.isRunning());

    TEST_ASSERT_TRUE(gate.requestRun()); // power-on: caller spawns the task
    gate.beginRun();
    TEST_ASSERT_FALSE(gate.requestRun()); // fast PS0/PS1 during the final delay / NVS save
    TEST_ASSERT_FALSE(gate.requestRun()); // repeated requests fold into one re-run
    TEST_ASSERT_TRUE(gate.finishRun());   // task runs once more, still owns the gate
    TEST_ASSERT_TRUE(gate.isRunning());
    gate.beginRun();
    TEST_ASSERT_FALSE(gate.finishRun()); // nothing new: task exits
    TEST_ASSERT_FALSE(gate.isRunning());

    // Requests made before a run begins are covered by that run
    TEST_ASSERT_TRUE(gate.requestRun());
    TEST_ASSERT_FALSE(gate.requestRun());
    gate.beginRun();
    TEST_ASSERT_FALSE(gate.finishRun());

    // Task creation failed: the gate is freed and the next power-on starts a run
    TEST_ASSERT_TRUE(gate.requestRun());
    gate.abandon();
    TEST_ASSERT_FALSE(gate.isRunning());
    TEST_ASSERT_TRUE(gate.requestRun());
    gate.beginRun();
    TEST_ASSERT_FALSE(gate.finishRun());
}

// R3: a PS1 from a macro (or display) after a user power-off must clear the
// power-off request and reach the radio, not be suppressed while reported OK.
void test_macro_PS1_after_user_power_off_reaches_radio()
{
    setUpTestRadioManager();
    const auto sentToRadio = [](const char *frame) {
        return std::find(mockRadioSerial.sentMessages.begin(), mockRadioSerial.sentMessages.end(), frame) !=
               mockRadioSerial.sentMessages.end();
    };

    testRadioManager->getRemoteCATHandler().parseMessage("PS1;");
    testRadioManager->getLocalCATHandler().parseMessage("PS0;");
    TEST_ASSERT_TRUE(testRadioManager->getState().powerOffRequestTime.load() > 0);
    TEST_ASSERT_EQUAL(0, testRadioManager->getPowerState());

    mockRadioSerial.sentMessages.clear();
    testRadioManager->getMacroCATHandler().parseMessage("PS1;");
    TEST_ASSERT_TRUE_MESSAGE(testRadioManager->getState().powerOffRequestTime.load() == 0,
                             "Macro PS1 must clear the power-off request");
    TEST_ASSERT_TRUE_MESSAGE(sentToRadio("PS1;"), "Macro PS1 must reach the radio");
    TEST_ASSERT_EQUAL(1, testRadioManager->getPowerState());
    TEST_ASSERT_TRUE(testRadioManager->getState().keepAlive.load());

    // A macro PS0 is a deliberate power-off too: it arms the gate
    mockRadioSerial.sentMessages.clear();
    testRadioManager->getMacroCATHandler().parseMessage("PS0;");
    TEST_ASSERT_TRUE(testRadioManager->getState().powerOffRequestTime.load() > 0);
    TEST_ASSERT_TRUE(sentToRadio("PS0;"));

    // Leave the shared RadioManager powered off with the gate cleared
    testRadioManager->getLocalCATHandler().parseMessage("PS1;");
    testRadioManager->getRemoteCATHandler().parseMessage("PS0;");
    TEST_ASSERT_EQUAL(0, testRadioManager->getPowerState());
    tearDownTestRadioManager();
}

// P5: TC set accepts only P1 = 0/1 (spec enum); anything else is rejected, never
// forwarded as "TC -1;".
void test_TC_set_rejects_invalid_state()
{
    setUpTestRadioManager();
    const auto tcSentToRadio = [] {
        return std::any_of(mockRadioSerial.sentMessages.begin(), mockRadioSerial.sentMessages.end(),
                           [](const std::string &msg) { return msg.rfind("TC", 0) == 0; });
    };

    testRadioManager->getState().powerOffRequestTime.store(0); // TC must not hit the power-off gate
    mockRadioSerial.sentMessages.clear();
    testRadioManager->getLocalCATHandler().parseMessage("TCx;");
    testRadioManager->getLocalCATHandler().parseMessage("TC 2;");
    testRadioManager->getLocalCATHandler().parseMessage("TC9;");
    testRadioManager->getLocalCATHandler().parseMessage("TC1;"); // spec needs "TC 1;"
    TEST_ASSERT_FALSE_MESSAGE(tcSentToRadio(), "Invalid TC set must not reach the radio");

    testRadioManager->getLocalCATHandler().parseMessage("TC 0;");
    TEST_ASSERT_TRUE_MESSAGE(std::find(mockRadioSerial.sentMessages.begin(), mockRadioSerial.sentMessages.end(),
                                       "TC 0;") != mockRadioSerial.sentMessages.end(),
                             "Valid TC set must reach the radio");
    tearDownTestRadioManager();
}

// The radio answers "TC 0;" / "TC 1;": the state must be forwarded as received, and an
// invalid answer must be dropped rather than rewritten to TC 1;.
void test_TC_answer_forwards_radio_state()
{
    setUpTestRadioManager();
    auto &state = testRadioManager->getState();
    state.catPorts[radio::CatPort::UsbCdc0].aiMode.store(radio::AiMode::On);
    const auto usbSent = [](const char *frame) {
        return std::find(mockUsbSerial.sentMessages.begin(), mockUsbSerial.sentMessages.end(), frame) !=
               mockUsbSerial.sentMessages.end();
    };

    mockUsbSerial.clearSentMessages();
    testRadioManager->getRemoteCATHandler().parseMessage("TC 0;");
    TEST_ASSERT_TRUE_MESSAGE(usbSent("TC 0;"), "TC 0; answer must reach the client unchanged");
    TEST_ASSERT_FALSE_MESSAGE(usbSent("TC 1;"), "TC 0; answer must not be rewritten to TC 1;");

    mockUsbSerial.clearSentMessages();
    testRadioManager->getRemoteCATHandler().parseMessage("TC 5;");
    TEST_ASSERT_FALSE_MESSAGE(usbSent("TC 1;"), "an invalid TC answer must not be forwarded as TC 1;");

    state.catPorts[radio::CatPort::UsbCdc0].aiMode.store(radio::AiMode::Off);
    tearDownTestRadioManager();
}

// RU/RD are relative steps: the panel RIT/XIT popup must dispatch the actual clamped
// delta once and let the handler apply it (no pre-write, no double-apply).
void test_rit_xit_ui_adjust_dispatches_clamped_step_once()
{
    setUpTestRadioManager();
    auto &state = testRadioManager->getState();
    state.powerOffRequestTime.store(0);
    state.memory.scanStatus.store(0);
    state.vfo.ritOn.store(true);

    state.vfo.ritXitOffset.store(100);
    testRadioManager->enterUIMode(radio::UIControl::RitXitOffset, 100, -9999, 9999, 10);
    mockRadioSerial.sentMessages.clear();
    TEST_ASSERT_EQUAL(130, testRadioManager->adjustUIValue(3));
    TEST_ASSERT_EQUAL(130, state.vfo.ritXitOffset.load());
    TEST_ASSERT_EQUAL(1, mockRadioSerial.sentMessages.size());
    TEST_ASSERT_EQUAL_STRING("RU00030;", mockRadioSerial.sentMessages.front().c_str());
    testRadioManager->exitUIMode(false);

    state.vfo.ritXitOffset.store(9990);
    testRadioManager->enterUIMode(radio::UIControl::RitXitOffset, 9990, -9999, 9999, 10);
    mockRadioSerial.sentMessages.clear();
    TEST_ASSERT_EQUAL(9999, testRadioManager->adjustUIValue(5));
    TEST_ASSERT_EQUAL(9999, state.vfo.ritXitOffset.load());
    TEST_ASSERT_EQUAL_STRING("RU00009;", mockRadioSerial.sentMessages.back().c_str());

    mockRadioSerial.sentMessages.clear();
    TEST_ASSERT_EQUAL(9999, testRadioManager->adjustUIValue(1)); // already at max
    TEST_ASSERT_TRUE(mockRadioSerial.sentMessages.empty());

    TEST_ASSERT_EQUAL(9979, testRadioManager->adjustUIValue(-2));
    TEST_ASSERT_EQUAL(9979, state.vfo.ritXitOffset.load());
    TEST_ASSERT_EQUAL_STRING("RD00020;", mockRadioSerial.sentMessages.back().c_str());
    testRadioManager->exitUIMode(false);

    state.vfo.ritOn.store(false);
    state.vfo.ritXitOffset.store(0);
    tearDownTestRadioManager();
}

// Drainer pacing: the 10 ms gap is measured from the previous write's start, with
// wake slack so a 10 ms FreeRTOS tick satisfies it (one frame per tick, not per 2).
void test_radio_tx_pacing_one_frame_per_tick()
{
    constexpr uint64_t requiredUs = RadioTxScheduler::MIN_GAP_US - RadioTxScheduler::GAP_WAKE_SLACK_US;
    // Nothing written yet
    TEST_ASSERT_TRUE(RadioTxScheduler::pacingRemainingUs(0, 5'000'000) == 0);
    // Immediately after a write the full gap remains
    TEST_ASSERT_TRUE(RadioTxScheduler::pacingRemainingUs(1'000'000, 1'000'000) == requiredUs);
    TEST_ASSERT_TRUE(RadioTxScheduler::pacingRemainingUs(1'000'000, 1'003'000) == requiredUs - 3'000);
    // One tick later (a wake can land slightly early) the gap is satisfied
    TEST_ASSERT_TRUE(RadioTxScheduler::pacingRemainingUs(1'000'000, 1'000'000 + requiredUs) == 0);
    TEST_ASSERT_TRUE(RadioTxScheduler::pacingRemainingUs(1'000'000, 1'010'000) == 0);
    // Clock sampled before the stamp (another core): no wait, no wrap
    TEST_ASSERT_TRUE(RadioTxScheduler::pacingRemainingUs(1'000'000, 999'000) == 0);
}

// --- Dropped-frame log throttling ---
void test_drop_log_throttle_folds_burst()
{
    radio::DropLogThrottle throttle;
    constexpr uint64_t t0 = 10'000'000;

    TEST_ASSERT_EQUAL_UINT32(1, throttle.recordDrop(t0)); // first drop logs itself
    TEST_ASSERT_EQUAL_UINT32(0, throttle.recordDrop(t0 + 1'000));
    TEST_ASSERT_EQUAL_UINT32(0, throttle.recordDrop(t0 + 500'000));
    TEST_ASSERT_EQUAL_UINT32(0, throttle.recordDrop(t0 + radio::DropLogThrottle::INTERVAL_US - 1));
    // Next line reports the folded drops plus this one
    TEST_ASSERT_EQUAL_UINT32(4, throttle.recordDrop(t0 + radio::DropLogThrottle::INTERVAL_US));
    // A caller whose clock sample predates the last line does not log again
    TEST_ASSERT_EQUAL_UINT32(0, throttle.recordDrop(t0 + radio::DropLogThrottle::INTERVAL_US - 10));
    TEST_ASSERT_EQUAL_UINT32(2, throttle.recordDrop(t0 + 5 * radio::DropLogThrottle::INTERVAL_US));
}

// --- AI mode: AI4 satisfies a desired AI2; unknown satisfies nothing ---
void test_radio_ai_mode_satisfaction()
{
    using radio::InterfaceSystemCommandHandler;
    TEST_ASSERT_TRUE(InterfaceSystemCommandHandler::isRadioAiSatisfied(2, 2));
    TEST_ASSERT_TRUE(InterfaceSystemCommandHandler::isRadioAiSatisfied(2, 4));
    TEST_ASSERT_TRUE(InterfaceSystemCommandHandler::isRadioAiSatisfied(4, 4));
    TEST_ASSERT_TRUE(InterfaceSystemCommandHandler::isRadioAiSatisfied(0, 0));
    TEST_ASSERT_FALSE(InterfaceSystemCommandHandler::isRadioAiSatisfied(4, 2));
    TEST_ASSERT_FALSE(InterfaceSystemCommandHandler::isRadioAiSatisfied(2, 0));
    TEST_ASSERT_FALSE(InterfaceSystemCommandHandler::isRadioAiSatisfied(0, 2));
    TEST_ASSERT_FALSE(InterfaceSystemCommandHandler::isRadioAiSatisfied(2, radio::RadioState::AI_MODE_UNKNOWN));
}

void test_radio_state_ai_mode_starts_unknown()
{
    // Heap: RadioState is large and cache-line aligned; keep it off the test task stack.
    const auto freshState = std::make_unique<radio::RadioState>();
    TEST_ASSERT_EQUAL_UINT8(radio::RadioState::AI_MODE_UNKNOWN, freshState->aiMode.load());
}

// --- Transverter menus are queried once per power-on ---
void test_transverter_sync_menus_skipped_in_ex_sweep()
{
    using radio::PowerSession;
    for (const uint8_t menu : PowerSession::TRANSVERTER_SYNC_EX_MENUS) {
        TEST_ASSERT_TRUE(PowerSession::isTransverterSyncExMenu(menu));
    }
    TEST_ASSERT_FALSE(PowerSession::isTransverterSyncExMenu(0));
    TEST_ASSERT_FALSE(PowerSession::isTransverterSyncExMenu(55));
    TEST_ASSERT_FALSE(PowerSession::isTransverterSyncExMenu(57));
    TEST_ASSERT_FALSE(PowerSession::isTransverterSyncExMenu(99));
}

// Test runner function
extern "C" void run_radiomanager_cat_tests(void)
{
    // Original basic tests
    RUN_TEST(test_parseLocalRequest_PS);
    RUN_TEST(test_localPSQuery_notForwardedAfterUserPowerOff);
    RUN_TEST(test_power_off_gate_allow_list);
    RUN_TEST(test_radio_traffic_suppressed_after_user_power_off);
    RUN_TEST(test_parseRemoteResponse_RX);
    RUN_TEST(test_parseRemoteResponse_TX);
    RUN_TEST(test_parseLocalRequest_FA);
    RUN_TEST(test_parseLocalRequest_MD);
    RUN_TEST(test_parseLocalRequest_AI);
    RUN_TEST(test_IF_command_parsing_and_building);
    RUN_TEST(test_transverter_functions);
    RUN_TEST(test_data_mode_functions);
    RUN_TEST(test_split_functions);
    RUN_TEST(test_gain_and_shift_functions);
    RUN_TEST(test_power_state_functions);
    RUN_TEST(test_utility_functions);
    RUN_TEST(test_forward_EX_query_response);
    RUN_TEST(test_transverter_state_transitions);

    RUN_TEST(test_AC_antenna_tuner_commands);
    RUN_TEST(test_AC_tuner_setting_follows_current_band);
    RUN_TEST(test_AC_tune_start_enables_band_and_does_not_block_band_change);
    RUN_TEST(test_AC_tuner_setting_not_applied_while_powered_off);
    RUN_TEST(test_AG_AF_gain_commands);
    RUN_TEST(test_AI_auto_information_commands);
    RUN_TEST(test_BC_beat_cancel_commands);
    RUN_TEST(test_BD_band_commands);
    RUN_TEST(test_BU_band_up_down_commands);
    RUN_TEST(test_BY_busy_commands);
    RUN_TEST(test_CA_CW_break_in_commands);
    RUN_TEST(test_CG_carrier_gain_commands);
    RUN_TEST(test_CT_CTCSS_commands);
    RUN_TEST(test_DA_data_mode_commands);
    RUN_TEST(test_DN_microphone_down_commands);
    RUN_TEST(test_FB_VFO_B_frequency_commands);
    RUN_TEST(test_FL_IF_filter_commands);
    RUN_TEST(test_uiff_enable_applies_filter_immediately);
    RUN_TEST(test_uiff_filter_follows_rx_vfo);
    RUN_TEST(test_uiff_leaving_split_does_not_revert_filter);
    RUN_TEST(test_uiff_disabled_never_changes_filter);
    RUN_TEST(test_uiff_cw_rev_also_triggers);
    RUN_TEST(test_FR_function_receive_commands);
    RUN_TEST(test_FS_fine_step_commands);
    RUN_TEST(test_FT_function_transmit_commands);
    RUN_TEST(test_FW_DSP_filter_commands);
    RUN_TEST(test_GT_AGC_commands);
    RUN_TEST(test_ID_radio_identification_commands);
    RUN_TEST(test_IS_DSP_filter_shift_commands);
    RUN_TEST(test_IS_set_uses_radio_rounding_and_mode);
    RUN_TEST(test_KS_keying_speed_commands);
    RUN_TEST(test_KY_keying_commands);
    RUN_TEST(test_LK_lock_commands);
    RUN_TEST(test_LM_load_message_commands);
    RUN_TEST(test_MC_memory_channel_commands);
    RUN_TEST(test_MG_microphone_gain_commands);
    RUN_TEST(test_ML_monitor_level_commands);
    RUN_TEST(test_MR_memory_read_commands);
    RUN_TEST(test_MW_memory_write_commands);
    RUN_TEST(test_NB_noise_blanker_commands);
    RUN_TEST(test_NL_noise_blanker_level_commands);
    RUN_TEST(test_NR_noise_reduction_commands);
    RUN_TEST(test_NT_notch_commands);
    RUN_TEST(test_PA_preamp_commands);
    RUN_TEST(test_PB_passband_tuning_commands);
    RUN_TEST(test_PC_power_control_commands);
    RUN_TEST(test_PL_speech_processor_commands);
    RUN_TEST(test_PR_speech_processor_commands);
    RUN_TEST(test_processor_and_data_modes_are_mutually_exclusive);
    RUN_TEST(test_QI_QMB_inquiry_commands);
    RUN_TEST(test_QR_quick_memory_commands);
    RUN_TEST(test_RA_attenuator_commands);
    RUN_TEST(test_RC_RIT_clear_commands);
    RUN_TEST(test_RD_RIT_down_commands);
    RUN_TEST(test_RG_RF_gain_commands);
    RUN_TEST(test_RL_noise_reduction_level_commands);
    RUN_TEST(test_RL_cache_invalidated_by_NR_mode_change);
    RUN_TEST(test_RM_read_meter_commands);
    RUN_TEST(test_RT_RIT_commands);
    RUN_TEST(test_RU_RIT_up_commands);
    RUN_TEST(test_SC_scan_commands);
    RUN_TEST(test_SD_CW_break_in_delay_commands);
    RUN_TEST(test_SH_slope_high_commands);
    RUN_TEST(test_SL_slope_low_commands);
    RUN_TEST(test_SM_S_meter_commands);
    RUN_TEST(test_SQ_squelch_commands);
    RUN_TEST(test_TC_tone_commands);
    RUN_TEST(test_TN_tone_number_commands);
    RUN_TEST(test_TO_tone_offset_commands);
    RUN_TEST(test_TS_TF_set_commands);
    RUN_TEST(test_TX_transmit_commands);
    RUN_TEST(test_UP_microphone_up_commands);
    RUN_TEST(test_VD_VOX_delay_commands);
    RUN_TEST(test_VG_VOX_gain_commands);
    RUN_TEST(test_VV_VFO_commands);
    RUN_TEST(test_VX_VOX_commands);
    RUN_TEST(test_XT_XIT_commands);
    RUN_TEST(test_UIDE_display_communication_enable);
    RUN_TEST(test_display_dedup_invalidated_on_FA_forward_failure);
    RUN_TEST(test_display_dedup_invalidated_on_SM_forward_failure);
    RUN_TEST(test_display_dedup_invalidated_on_IF_forward_failure);
    RUN_TEST(test_paired_answer_consumes_tcp_ai0_pending_query);
    RUN_TEST(test_paired_display_answer_failure_leaves_dedup_rolled_back);
    RUN_TEST(test_shouldClearStuckTuning_helper);
    RUN_TEST(test_fa_answer_during_tx_tune_updates_vfo_and_display);
    RUN_TEST(test_if_answer_during_tx_tune_reaches_display);
    RUN_TEST(test_vfo_gesture_end_preserves_transmit_tune_mode);
    RUN_TEST(test_error_rate_warning_uses_live_rolling_window);

    // Advanced test scenarios
    RUN_TEST(test_command_error_handling);
    RUN_TEST(test_command_sequencing);
    RUN_TEST(test_parameter_validation);
    RUN_TEST(test_memory_operations);
    RUN_TEST(test_frequency_operations);
    RUN_TEST(test_mode_operations);
    RUN_TEST(test_filter_operations);

    // Programmer tool compatibility tests
    RUN_TEST(test_TC_format_has_space);
    RUN_TEST(test_AI0_forwards_query_responses);
    RUN_TEST(test_AI0_suppresses_unsolicited_responses);
    RUN_TEST(test_AI0_set_suppresses_internal_radio_AI_and_unsolicited_updates);
    RUN_TEST(test_radio_AI_answer_is_not_exposed_to_CAT_clients);
    RUN_TEST(test_query_origin_rejects_hash_collision);
    RUN_TEST(test_unhandled_command_returns_error);
    RUN_TEST(test_programmer_startup_sequence);

    // Parameterized-read AI0 query tracking tests
    RUN_TEST(test_MR_AI0_forwards_query_response);
    RUN_TEST(test_bare_selector_reads_rejected_locally);
    RUN_TEST(test_EX_parameterized_read_AI0);
    RUN_TEST(test_AG_parameterized_read_AI0);
    RUN_TEST(test_SU_parameterized_read_AI0);
    RUN_TEST(test_SS_parameterized_read_AI0);

    // Radio ?; forwarding tests
    RUN_TEST(test_MR_error_response_forwarded_to_CDC0);
    RUN_TEST(test_unsolicited_error_suppressed);

    // Fix 7/8/9 regression tests
    RUN_TEST(test_origin_consumed_after_first_matched_answer);
    RUN_TEST(test_origin_pending_count_delivers_each_answer_in_burst);
    RUN_TEST(test_light_query_tracker_no_collision_between_vd_and_md);
    RUN_TEST(test_light_query_tracker_saturation_overwrites_oldest);
    RUN_TEST(test_error_reply_routes_to_requesting_interface);
    RUN_TEST(test_error_attributed_to_last_wire_write_not_cached_query);
    RUN_TEST(test_ex_answer_in_ai_mode_reaches_only_the_querying_port);
    RUN_TEST(test_radio_answers_reach_ai2_cdc1);
    RUN_TEST(test_radio_answer_returns_to_ai0_cdc1_that_queried);
    RUN_TEST(test_malformed_radio_frame_is_not_forwarded);
    RUN_TEST(test_stale_ts_read_answers_ai2_cdc1_once);
    RUN_TEST(test_xo_answer_reaches_display_once_in_ai0_and_ai2);
    RUN_TEST(test_macro_ex_read_does_not_reach_ai_client);
    RUN_TEST(test_question_mark_without_ring_entry_is_suppressed);
    RUN_TEST(test_macro_query_is_logged_as_sent_to_radio);
    RUN_TEST(test_ct_query_is_answered);
    RUN_TEST(test_if_tone_function_feeds_to_and_ct);
    RUN_TEST(test_if_p14_follows_tone_function);
    RUN_TEST(test_vs0_status_follows_radio_answers);
    RUN_TEST(test_vs0_status_cleared_at_power_off);

    // Radio-TX background backpressure
    RUN_TEST(test_background_tx_headroom_leaves_interactive_reserve);
    RUN_TEST(test_background_send_stops_when_powered_off);

    // Radio-TX coalescing, pacing, drop logging, AI mode, transverter sync
    RUN_TEST(test_radio_tx_coalescer_classify);
    RUN_TEST(test_radio_tx_coalescer_latest_value_wins);
    RUN_TEST(test_radio_tx_coalescer_vfos_independent_and_discard);
    RUN_TEST(test_radio_tx_coalescer_close_keeps_order);
    RUN_TEST(test_radio_tx_coalescer_close_both_vfos);
    RUN_TEST(test_radio_tx_barrier_rx_cancels_earlier_tx);
    RUN_TEST(test_boot_sync_gate_rerun_on_request_in_flight);
    RUN_TEST(test_macro_PS1_after_user_power_off_reaches_radio);
    RUN_TEST(test_TC_set_rejects_invalid_state);
    RUN_TEST(test_TC_answer_forwards_radio_state);
    RUN_TEST(test_rit_xit_ui_adjust_dispatches_clamped_step_once);
    RUN_TEST(test_radio_tx_pacing_one_frame_per_tick);
    RUN_TEST(test_drop_log_throttle_folds_burst);
    RUN_TEST(test_radio_ai_mode_satisfaction);
    RUN_TEST(test_radio_state_ai_mode_starts_unknown);
    RUN_TEST(test_transverter_sync_menus_skipped_in_ex_sweep);

    cleanupSharedRadioManager();
}
} // namespace
