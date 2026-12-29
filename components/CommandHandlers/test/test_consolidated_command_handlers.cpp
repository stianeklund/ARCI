#include "unity.h"
#include "test_hooks.h"
#include "ExtendedCommandHandler.h"
#include "FrequencyVfoCommandHandler.h"
#include "RadioManager.h"
#include "StatusInfoCommandHandler.h"
#include "esp_timer.h"
#include <algorithm>
#include <iomanip>
#include <memory>
#include <sstream>

#include "MockSerialHandler.h"

class MockSerialHandler;
using namespace radio;

static MockSerialHandler *mockRadioSerial;
static MockSerialHandler *mockUsbSerial;
static std::unique_ptr<RadioManager> testRadioManager;
static constexpr uint64_t DEFAULT_TX_LIMIT_US = TransmitOwnership::DEFAULT_LIMIT_S * 1'000'000ULL;


// Clean initialization function since Unity setUp() is not being called reliably
void initializeTestObjects()
{
    if (mockRadioSerial) {
        delete mockRadioSerial;
        mockRadioSerial = nullptr;
    }
    if (mockUsbSerial) {
        delete mockUsbSerial;
        mockUsbSerial = nullptr;
    }
    testRadioManager.reset();

    mockRadioSerial = new MockSerialHandler();
    mockUsbSerial = new MockSerialHandler();

    testRadioManager = std::make_unique<RadioManager>(static_cast<ISerialChannel &>(*mockRadioSerial),
                                                      static_cast<ISerialChannel &>(*mockUsbSerial));

    // Start RadioManager tasks (required after Phase 1.1 refactoring)
    esp_err_t ret = testRadioManager->startTasks();
    if (ret != ESP_OK) {
        ESP_LOGE("CommandHandlerTests", "Failed to start RadioManager tasks");
    }

    if (testRadioManager) {
        // Clear any previous state
        mockRadioSerial->sentMessages.clear();
        mockRadioSerial->clearReceivedMessages();
        mockUsbSerial->sentMessages.clear();
        mockUsbSerial->clearReceivedMessages();
    }
}

// Using per-test initialization via initializeTestObjects(); no global setUp/tearDown.

// =============================================================================
// FrequencyVfoCommandHandler Tests
// =============================================================================

void test_frequency_vfo_handler_fa_command()
{
    // Initialize test objects since Unity setUp is not called reliably
    initializeTestObjects();

    // Test FA (VFO A frequency) command - FA requires 11 digits per TS-590SG spec
    const std::string testCommand = "FA00014150000;";

    // First verify that the RadioManager is properly constructed
    TEST_ASSERT_NOT_NULL(testRadioManager.get());

    // Process command through the local CAT handler
    testRadioManager->getLocalCATHandler().parseMessage(testCommand);

    // Verify VFO A frequency was updated (14.15 MHz = 14150000 Hz)
    TEST_ASSERT_EQUAL_UINT32(14150000, testRadioManager->getVfoAFrequency());
}

void test_frequency_vfo_handler_ch_command()
{
    // Test CH (MULTI/CH encoder step) command

    // Safety check - if RadioManager construction failed, skip this test
    if (!testRadioManager) {
        TEST_IGNORE_MESSAGE("RadioManager construction failed");
        return;
    }

    const std::string testCommand = "CH0;";

    // Process command through the local CAT handler
    testRadioManager->getLocalCATHandler().parseMessage(testCommand);

    // Test passes if no exceptions are thrown
    TEST_ASSERT_TRUE(true);
}

void test_frequency_vfo_handler_vv_command()
{
    // Safety check - if RadioManager construction failed, skip this test
    if (!testRadioManager) {
        TEST_IGNORE_MESSAGE("RadioManager construction failed");
        return;
    }

    // Set different frequencies for VFO A and B first
    testRadioManager->updateVfoAFrequency(14150000);
    testRadioManager->updateVfoBFrequency(7050000);

    // Test VV (VFO copy A=B) command
    const std::string testCommand = "VV;";

    // Process command through the local CAT handler
    testRadioManager->getLocalCATHandler().parseMessage(testCommand);

    // Verify VFO B now matches VFO A
    TEST_ASSERT_EQUAL_UINT32(testRadioManager->getVfoAFrequency(), testRadioManager->getVfoBFrequency());
}

void test_frequency_up_zero_step_no_change()
{
    initializeTestObjects();

    const uint32_t startFreq = 7'000'000UL;
    testRadioManager->updateVfoAFrequency(startFreq);
    testRadioManager->updateMode(3);

    mockRadioSerial->sentMessages.clear();

    testRadioManager->getLocalCATHandler().parseMessage("UP00;");

    TEST_ASSERT_FALSE(mockRadioSerial->sentMessages.empty());
    TEST_ASSERT_EQUAL_STRING("UP00;", mockRadioSerial->sentMessages.back().c_str());
    TEST_ASSERT_EQUAL_UINT32(startFreq, static_cast<uint32_t>(testRadioManager->getVfoAFrequency()));
}

void test_frequency_up_multi_step_updates_state()
{
    initializeTestObjects();

    const uint32_t startFreq = 7'000'000UL;
    testRadioManager->updateVfoAFrequency(startFreq);
    testRadioManager->updateMode(3); // CW => 500 Hz step

    mockRadioSerial->sentMessages.clear();

    testRadioManager->getLocalCATHandler().parseMessage("UP12;");

    TEST_ASSERT_FALSE(mockRadioSerial->sentMessages.empty());
    TEST_ASSERT_EQUAL_STRING("UP12;", mockRadioSerial->sentMessages.back().c_str());

    const uint32_t expected = startFreq + (500UL * 12UL);
    TEST_ASSERT_EQUAL_UINT32(expected, static_cast<uint32_t>(testRadioManager->getVfoAFrequency()));
}

void test_frequency_dn_multi_step_updates_state()
{
    initializeTestObjects();

    const uint32_t startFreq = 7'000'000UL;
    testRadioManager->updateVfoAFrequency(startFreq);
    testRadioManager->updateMode(3); // CW => 500 Hz step

    mockRadioSerial->sentMessages.clear();

    testRadioManager->getLocalCATHandler().parseMessage("DN05;");

    TEST_ASSERT_FALSE(mockRadioSerial->sentMessages.empty());
    TEST_ASSERT_EQUAL_STRING("DN05;", mockRadioSerial->sentMessages.back().c_str());

    const uint32_t expected = startFreq - (500UL * 5UL);
    TEST_ASSERT_EQUAL_UINT32(expected, static_cast<uint32_t>(testRadioManager->getVfoAFrequency()));
}

void test_frequency_fr_local_set_does_not_trigger_if_query()
{
    initializeTestObjects();

    mockRadioSerial->clearSentMessages();
    mockUsbSerial->clearSentMessages();

    testRadioManager->getLocalCATHandler().parseMessage("FR1;");

    TEST_ASSERT_FALSE(mockRadioSerial->sentMessages.empty());
    TEST_ASSERT_EQUAL_STRING("FR1;", mockRadioSerial->sentMessages.front().c_str());
    const auto it =
        std::find(mockRadioSerial->sentMessages.begin(), mockRadioSerial->sentMessages.end(), std::string{"IF;"});
    TEST_ASSERT_TRUE_MESSAGE(it == mockRadioSerial->sentMessages.end(), "Local FR should not trigger IF query");
}

void test_frequency_fr_remote_answer_triggers_single_if_query()
{
    initializeTestObjects();

    mockRadioSerial->clearSentMessages();
    mockUsbSerial->clearSentMessages();

    testRadioManager->getRemoteCATHandler().parseMessage("FR1;");

    TEST_ASSERT_TRUE(mockRadioSerial->sentMessages.size() >= 1);
    TEST_ASSERT_EQUAL_STRING("IF;", mockRadioSerial->sentMessages.back().c_str());

    // Subsequent FT answer should not schedule another IF within TTL_REALTIME window
    mockRadioSerial->sentMessages.clear();
    testRadioManager->getRemoteCATHandler().parseMessage("FT0;");
    TEST_ASSERT_TRUE(mockRadioSerial->sentMessages.empty());
}

void test_frequency_ft_local_set_does_not_trigger_if_query()
{
    initializeTestObjects();

    mockRadioSerial->clearSentMessages();

    testRadioManager->getLocalCATHandler().parseMessage("FT1;");

    TEST_ASSERT_FALSE(mockRadioSerial->sentMessages.empty());
    TEST_ASSERT_EQUAL_STRING("FT1;", mockRadioSerial->sentMessages.front().c_str());
    const auto it =
        std::find(mockRadioSerial->sentMessages.begin(), mockRadioSerial->sentMessages.end(), std::string{"IF;"});
    TEST_ASSERT_TRUE_MESSAGE(it == mockRadioSerial->sentMessages.end(), "Local FT should not trigger IF query");
}

void test_frequency_ft_remote_answer_triggers_if_query_once()
{
    initializeTestObjects();

    mockRadioSerial->clearSentMessages();

    testRadioManager->getRemoteCATHandler().parseMessage("FT1;");

    TEST_ASSERT_TRUE(mockRadioSerial->sentMessages.size() >= 1);
    TEST_ASSERT_EQUAL_STRING("IF;", mockRadioSerial->sentMessages.back().c_str());
}

void test_frequency_fb_usb_query_uses_cache_when_fresh()
{
    initializeTestObjects();

    testRadioManager->updateVfoBFrequency(10'132'000ULL);
    mockRadioSerial->clearSentMessages();
    mockUsbSerial->clearSentMessages();

    testRadioManager->getLocalCATHandler().parseMessage("FB;");

    TEST_ASSERT_TRUE(mockRadioSerial->sentMessages.empty());
    const auto &messages = mockUsbSerial->sentMessages;
    const auto it = std::find(messages.begin(), messages.end(), std::string{"FB00010132000;"});
    TEST_ASSERT_TRUE_MESSAGE(it != messages.end(), "Expected cached FB response on USB");
}

void test_frequency_fb_usb_query_forwards_when_cache_stale()
{
    initializeTestObjects();

    testRadioManager->updateVfoBFrequency(10'120'000ULL);
    // Force cache to be stale by setting timestamp to 0 AFTER the frequency update
    testRadioManager->getState().commandCache.record("FB", 0);

    mockRadioSerial->clearSentMessages();
    mockUsbSerial->clearSentMessages();

    testRadioManager->getLocalCATHandler().parseMessage("FB;");

    // When cache is stale, FB responds with cached value AND forwards query to radio
    TEST_ASSERT_FALSE(mockRadioSerial->sentMessages.empty());
    TEST_ASSERT_EQUAL_STRING("FB;", mockRadioSerial->sentMessages.back().c_str());
    TEST_ASSERT_FALSE(mockUsbSerial->sentMessages.empty()); // Cached response sent to USB
    TEST_ASSERT_EQUAL_STRING("FB00010120000;", mockUsbSerial->sentMessages.back().c_str());

    mockRadioSerial->sentMessages.clear();
    mockUsbSerial->clearSentMessages();

    testRadioManager->getRemoteCATHandler().parseMessage("FB00010132000;");

    // State should be updated from radio's answer
    TEST_ASSERT_EQUAL_UINT32(static_cast<uint32_t>(10'132'000ULL),
                             static_cast<uint32_t>(testRadioManager->getVfoBFrequency()));

    // Note: Fresh answer is NOT forwarded to USB because we already sent cached response.
    // This is by design - see BaseCommandHandler "avoid duplicates" comment.
    // The cached response (10,120,000) was sent immediately; the fresh data (10,132,000)
    // updates internal state but doesn't generate a second response to the same query.
}

// =============================================================================
// ModeCommandHandler Tests
// =============================================================================

void test_mode_handler_md_command()
{
    // Safety check - if RadioManager construction failed, skip this test
    if (!testRadioManager) {
        TEST_IGNORE_MESSAGE("RadioManager construction failed");
        return;
    }

    // Test MD (mode) command
    const std::string testCommand = "MD2;";

    // Process command through the local CAT handler
    testRadioManager->getLocalCATHandler().parseMessage(testCommand);

    // Verify mode was updated
    TEST_ASSERT_EQUAL_INT(2, testRadioManager->getMode());
}

void test_mode_handler_bu_command()
{
    // Safety check - if RadioManager construction failed, skip this test
    if (!testRadioManager) {
        TEST_IGNORE_MESSAGE("RadioManager construction failed");
    }

    // Test BU (band up) command - new command in expanded ModeCommandHandler
    const std::string testCommand = "BU02;";

    // Process command through the local CAT handler
    testRadioManager->getLocalCATHandler().parseMessage(testCommand);

    // Test passes if no exceptions are thrown
    TEST_ASSERT_TRUE(true);
}

// =============================================================================
// GainLevelCommandHandler Tests
// =============================================================================

void test_gain_level_handler_ag_command()
{
    // Safety check - if RadioManager construction failed, skip this test
    if (!testRadioManager) {
        TEST_IGNORE_MESSAGE("RadioManager construction failed");
        return;
    }

    // Test AG (AF gain) command
    const std::string testCommand = "AG0020;";

    // Process command through the local CAT handler
    testRadioManager->getLocalCATHandler().parseMessage(testCommand);

    // Verify AF gain was updated (if getter exists)
    // TEST_ASSERT_EQUAL_INT(50, testRadioManager->getAfGain());
    TEST_ASSERT_TRUE(true);
}


// =============================================================================
// Non-throwing numeric parsing regression tests
//
// CONFIG_COMPILER_CXX_EXCEPTIONS is not enabled on this target, so any
// std::stoi/std::stoull on a non-numeric CAT parameter would call abort()
// and reboot the firmware. These tests exercise malformed input through the
// real dispatch path (CATHandler -> CommandDispatcher -> handler) to prove
// the handlers reject bad input gracefully instead of crashing.
// =============================================================================

void test_pl_set_rejects_non_numeric()
{
    initializeTestObjects();

    // Seed non-default state so a "still zero" pass can't hide a bug.
    testRadioManager->getState().tx.speechProcessorInLevel.store(42);
    testRadioManager->getState().tx.speechProcessorOutLevel.store(37);

    // PLABC050; - CatParser splits this into P1="ABC", P2="050". "ABC" is not
    // numeric; the handler must reject it instead of calling std::stoi/abort.
    testRadioManager->getLocalCATHandler().parseMessage("PLABC050;");

    // Rejected SET must never be forwarded to the radio
    TEST_ASSERT_TRUE(mockRadioSerial->sentMessages.empty());

    // Dispatcher replies "?;" to the originating (USB) source
    const auto usbIt =
        std::find(mockUsbSerial->sentMessages.begin(), mockUsbSerial->sentMessages.end(), std::string{"?;"});
    TEST_ASSERT_TRUE(usbIt != mockUsbSerial->sentMessages.end());

    // State must remain untouched (proves rejection, not merely default values)
    TEST_ASSERT_EQUAL_INT(42, testRadioManager->getState().tx.speechProcessorInLevel.load());
    TEST_ASSERT_EQUAL_INT(37, testRadioManager->getState().tx.speechProcessorOutLevel.load());
}

void test_pl_set_rejects_out_of_range()
{
    initializeTestObjects();

    testRadioManager->getState().tx.speechProcessorInLevel.store(42);
    testRadioManager->getState().tx.speechProcessorOutLevel.store(37);

    // PL200050; - both fields are numeric but "200" is outside the 0-100 range.
    testRadioManager->getLocalCATHandler().parseMessage("PL200050;");

    TEST_ASSERT_TRUE(mockRadioSerial->sentMessages.empty());
    const auto usbIt =
        std::find(mockUsbSerial->sentMessages.begin(), mockUsbSerial->sentMessages.end(), std::string{"?;"});
    TEST_ASSERT_TRUE(usbIt != mockUsbSerial->sentMessages.end());
    TEST_ASSERT_EQUAL_INT(42, testRadioManager->getState().tx.speechProcessorInLevel.load());
    TEST_ASSERT_EQUAL_INT(37, testRadioManager->getState().tx.speechProcessorOutLevel.load());
}

void test_pl_answer_updates_levels_and_forwards_full_frame()
{
    // Regression test: CatParser splits a PL answer into two 3-digit params
    // ("050", "060"), not a single 6-digit param, so the old
    // getStringParam(command, 0).length() == 6 check never matched, state was
    // never updated, and only "PL050;" (param 0 alone) was forwarded instead
    // of the full "PL050060;" frame.
    initializeTestObjects();

    testRadioManager->getState().tx.speechProcessorInLevel.store(0);
    testRadioManager->getState().tx.speechProcessorOutLevel.store(0);

    // Record a pending PL query from USB so the answer will be routed back
    const uint64_t nowUs = esp_timer_get_time();
    testRadioManager->getState().queryTracker.recordQuery("PL", nowUs);
    testRadioManager->noteQueryOrigin("PL", CommandSource::UsbCdc0, nowUs);

    mockUsbSerial->clearSentMessages();

    testRadioManager->getRemoteCATHandler().parseMessage("PL050060;");

    TEST_ASSERT_EQUAL_INT(50, testRadioManager->getState().tx.speechProcessorInLevel.load());
    TEST_ASSERT_EQUAL_INT(60, testRadioManager->getState().tx.speechProcessorOutLevel.load());

    const auto &messages = mockUsbSerial->sentMessages;
    const auto it = std::find(messages.begin(), messages.end(), std::string{"PL050060;"});
    TEST_ASSERT_TRUE_MESSAGE(it != messages.end(), "Expected full PL050060; answer forwarded to USB");
}

void test_pr_query_reflects_state()
{
    // Regression test: PR; used to always answer "PR0;" regardless of the
    // actual RadioState::tx.processor value. It must now reflect state, like the
    // VX handler does for voxEnabled.
    initializeTestObjects();

    // Keep dataMode at 0 so setting PR1 doesn't also dispatch DA0; (another test
    // in this binary, e.g. the XI VFO-A test, leaves dataMode == 1, so force it
    // rather than asserting a value that depends on Unity test ordering.)
    testRadioManager->getState().vfo.dataMode.store(0);

    testRadioManager->getLocalCATHandler().parseMessage("PR1;");
    TEST_ASSERT_TRUE(testRadioManager->getState().tx.processor.load() != 0);

    mockUsbSerial->clearSentMessages();
    testRadioManager->getLocalCATHandler().parseMessage("PR;");
    {
        const auto &messages = mockUsbSerial->sentMessages;
        const auto it = std::find(messages.begin(), messages.end(), std::string{"PR1;"});
        TEST_ASSERT_TRUE_MESSAGE(it != messages.end(), "Expected PR1; reflecting processor ON state");
    }

    // Remote answer reports processor OFF
    testRadioManager->getRemoteCATHandler().parseMessage("PR0;");
    TEST_ASSERT_TRUE(testRadioManager->getState().tx.processor.load() == 0);

    mockUsbSerial->clearSentMessages();
    testRadioManager->getLocalCATHandler().parseMessage("PR;");
    {
        const auto &messages = mockUsbSerial->sentMessages;
        const auto it = std::find(messages.begin(), messages.end(), std::string{"PR0;"});
        TEST_ASSERT_TRUE_MESSAGE(it != messages.end(), "Expected PR0; reflecting processor OFF state");
    }
}

void test_as_set_rejects_non_numeric_channel()
{
    initializeTestObjects();

    // AS0XX0001407000030; - P2 (channel) is "XX", non-numeric. Must be
    // rejected before any channel indexing or std::stoi is attempted.
    testRadioManager->getLocalCATHandler().parseMessage("AS0XX0001407000030;");

    TEST_ASSERT_TRUE(mockRadioSerial->sentMessages.empty());
    const auto usbIt =
        std::find(mockUsbSerial->sentMessages.begin(), mockUsbSerial->sentMessages.end(), std::string{"?;"});
    TEST_ASSERT_TRUE(usbIt != mockUsbSerial->sentMessages.end());
}

void test_sm_answer_rejects_non_numeric_value()
{
    initializeTestObjects();

    // Seed a non-default value so "unchanged" can't be confused with "left at 0".
    testRadioManager->getState().meters.meterSmRaw.store(1234);

    // SMXXXX; - a malformed answer from the radio side. Must not crash and
    // must leave the cached meter value unchanged.
    testRadioManager->getRemoteCATHandler().parseMessage("SMXXXX;");

    TEST_ASSERT_EQUAL_INT(1234, testRadioManager->getState().meters.meterSmRaw.load());
}

// =============================================================================
// StatusInfoCommandHandler Tests
// =============================================================================

void test_status_info_if_response_tracks_active_vfo()
{
    initializeTestObjects();

    testRadioManager->updateVfoAFrequency(7'100'000ULL);
    testRadioManager->updateVfoBFrequency(14'070'000ULL);
    testRadioManager->updateRxVfo(0);
    testRadioManager->updateTxVfo(1);
    testRadioManager->updateMode(2); // USB mode

    auto &state = testRadioManager->getState();
    state.transmitOwnership.forceRelease();

    const std::string rxResponse = StatusInfoCommandHandler::formatIFResponse(state);
    TEST_ASSERT_TRUE_MESSAGE(rxResponse.starts_with("IF00007100000"), rxResponse.c_str());
    TEST_ASSERT_TRUE_MESSAGE(rxResponse.size() > 30, "IF response shorter than expected");
    TEST_ASSERT_EQUAL_CHAR_MESSAGE('0', rxResponse[30], "RX IF response should indicate VFO A");

    state.transmitOwnership.tryAcquire(CommandSource::Remote, esp_timer_get_time());
    const std::string txResponse = StatusInfoCommandHandler::formatIFResponse(state);
    TEST_ASSERT_TRUE_MESSAGE(txResponse.starts_with("IF00014070000"), txResponse.c_str());
    TEST_ASSERT_TRUE_MESSAGE(txResponse.size() > 30, "IF response shorter than expected");
    state.transmitOwnership.forceRelease();
    TEST_ASSERT_EQUAL_CHAR_MESSAGE('1', txResponse[30], "TX IF response should indicate VFO B");
}

void test_status_info_remote_if_rx_broadcasts_release()
{
    initializeTestObjects();

    auto &state = testRadioManager->getState();
    state.vfo.mode.store(3); // ensure IF formatter emits valid mode digit

    state.transmitOwnership.tryAcquire(CommandSource::Remote, esp_timer_get_time());
    const std::string ifTx = StatusInfoCommandHandler::formatIFResponse(state);

    state.transmitOwnership.forceRelease();
    const std::string ifRx = StatusInfoCommandHandler::formatIFResponse(state);

    // Simulate radio entering TX via IF answer
    testRadioManager->getRemoteCATHandler().parseMessage(ifTx);

    // Clear any IF forwarding noise before testing RX broadcast
    mockUsbSerial->clearSentMessages();

    // Simulate radio returning to RX via IF answer
    testRadioManager->getRemoteCATHandler().parseMessage(ifRx);

    TEST_ASSERT_FALSE(state.transmitOwnership.isTransmitting());

    const auto &messages = mockUsbSerial->sentMessages;
    const auto it = std::find(messages.begin(), messages.end(), std::string{"RX;"});
    TEST_ASSERT_TRUE_MESSAGE(it != messages.end(), "Expected RX; broadcast to USB after IF RX");
}

void test_status_info_xi_returns_tx_frequency_in_split_mode()
{
    initializeTestObjects();

    testRadioManager->updateVfoAFrequency(7'100'000ULL);
    testRadioManager->updateVfoBFrequency(14'070'000ULL);
    testRadioManager->updateMode(2);
    testRadioManager->updateDataMode(0);
    testRadioManager->updateRxVfo(0);
    testRadioManager->updateTxVfo(1);
    testRadioManager->updateSplitEnabled(true);

    mockUsbSerial->clearSentMessages();

    testRadioManager->getLocalCATHandler().parseMessage("XI;");

    TEST_ASSERT_FALSE_MESSAGE(mockUsbSerial->sentMessages.empty(), "Expected XI response to be sent to USB");
    const std::string &response = mockUsbSerial->sentMessages.back();
    TEST_ASSERT_TRUE_MESSAGE(response.starts_with("XI00014070000"), response.c_str());
}

void test_status_info_xi_returns_rx_frequency_in_simplex_mode()
{
    initializeTestObjects();

    testRadioManager->updateVfoAFrequency(7'100'000ULL);
    testRadioManager->updateVfoBFrequency(14'070'000ULL);
    testRadioManager->updateMode(2);
    testRadioManager->updateDataMode(0);
    testRadioManager->updateRxVfo(0);
    testRadioManager->updateTxVfo(0);
    testRadioManager->updateSplitEnabled(false);

    mockUsbSerial->clearSentMessages();

    testRadioManager->getLocalCATHandler().parseMessage("XI;");

    TEST_ASSERT_FALSE_MESSAGE(mockUsbSerial->sentMessages.empty(), "Expected XI response to be sent to USB");
    const std::string &response = mockUsbSerial->sentMessages.back();
    TEST_ASSERT_TRUE_MESSAGE(response.starts_with("XI00007100000"), response.c_str());
}

void test_status_info_xi_answer_updates_tx_vfo_b_frequency()
{
    initializeTestObjects();

    testRadioManager->updateTxVfo(1);
    testRadioManager->updateVfoAFrequency(7'080'000ULL);
    testRadioManager->updateVfoBFrequency(14'000'000ULL);

    // Record a pending XI query from USB so the answer will be routed back
    const uint64_t nowUs = esp_timer_get_time();
    testRadioManager->getState().queryTracker.recordQuery("XI", nowUs);
    testRadioManager->noteQueryOrigin("XI", CommandSource::UsbCdc0, nowUs);

    mockUsbSerial->clearSentMessages();

    testRadioManager->getRemoteCATHandler().parseMessage("XI000101320002000;");

    TEST_ASSERT_EQUAL_UINT32(static_cast<uint32_t>(10'132'000ULL),
                             static_cast<uint32_t>(testRadioManager->getVfoBFrequency()));
    TEST_ASSERT_EQUAL_INT(2, testRadioManager->getMode());
    TEST_ASSERT_EQUAL_INT(0, testRadioManager->getState().vfo.dataMode.load());

    const auto &messages = mockUsbSerial->sentMessages;
    const auto it = std::find(messages.begin(), messages.end(), std::string{"XI000101320002000;"});
    TEST_ASSERT_TRUE_MESSAGE(it != messages.end(), "Expected XI answer forwarded to USB");
}

void test_status_info_xi_answer_updates_tx_vfo_a_frequency()
{
    initializeTestObjects();

    testRadioManager->updateTxVfo(0);
    testRadioManager->updateVfoAFrequency(7'050'000ULL);
    testRadioManager->updateVfoBFrequency(14'010'000ULL);

    // Record a pending XI query from USB so the answer will be routed back
    const uint64_t nowUs = esp_timer_get_time();
    testRadioManager->getState().queryTracker.recordQuery("XI", nowUs);
    testRadioManager->noteQueryOrigin("XI", CommandSource::UsbCdc0, nowUs);

    mockUsbSerial->clearSentMessages();

    testRadioManager->getRemoteCATHandler().parseMessage("XI000101330001100;");

    TEST_ASSERT_EQUAL_UINT32(static_cast<uint32_t>(10'133'000ULL),
                             static_cast<uint32_t>(testRadioManager->getVfoAFrequency()));
    TEST_ASSERT_EQUAL_UINT32(static_cast<uint32_t>(14'010'000ULL),
                             static_cast<uint32_t>(testRadioManager->getVfoBFrequency()));
    TEST_ASSERT_EQUAL_INT(1, testRadioManager->getState().vfo.dataMode.load());

    const auto &messages = mockUsbSerial->sentMessages;
    const auto it = std::find(messages.begin(), messages.end(), std::string{"XI000101330001100;"});
    TEST_ASSERT_TRUE_MESSAGE(it != messages.end(), "Expected XI answer forwarded to USB");
}

void test_status_info_xi_answer_with_wrong_width_is_dropped()
{
    initializeTestObjects();

    testRadioManager->updateTxVfo(0);
    testRadioManager->updateVfoAFrequency(7'050'000ULL);

    const uint64_t nowUs = esp_timer_get_time();
    testRadioManager->getState().queryTracker.recordQuery("XI", nowUs);
    testRadioManager->noteQueryOrigin("XI", CommandSource::UsbCdc0, nowUs);
    mockUsbSerial->clearSentMessages();

    // One P4 digit short: not XIP1(11)P2P3P4P4;, so nothing is updated or routed
    testRadioManager->getRemoteCATHandler().parseMessage("XI00010133000110;");

    TEST_ASSERT_EQUAL_UINT32(static_cast<uint32_t>(7'050'000ULL),
                             static_cast<uint32_t>(testRadioManager->getVfoAFrequency()));
    const auto &messages = mockUsbSerial->sentMessages;
    TEST_ASSERT_TRUE(
        std::none_of(messages.begin(), messages.end(), [](const std::string &m) { return m.starts_with("XI"); }));
}


void test_status_info_if_answer_updates_split_vfo_targets()
{
    initializeTestObjects();

    constexpr uint64_t initialVfoA = 7'002'010ULL;
    constexpr uint64_t initialVfoB = 7'004'500ULL;
    constexpr uint64_t reportedTxFrequency = 7'004'570ULL;

    testRadioManager->updateVfoAFrequency(initialVfoA);
    testRadioManager->updateVfoBFrequency(initialVfoB);
    testRadioManager->updateRxVfo(0);
    testRadioManager->updateTxVfo(1);
    testRadioManager->updateSplitEnabled(true);

    std::string ifTx = "IF00007004570"; // P1 frequency placeholder
    ifTx += "     ";                    // P2: five spaces
    ifTx += " 0000";                    // P3: offset +0 Hz
    ifTx += "0";                        // P4: RIT OFF
    ifTx += "0";                        // P5: XIT OFF
    ifTx += "0";                        // P6: memory hundreds digit
    ifTx += "22";                       // P7: memory tens/ones placeholder
    ifTx += "1";                        // P8: TX state
    ifTx += "2";                        // P9: mode (USB)
    ifTx += "1";                        // P10: VFO B selected
    ifTx += "0";                        // P11: scan status
    ifTx += "1";                        // P12: split enabled
    ifTx += "0";                        // P13: tone state
    ifTx += "00";                       // P14: tone frequency index
    ifTx += "0";                        // P15: constant
    ifTx += ";";

    std::ostringstream freqFormatter;
    freqFormatter << std::setw(11) << std::setfill('0') << reportedTxFrequency;
    ifTx.replace(2, 11, freqFormatter.str());

    testRadioManager->getRemoteCATHandler().parseMessage(ifTx);

    TEST_ASSERT_EQUAL_UINT32_MESSAGE(static_cast<uint32_t>(initialVfoA),
                                     static_cast<uint32_t>(testRadioManager->getState().vfo.vfoAFrequency.load()),
                                     "IF TX frame should not disturb VFO A frequency");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(static_cast<uint32_t>(reportedTxFrequency),
                                     static_cast<uint32_t>(testRadioManager->getState().vfo.vfoBFrequency.load()),
                                     "IF TX frame should refresh VFO B frequency");
    TEST_ASSERT_EQUAL_INT_MESSAGE(1, testRadioManager->getState().vfo.currentTxVfo.load(),
                                  "IF TX frame should confirm TX VFO selection");
}

void test_status_info_if_resend_guard_prevents_spam()
{
    initializeTestObjects();

    mockRadioSerial->clearSentMessages();
    mockUsbSerial->clearSentMessages();

    testRadioManager->getLocalCATHandler().parseMessage("IF;");
    TEST_ASSERT_EQUAL_MESSAGE(1, static_cast<int>(mockRadioSerial->sentMessages.size()),
                              "First IF query should forward to radio");

    testRadioManager->getLocalCATHandler().parseMessage("IF;");
    TEST_ASSERT_EQUAL_MESSAGE(1, static_cast<int>(mockRadioSerial->sentMessages.size()),
                              "Guard should suppress rapid repeated IF query");
}


// =============================================================================
// ReceiverProcessingCommandHandler Tests
// =============================================================================

void test_receiver_processing_handler_pa_command()
{
    // Safety check - if RadioManager construction failed, skip this test
    if (!testRadioManager) {
        TEST_IGNORE_MESSAGE("RadioManager construction failed");
        return;
    }

    // Test PA (preamp) command - moved from AntennaCommandHandler
    const std::string testCommand = "PA1;";
    // Process command through the local CAT handler
    testRadioManager->getLocalCATHandler().parseMessage(testCommand);

    TEST_ASSERT_TRUE(testRadioManager->getState().rx.preAmplifier.load());
}

void test_receiver_processing_handler_nr_command()
{
    // Safety check - if RadioManager construction failed, skip this test
    if (!testRadioManager) {
        TEST_IGNORE_MESSAGE("RadioManager construction failed");
    }

    // Test NR (noise reduction) command - new DSP command
    const std::string testCommand = "NR1;";

    // Process command through the local CAT handler
    testRadioManager->getLocalCATHandler().parseMessage(testCommand);

    // Test passes if no exceptions are thrown
    TEST_ASSERT_TRUE(true);
}

// =============================================================================
// MemoryCommandHandler Tests
// =============================================================================

void test_memory_handler_sv_command()
{
    // Safety check - if RadioManager construction failed, skip this test
    if (!testRadioManager) {
        TEST_IGNORE_MESSAGE("RadioManager construction failed");
        return;
    }

    // Test SV (memory transfer) command - newly added
    const std::string testCommand = "SV;";

    // Process command through the local CAT handler
    testRadioManager->getLocalCATHandler().parseMessage(testCommand);

    // Test passes if no exceptions are thrown
    TEST_ASSERT_TRUE(true);
}

void test_memory_handler_mc_command()
{
    // Safety check - if RadioManager construction failed, skip this test
    if (!testRadioManager) {
        TEST_IGNORE_MESSAGE("RadioManager construction failed");
        return;
    }

    // Test MC (memory channel) command
    const std::string testCommand = "MC010;";

    // Process command through the local CAT handler
    testRadioManager->getLocalCATHandler().parseMessage(testCommand);

    // Test passes if no exceptions are thrown
    TEST_ASSERT_TRUE(true);
}

// =============================================================================
// CwCommandHandler Tests
// =============================================================================

void test_cw_handler_ks_command()
{
    // Safety check - if RadioManager construction failed, skip this test
    if (!testRadioManager) {
        TEST_IGNORE_MESSAGE("RadioManager construction failed");
        return;
    }

    // Test KS (keyer speed) command
    const std::string testCommand = "KS025;";

    // Process command through the local CAT handler
    testRadioManager->getLocalCATHandler().parseMessage(testCommand);

    // Test passes if no exceptions are thrown
    TEST_ASSERT_TRUE(true);
}

// =============================================================================
// ScanCommandHandler Tests
// =============================================================================

void test_scan_handler_sc_command()
{
    // Safety check - if RadioManager construction failed, skip this test
    if (!testRadioManager) {
        TEST_IGNORE_MESSAGE("RadioManager construction failed");
        return;
    }

    // Test SC (scan) command
    const std::string testCommand = "SC1;";

    // Process command through the local CAT handler
    testRadioManager->getLocalCATHandler().parseMessage(testCommand);

    // Test passes if no exceptions are thrown
    TEST_ASSERT_TRUE(true);
}

// =============================================================================
// ToneSquelchCommandHandler Tests
// =============================================================================

void test_tone_squelch_handler_sq_command()
{
    // Safety check - if RadioManager construction failed, skip this test
    if (!testRadioManager) {
        TEST_IGNORE_MESSAGE("RadioManager construction failed");
        return;
    }

    // Test SQ (squelch) command - moved from old conflicting handlers
    const std::string testCommand = "SQ0050;";

    // Process command through the local CAT handler
    testRadioManager->getLocalCATHandler().parseMessage(testCommand);

    // Test passes if no exceptions are thrown
    TEST_ASSERT_TRUE(true);
}

// =============================================================================
// MenuConfigCommandHandler Tests
// =============================================================================

void test_menu_config_handler_ex_command()
{
    // Safety check - if RadioManager construction failed, skip this test
    if (!testRadioManager) {
        TEST_IGNORE_MESSAGE("RadioManager construction failed");
        return;
    }

    // Test EX (extended menu) command - moved from conflicting handlers
    const std::string testCommand = "EX00500001;";

    // Process command through the local CAT handler
    testRadioManager->getLocalCATHandler().parseMessage(testCommand);

    // Test passes if no exceptions are thrown
    TEST_ASSERT_TRUE(true);
}

void test_ex_menu_snapshot_matches_state()
{
    // Exercises ExtendedMenuState::snapshot() in isolation - this is the API the
    // NVS deferred-save worker uses off the dispatch task, so it must not touch
    // getValue()/the map directly. A local instance: nothing leaks to other tests.
    ExtendedMenuState menuState;

    menuState.setValue("056", "1");
    menuState.setValue("012", "1234567");  // 7 chars - fits (capacity is 8 incl. NUL)
    menuState.setValue("013", "12345678"); // 8 chars - too long, must be skipped as ""
    menuState.setValue("014", "");         // stored-but-empty value, must be skipped as ""

    ExtendedMenuState::SnapshotValues out{};
    const size_t populated = menuState.snapshot(out);

    TEST_ASSERT_EQUAL_STRING("1", out[56]);
    TEST_ASSERT_EQUAL_STRING("1234567", out[12]);
    TEST_ASSERT_EQUAL_STRING("", out[13]);
    TEST_ASSERT_EQUAL_STRING("", out[14]);

    size_t nonEmptyCount = 0;
    for (size_t i = 0; i < ExtendedMenuState::kSnapshotCount; i++) {
        if (out[i][0] != '\0') nonEmptyCount++;
    }
    TEST_ASSERT_EQUAL(nonEmptyCount, populated);
}

// =============================================================================
// Integration Tests
// =============================================================================

void test_command_routing_priorities()
{
    // Safety check - if RadioManager construction failed, skip this test
    if (!testRadioManager) {
        TEST_IGNORE_MESSAGE("RadioManager construction failed");
        return;
    }

    // Test that commands are routed to the correct consolidated handlers
    // This tests the dispatcher registration order and command routing

    const std::vector<std::string> testCommands = {"FA00014150000;", "RT1;", "CH0;",    "MD2;",       "AG0050;",
                                                   "PA1;",           "NR1;", "TX;",     "MC010;",     "SV;",
                                                   "KS025;",         "SC1;", "SQ0050;", "EX00500001;"};

    for (const auto &command : testCommands) {
        // Process command through the local CAT handler
        testRadioManager->getLocalCATHandler().parseMessage(command);
        // Test passes if no exceptions are thrown during parsing/handling
    }

    TEST_ASSERT_TRUE(true); // Test passes if all commands processed without errors
}

void test_consolidated_handler_coverage()
{
    // Safety check - if RadioManager construction failed, skip this test
    if (!testRadioManager) {
        TEST_IGNORE_MESSAGE("RadioManager construction failed");
        return;
    }

    // Verify that all major command types are handled by consolidated handlers
    const std::vector<std::string> commands = {
        "FA;", "FB;", "FR;", "FT;", "DN;", "UP;", "RT;", "XT;", "CH;", "VV;", // FrequencyVfoCommandHandler
        "MD;", "DA;", "BU;", "BD;",                                           // ModeCommandHandler
        "AG;", "SH;", "SL;",                                                  // GainLevelCommandHandler
        "PA;", "RA;", "NR;", "NB;",                                           // ReceiverProcessingCommandHandler
        "TX;", "RX;", "PC;",                                                  // TransmitterCommandHandler
        "MC;", "MW;", "MR;", "SV;",                                           // MemoryCommandHandler
        "KS;", "KY;", "SD;",                                                  // CwCommandHandler
        "SC;", "SU;", "SW;",                                                  // ScanCommandHandler
        "SQ;", "TO;", "TN;",                                                  // ToneSquelchCommandHandler
        "EX;", "MN;", "LK;"                                                   // MenuConfigCommandHandler
    };

    for (const auto &cmd : commands) {
        // Process command through the local CAT handler
        testRadioManager->getLocalCATHandler().parseMessage(cmd);
        // Test passes if no exceptions are thrown during parsing/handling
    }

    // Verify that all commands processed without errors
    TEST_ASSERT_TRUE(true);
}

// =============================================================================
// TX Ownership Mutual Exclusion Tests
// =============================================================================

void test_tx_ownership_single_source_acquire()
{
    initializeTestObjects();

    // USB CDC0 acquires TX
    testRadioManager->getLocalCATHandler().parseMessage("TX0;");

    // Check that TX is owned by USB CDC0
    TEST_ASSERT_TRUE(testRadioManager->getState().transmitOwnership.isTransmitting());
    TEST_ASSERT_TRUE(testRadioManager->getState().transmitOwnership.owner() == CommandSource::UsbCdc0);
}

void test_tx_ownership_second_source_blocked()
{
    initializeTestObjects();

    // Test the basic ownership concept by checking state consistency
    auto &state = testRadioManager->getState();

    // Manually test TX ownership acquisition
    const uint64_t currentTime = esp_timer_get_time();

    // First source acquires TX
    bool acquired1 = state.transmitOwnership.tryAcquire(CommandSource::UsbCdc0, currentTime);
    TEST_ASSERT_TRUE(acquired1);
    TEST_ASSERT_TRUE(state.transmitOwnership.isTransmitting());
    TEST_ASSERT_TRUE(state.transmitOwnership.owner() == CommandSource::UsbCdc0);

    // Second source tries to acquire TX - should fail
    bool acquired2 = state.transmitOwnership.tryAcquire(CommandSource::UsbCdc1, currentTime);
    TEST_ASSERT_FALSE(acquired2);
    TEST_ASSERT_TRUE(state.transmitOwnership.owner() == CommandSource::UsbCdc0);
}

void test_tx_ownership_owner_can_release()
{
    initializeTestObjects();

    // USB CDC0 acquires TX
    testRadioManager->getLocalCATHandler().parseMessage("TX0;");
    TEST_ASSERT_TRUE(testRadioManager->getState().transmitOwnership.isTransmitting());

    // Same source releases TX
    testRadioManager->getLocalCATHandler().parseMessage("RX;");

    // Check that TX is released
    TEST_ASSERT_FALSE(testRadioManager->getState().transmitOwnership.isTransmitting());
    TEST_ASSERT_FALSE(testRadioManager->getState().transmitOwnership.owner().has_value());
}

void test_tx_ownership_rx_kept_when_radio_send_fails()
{
    initializeTestObjects();

    // Swap the radio-facing mock for one whose sendMessage() always fails. In
    // CONFIG_RUN_UNIT_TESTS builds, RadioManager::sendUrgentRadioCommand sends
    // inline and propagates the serial channel's real result, so this makes it
    // report failure -- TransmitterCommandHandler::handleRX must then keep TX
    // ownership rather than releasing it and reporting RX handled.
    delete mockRadioSerial;
    mockRadioSerial = new ErrorMockSerialHandler();
    testRadioManager.reset();
    testRadioManager = std::make_unique<RadioManager>(static_cast<ISerialChannel &>(*mockRadioSerial),
                                                      static_cast<ISerialChannel &>(*mockUsbSerial));
    TEST_ASSERT_EQUAL(ESP_OK, testRadioManager->startTasks());
    mockUsbSerial->sentMessages.clear();

    // USB CDC0 acquires TX (acquisition does not depend on the radio write succeeding)
    testRadioManager->getLocalCATHandler().parseMessage("TX0;");
    TEST_ASSERT_TRUE(testRadioManager->getState().transmitOwnership.isTransmitting());
    TEST_ASSERT_TRUE(testRadioManager->getState().transmitOwnership.owner() == CommandSource::UsbCdc0);

    mockUsbSerial->sentMessages.clear();

    // Same source tries to release TX, but delivering "RX;" to the radio fails
    testRadioManager->getLocalCATHandler().parseMessage("RX;");

    TEST_ASSERT_TRUE_MESSAGE(testRadioManager->getState().transmitOwnership.isTransmitting(),
                             "isTx must remain true when RX could not be delivered to the radio");
    TEST_ASSERT_TRUE_MESSAGE(testRadioManager->getState().transmitOwnership.owner() == CommandSource::UsbCdc0,
                             "TX ownership must be retained when RX delivery to the radio fails");

    // The dispatcher replies "?;" to a local source when its handler returns false
    const auto &messages = mockUsbSerial->sentMessages;
    const auto it = std::find(messages.begin(), messages.end(), std::string{"?;"});
    TEST_ASSERT_TRUE_MESSAGE(it != messages.end(), "Expected ?; reply when RX could not reach the radio");
}

void test_tx_ownership_non_owner_cannot_release()
{
    initializeTestObjects();

    // Test the basic ownership release concept
    auto &state = testRadioManager->getState();
    const uint64_t currentTime = esp_timer_get_time();

    // First source acquires TX
    bool acquired = state.transmitOwnership.tryAcquire(CommandSource::UsbCdc0, currentTime);
    TEST_ASSERT_TRUE(acquired);
    TEST_ASSERT_TRUE(state.transmitOwnership.isTransmitting());
    TEST_ASSERT_TRUE(state.transmitOwnership.owner() == CommandSource::UsbCdc0);

    // Different source tries to release TX - should fail
    bool released = state.transmitOwnership.release(CommandSource::UsbCdc1);
    TEST_ASSERT_FALSE(released);
    TEST_ASSERT_TRUE(state.transmitOwnership.isTransmitting());
    TEST_ASSERT_TRUE(state.transmitOwnership.owner() == CommandSource::UsbCdc0);
}

void test_tx_ownership_timeout_releases()
{
    initializeTestObjects();

    // Test timeout functionality
    auto &state = testRadioManager->getState();
    const uint64_t currentTime = esp_timer_get_time();

    // Acquire TX
    bool acquired = state.transmitOwnership.tryAcquire(CommandSource::UsbCdc0, currentTime);
    TEST_ASSERT_TRUE(acquired);
    TEST_ASSERT_TRUE(state.transmitOwnership.isTransmitting());

    // Simulate timeout by manually calling force release
    bool forceReleased = state.transmitOwnership.forceRelease();
    TEST_ASSERT_TRUE(forceReleased);

    // Check that TX is released
    TEST_ASSERT_FALSE(state.transmitOwnership.isTransmitting());
    TEST_ASSERT_FALSE(state.transmitOwnership.owner().has_value());
}

void test_tx_activation_time_preserved_on_reacquire()
{
    // A same-owner re-acquire while TX is already active (e.g. the
    // txTimeoutTask's periodic "IF;" poll confirming the existing owner is
    // still transmitting) must NOT reset the activation time, otherwise the
    // TX time limit watchdog never fires because it keeps getting reset.
    initializeTestObjects();

    auto &state = testRadioManager->getState();

    // Acquire TX as UsbCdc0 at t=1000
    bool acquired = state.transmitOwnership.tryAcquire(CommandSource::UsbCdc0, 1000);
    TEST_ASSERT_TRUE(acquired);
    TEST_ASSERT_EQUAL(1000, static_cast<int>(state.transmitOwnership.snapshot().sinceUs));

    // Same owner "re-acquires" (e.g. watchdog poll confirming TX still active)
    // at a much later time - activation time must be preserved.
    bool reacquired = state.transmitOwnership.tryAcquire(CommandSource::UsbCdc0, 5000);
    TEST_ASSERT_TRUE(reacquired);
    TEST_ASSERT_EQUAL_MESSAGE(1000, static_cast<int>(state.transmitOwnership.snapshot().sinceUs),
                              "activation time must be preserved on same-owner reacquire");

    // Release and re-acquire fresh - activation time should now update.
    bool released = state.transmitOwnership.release(CommandSource::UsbCdc0);
    TEST_ASSERT_TRUE(released);

    bool reacquiredAfterRelease = state.transmitOwnership.tryAcquire(CommandSource::UsbCdc0, 9000);
    TEST_ASSERT_TRUE(reacquiredAfterRelease);
    TEST_ASSERT_EQUAL_MESSAGE(9000, static_cast<int>(state.transmitOwnership.snapshot().sinceUs),
                              "activation time must update on fresh acquire after release");
}

void test_tx_ownership_radio_authority()
{
    initializeTestObjects();

    // Test that radio (Remote source) can override any ownership
    auto &state = testRadioManager->getState();
    const uint64_t currentTime = esp_timer_get_time();

    // USB CDC0 acquires TX
    bool acquired = state.transmitOwnership.tryAcquire(CommandSource::UsbCdc0, currentTime);
    TEST_ASSERT_TRUE(acquired);
    TEST_ASSERT_TRUE(state.transmitOwnership.isTransmitting());
    TEST_ASSERT_TRUE(state.transmitOwnership.owner() == CommandSource::UsbCdc0);

    // Radio force releases (simulating radio RX command)
    bool forceReleased = state.transmitOwnership.forceRelease();
    TEST_ASSERT_TRUE(forceReleased);

    // Radio should have released TX ownership
    TEST_ASSERT_FALSE(state.transmitOwnership.isTransmitting());
    TEST_ASSERT_FALSE(state.transmitOwnership.owner().has_value());
}

void test_tx_ownership_radio_tx_answer()
{
    initializeTestObjects();

    // Test that radio can take ownership from any current owner
    auto &state = testRadioManager->getState();
    const uint64_t currentTime = esp_timer_get_time();

    // USB CDC0 acquires TX
    bool acquired = state.transmitOwnership.tryAcquire(CommandSource::UsbCdc0, currentTime);
    TEST_ASSERT_TRUE(acquired);
    TEST_ASSERT_TRUE(state.transmitOwnership.isTransmitting());
    TEST_ASSERT_TRUE(state.transmitOwnership.owner() == CommandSource::UsbCdc0);

    // Radio takes ownership (simulating radio TX answer forcing ownership)
    state.transmitOwnership.forceRelease();
    bool radioAcquired = state.transmitOwnership.tryAcquire(CommandSource::Remote, currentTime);
    TEST_ASSERT_TRUE(radioAcquired);

    // Radio should have ownership
    TEST_ASSERT_TRUE(state.transmitOwnership.isTransmitting());
    TEST_ASSERT_TRUE(state.transmitOwnership.owner() == CommandSource::Remote);
}

void test_tx_ownership_panel_can_always_force_rx()
{
    initializeTestObjects();

    // Test that Panel (physical buttons) can always force RX regardless of ownership
    auto &state = testRadioManager->getState();
    const uint64_t currentTime = esp_timer_get_time();

    // USB CDC0 acquires TX
    bool acquired = state.transmitOwnership.tryAcquire(CommandSource::UsbCdc0, currentTime);
    TEST_ASSERT_TRUE(acquired);
    TEST_ASSERT_TRUE(state.transmitOwnership.isTransmitting());
    TEST_ASSERT_TRUE(state.transmitOwnership.owner() == CommandSource::UsbCdc0);

    // Panel (physical MOX button) forces RX
    bool panelForced = state.transmitOwnership.forceRelease();
    TEST_ASSERT_TRUE(panelForced);

    // TX should be released
    TEST_ASSERT_FALSE(state.transmitOwnership.isTransmitting());
    TEST_ASSERT_FALSE(state.transmitOwnership.owner().has_value());
}

// =============================================================================
// Stuck TX Recovery Tests - Tests for orphaned TX state detection and recovery
// =============================================================================

void test_stuck_tx_unsolicited_if_sets_activation_time()
{
    // An unsolicited IF TX response gives Remote ownership with an activation time,
    // so the timeout watchdog can detect a stuck TX
    initializeTestObjects();

    auto &state = testRadioManager->getState();
    state.transmitOwnership.forceRelease();

    // Build an IF response indicating TX (P8=1) - simulating unsolicited AI mode response
    // IF response format: IF + P1(freq 11) + P2(5 spaces) + P3(offset 5) + P4(RIT) + P5(XIT) +
    //                     P6(mem hundreds) + P7(mem tens/ones 2) + P8(TX) + P9(mode) + P10(VFO) +
    //                     P11(scan) + P12(split) + P13(tone) + P14(tone freq 2) + P15(const) + ;
    std::string ifTxUnsolicited = "IF00007100000"; // P1: frequency
    ifTxUnsolicited += "     ";                    // P2: 5 spaces
    ifTxUnsolicited += " 0000";                    // P3: offset
    ifTxUnsolicited += "0";                        // P4: RIT off
    ifTxUnsolicited += "0";                        // P5: XIT off
    ifTxUnsolicited += "0";                        // P6: memory hundreds
    ifTxUnsolicited += "00";                       // P7: memory channel
    ifTxUnsolicited += "1";                        // P8: TX state = 1 (transmitting)
    ifTxUnsolicited += "2";                        // P9: mode (USB)
    ifTxUnsolicited += "0";                        // P10: VFO A
    ifTxUnsolicited += "0";                        // P11: scan off
    ifTxUnsolicited += "0";                        // P12: split off
    ifTxUnsolicited += "0";                        // P13: tone off
    ifTxUnsolicited += "00";                       // P14: tone freq
    ifTxUnsolicited += "0";                        // P15: constant
    ifTxUnsolicited += ";";

    // Process unsolicited IF response (no prior IF query recorded)
    // This simulates AI mode auto-broadcast
    testRadioManager->getRemoteCATHandler().parseMessage(ifTxUnsolicited);

    // Verify TX state is set
    const auto tx = state.transmitOwnership.snapshot();
    TEST_ASSERT_TRUE_MESSAGE(tx.transmitting, "TX should be active after IF TX response");
    TEST_ASSERT_TRUE_MESSAGE(tx.owner == CommandSource::Remote, "radio-reported TX should be owned by Remote");
    TEST_ASSERT_TRUE_MESSAGE(tx.sinceUs > 0, "activation time must be set for timeout watchdog to work");
}

void test_stuck_tx_radio_owned_tx_cleared_by_if_rx()
{
    // TX the radio reported on its own (owned by Remote) is cleared when IF reports RX
    initializeTestObjects();

    auto &state = testRadioManager->getState();
    state.transmitOwnership.forceRelease();
    state.transmitOwnership.onRadioReportedTx(esp_timer_get_time());

    TEST_ASSERT_TRUE(state.transmitOwnership.isTransmitting());
    TEST_ASSERT_TRUE(state.transmitOwnership.owner() == CommandSource::Remote);

    // Record an IF query to simulate polling during TX
    const uint64_t nowUs = esp_timer_get_time();
    state.queryTracker.recordQuery("IF", nowUs);

    // Build IF response indicating RX (P8=0)
    std::string ifRx = "IF00007100000"; // P1: frequency
    ifRx += "     ";                    // P2: 5 spaces
    ifRx += " 0000";                    // P3: offset
    ifRx += "0";                        // P4: RIT off
    ifRx += "0";                        // P5: XIT off
    ifRx += "0";                        // P6: memory hundreds
    ifRx += "00";                       // P7: memory channel
    ifRx += "0";                        // P8: TX state = 0 (receiving)
    ifRx += "2";                        // P9: mode (USB)
    ifRx += "0";                        // P10: VFO A
    ifRx += "0";                        // P11: scan off
    ifRx += "0";                        // P12: split off
    ifRx += "0";                        // P13: tone off
    ifRx += "00";                       // P14: tone freq
    ifRx += "0";                        // P15: constant
    ifRx += ";";

    mockUsbSerial->clearSentMessages();

    // Process IF RX response from radio
    testRadioManager->getRemoteCATHandler().parseMessage(ifRx);

    // Verify TX state is cleared
    const auto tx = state.transmitOwnership.snapshot();
    TEST_ASSERT_FALSE_MESSAGE(tx.transmitting, "TX should be cleared after IF RX response");
    TEST_ASSERT_FALSE_MESSAGE(tx.owner.has_value(), "TX owner should be cleared after IF RX response");
    TEST_ASSERT_EQUAL_MESSAGE(0, static_cast<int>(tx.sinceUs), "activation time should be reset when TX is cleared");

    // Verify RX; broadcast was sent
    const auto &messages = mockUsbSerial->sentMessages;
    const auto it = std::find(messages.begin(), messages.end(), std::string{"RX;"});
    TEST_ASSERT_TRUE_MESSAGE(it != messages.end(), "RX; should be broadcast when radio-owned TX is cleared");
}

void test_stuck_tx_local_owner_cleared_by_radio_rx()
{
    // Test that even when a local source owns TX, radio RX IF response clears state
    // This tests the "radio is authoritative" behavior
    initializeTestObjects();

    auto &state = testRadioManager->getState();
    const uint64_t currentTime = esp_timer_get_time();

    // USB CDC0 acquires TX (simulating local PTT)
    bool acquired = state.transmitOwnership.tryAcquire(CommandSource::UsbCdc0, currentTime);
    TEST_ASSERT_TRUE(acquired);
    TEST_ASSERT_TRUE(state.transmitOwnership.isTransmitting());
    TEST_ASSERT_TRUE(state.transmitOwnership.owner() == CommandSource::UsbCdc0);

    // Record an IF query (simulating periodic TX poll)
    state.queryTracker.recordQuery("IF", currentTime);

    // Build IF response indicating RX (radio has returned to receive)
    std::string ifRx = "IF00007100000";
    ifRx += "     ";
    ifRx += " 0000";
    ifRx += "0";
    ifRx += "0";
    ifRx += "0";
    ifRx += "00";
    ifRx += "0"; // P8: TX state = 0 (receiving)
    ifRx += "2";
    ifRx += "0";
    ifRx += "0";
    ifRx += "0";
    ifRx += "0";
    ifRx += "00";
    ifRx += "0";
    ifRx += ";";

    mockUsbSerial->clearSentMessages();

    // Process IF RX response from radio
    testRadioManager->getRemoteCATHandler().parseMessage(ifRx);

    // Radio says RX, so our state should reflect that
    TEST_ASSERT_FALSE_MESSAGE(state.transmitOwnership.isTransmitting(),
                              "isTx should be false - radio is authoritative on TX/RX state");
}

void test_stuck_tx_timeout_check_works_with_activation_time()
{
    // isTimedOut() is true once the default limit has passed since activation
    initializeTestObjects();

    auto &state = testRadioManager->getState();
    state.transmitOwnership.forceRelease();

    // Simulate TX started long ago (beyond timeout)
    const uint64_t oldTime = 1000000ULL;                                     // 1 second in the past
    const uint64_t currentTime = oldTime + DEFAULT_TX_LIMIT_US + 1000000ULL; // Beyond timeout

    TEST_ASSERT_TRUE(state.transmitOwnership.tryAcquire(CommandSource::UsbCdc0, oldTime));

    // Verify timeout is detected
    TEST_ASSERT_TRUE_MESSAGE(state.transmitOwnership.isTimedOut(currentTime),
                             "isTimedOut should return true past the limit");

    // Verify timeout is NOT detected when within timeout
    const uint64_t recentTime = oldTime + 1000000ULL; // 1 second after start
    const bool timedOutWithinLimit = state.transmitOwnership.isTimedOut(recentTime);
    state.transmitOwnership.forceRelease();
    TEST_ASSERT_FALSE_MESSAGE(timedOutWithinLimit, "isTimedOut should return false within the limit");
}

void test_stuck_tx_timeout_ignores_clock_before_activation()
{
    // A caller may sample the clock before another task acquires TX. That reading is
    // older than the activation and must not wrap into a huge elapsed time.
    initializeTestObjects();

    auto &state = testRadioManager->getState();
    state.transmitOwnership.forceRelease();

    const uint64_t activationTime = DEFAULT_TX_LIMIT_US * 2;
    TEST_ASSERT_TRUE(state.transmitOwnership.tryAcquire(CommandSource::UsbCdc0, activationTime));

    const bool timedOutBeforeActivation = state.transmitOwnership.isTimedOut(activationTime - 1);
    const bool timedOutAfterLimit = state.transmitOwnership.isTimedOut(activationTime + DEFAULT_TX_LIMIT_US + 1);
    state.transmitOwnership.forceRelease();

    TEST_ASSERT_FALSE_MESSAGE(timedOutBeforeActivation, "clock reading older than activation must not time out");
    TEST_ASSERT_TRUE_MESSAGE(timedOutAfterLimit, "isTimedOut should fire once the limit has passed");
}

void test_panel_tx_can_override_remote_ownership()
{
    // Test that Panel (physical MOX button) can force TX even when Remote owns TX
    // This simulates the "stuck in transmit" recovery scenario
    initializeTestObjects();

    auto &state = testRadioManager->getState();
    const uint64_t currentTime = esp_timer_get_time();

    // Remote (radio) acquires TX - simulating radio reporting TX via IF
    bool acquired = state.transmitOwnership.tryAcquire(CommandSource::Remote, currentTime);
    TEST_ASSERT_TRUE(acquired);
    TEST_ASSERT_TRUE(state.transmitOwnership.isTransmitting());
    TEST_ASSERT_TRUE(state.transmitOwnership.owner() == CommandSource::Remote);

    // Clear sent messages to track what happens next
    mockRadioSerial->clearSentMessages();

    // Panel sends TX0; via Panel CAT handler - this should force-acquire TX from Remote
    testRadioManager->getPanelCATHandler().parseMessage("TX0;");

    // Panel should now own TX
    TEST_ASSERT_TRUE_MESSAGE(state.transmitOwnership.isTransmitting(), "isTx should still be true after Panel TX");
    TEST_ASSERT_TRUE_MESSAGE(state.transmitOwnership.owner() == CommandSource::Panel,
                             "Panel should have taken TX ownership from Remote");

    // TX0; should have been sent to radio
    const auto &messages = mockRadioSerial->sentMessages;
    const auto it = std::find(messages.begin(), messages.end(), std::string{"TX0;"});
    TEST_ASSERT_TRUE_MESSAGE(it != messages.end(), "TX0; should be sent to radio");
}

void test_if_rx_clears_local_owner_tx_state()
{
    // Test that IF RX response clears TX state even when a local source owns TX
    // This ensures radio is authoritative over local software state
    initializeTestObjects();

    auto &state = testRadioManager->getState();
    const uint64_t currentTime = esp_timer_get_time();

    // USB CDC0 acquires TX (simulating software PTT)
    bool acquired = state.transmitOwnership.tryAcquire(CommandSource::UsbCdc0, currentTime);
    TEST_ASSERT_TRUE(acquired);
    TEST_ASSERT_TRUE(state.transmitOwnership.isTransmitting());
    TEST_ASSERT_TRUE(state.transmitOwnership.owner() == CommandSource::UsbCdc0);

    // Record an IF query (simulating periodic TX poll)
    state.queryTracker.recordQuery("IF", currentTime);

    // Build IF response indicating RX (radio has stopped transmitting)
    std::string ifRx = "IF00007100000";
    ifRx += "     ";
    ifRx += " 0000";
    ifRx += "0";
    ifRx += "0";
    ifRx += "0";
    ifRx += "00";
    ifRx += "0"; // P8: TX state = 0 (receiving)
    ifRx += "2";
    ifRx += "0";
    ifRx += "0";
    ifRx += "0";
    ifRx += "0";
    ifRx += "00";
    ifRx += "0";
    ifRx += ";";

    mockUsbSerial->clearSentMessages();

    // Process IF RX response from radio
    testRadioManager->getRemoteCATHandler().parseMessage(ifRx);

    // Radio says RX, so TX state should be cleared completely
    TEST_ASSERT_FALSE_MESSAGE(state.transmitOwnership.isTransmitting(),
                              "isTx should be false - radio is authoritative");
    TEST_ASSERT_FALSE_MESSAGE(state.transmitOwnership.owner().has_value(),
                              "TX should have no owner after radio reports RX");

    // RX; should be broadcast to interfaces
    const auto &messages = mockUsbSerial->sentMessages;
    const auto it = std::find(messages.begin(), messages.end(), std::string{"RX;"});
    TEST_ASSERT_TRUE_MESSAGE(it != messages.end(), "RX; should be broadcast when radio reports RX");
}

void test_if_tx_answer_does_not_steal_local_owner()
{
    // Regression test for the txTimeoutTask watchdog stealing ownership: the
    // watchdog polls "IF;" every 500ms while isTx is set, so a TX answer from
    // the radio is *always* solicited while TX is in progress. "Solicited"
    // therefore must not be treated as a reason to (re)assign ownership -
    // otherwise the watchdog's own poll steals ownership away from the real
    // owner every 500ms and resets the activation time, so the time limit never
    // elapses.
    initializeTestObjects();

    auto &state = testRadioManager->getState();

    // UsbCdc0 keys TX locally (e.g. software PTT)
    testRadioManager->getLocalCATHandler().parseMessage("TX0;");
    TEST_ASSERT_TRUE(state.transmitOwnership.isTransmitting());
    TEST_ASSERT_TRUE(state.transmitOwnership.owner() == CommandSource::UsbCdc0);

    const int activationTimeAfterAcquire = static_cast<int>(state.transmitOwnership.snapshot().sinceUs);

    // Simulate the txTimeoutTask watchdog recording its periodic "IF;" poll.
    const uint64_t nowUs = esp_timer_get_time();
    state.queryTracker.recordQuery("IF", nowUs);

    // Radio answers the poll confirming TX (P8=1) - this is a *solicited*
    // answer, exactly like the watchdog's poll response.
    std::string ifTxAnswer = "IF00007100000"; // P1: frequency
    ifTxAnswer += "     ";                    // P2: 5 spaces
    ifTxAnswer += " 0000";                    // P3: offset
    ifTxAnswer += "0";                        // P4: RIT off
    ifTxAnswer += "0";                        // P5: XIT off
    ifTxAnswer += "0";                        // P6: memory hundreds
    ifTxAnswer += "00";                       // P7: memory channel
    ifTxAnswer += "1";                        // P8: TX state = 1 (transmitting)
    ifTxAnswer += "2";                        // P9: mode (USB)
    ifTxAnswer += "0";                        // P10: VFO A
    ifTxAnswer += "0";                        // P11: scan off
    ifTxAnswer += "0";                        // P12: split off
    ifTxAnswer += "0";                        // P13: tone off
    ifTxAnswer += "00";                       // P14: tone freq
    ifTxAnswer += "0";                        // P15: constant
    ifTxAnswer += ";";

    testRadioManager->getRemoteCATHandler().parseMessage(ifTxAnswer);

    TEST_ASSERT_TRUE_MESSAGE(state.transmitOwnership.isTransmitting(), "isTx should remain true");
    TEST_ASSERT_TRUE_MESSAGE(state.transmitOwnership.owner() == CommandSource::UsbCdc0,
                             "Solicited IF TX answer must not steal ownership from the local owner");
    TEST_ASSERT_EQUAL_MESSAGE(activationTimeAfterAcquire, static_cast<int>(state.transmitOwnership.snapshot().sinceUs),
                              "activation time must not be reset by the watchdog's own solicited IF poll");
}

// =============================================================================
// Duplicate Response Prevention Tests
// =============================================================================

void test_stale_cache_no_duplicate_response()
{
    initializeTestObjects();

    if (!testRadioManager) {
        TEST_IGNORE_MESSAGE("RadioManager construction failed");
        return;
    }

    auto &state = testRadioManager->getState();

    // Step 1: Prime the IF cache with an initial radio response
    const std::string initialIfResponse = "IF00014150000      000000002020000000;";
    testRadioManager->getRemoteCATHandler().parseMessage(initialIfResponse);

    // Verify cache was populated
    const uint64_t cacheTime1 = state.commandCache.get("IF");
    TEST_ASSERT_NOT_EQUAL_MESSAGE(0, cacheTime1, "IF cache should be populated");

    // Clear sent messages before the test
    mockUsbSerial->clearSentMessages();
    mockRadioSerial->clearSentMessages();

    // Step 2: Wait for cache to become stale (but still exist)
    // StatusInfoCommandHandler uses 1.5s TTL for IF
    vTaskDelay(pdMS_TO_TICKS(1600)); // Wait 1.6 seconds

    // Step 3: Send IF query from UsbCdc0 (simulating TCP client)
    // This should:
    // - Serve stale cached response immediately
    // - Refresh cache by querying radio
    // - NOT record query origin (to prevent duplicate when radio responds)
    testRadioManager->getLocalCATHandler().parseMessage("IF;");

    // Step 4: Verify exactly ONE response was sent to USB (the cached one)
    const auto &usbMessages1 = mockUsbSerial->sentMessages;
    size_t ifResponseCount = 0;
    for (const auto &msg : usbMessages1) {
        if (msg.substr(0, 2) == "IF") {
            ifResponseCount++;
        }
    }
    TEST_ASSERT_EQUAL_MESSAGE(1, ifResponseCount, "Should send exactly 1 IF response (cached) to USB, not duplicate");

    // Step 5: Verify radio query was sent to refresh cache
    const auto &radioMessages = mockRadioSerial->sentMessages;
    bool radioQuerySent = false;
    for (const auto &msg : radioMessages) {
        if (msg == "IF;") {
            radioQuerySent = true;
            break;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(radioQuerySent, "Should send IF; query to radio to refresh cache");

    // Clear USB messages before radio response
    mockUsbSerial->clearSentMessages();

    // Step 6: Simulate radio responding with updated data
    const std::string radioResponse = "IF00014160000      000000002020000000;";
    testRadioManager->getRemoteCATHandler().parseMessage(radioResponse);

    // Step 7: Verify radio response was NOT sent back to USB (no duplicate)
    const auto &usbMessages2 = mockUsbSerial->sentMessages;
    size_t duplicateCount = 0;
    for (const auto &msg : usbMessages2) {
        if (msg.substr(0, 2) == "IF") {
            duplicateCount++;
        }
    }
    TEST_ASSERT_EQUAL_MESSAGE(0, duplicateCount,
                              "Radio response should NOT be routed back to USB (would be duplicate)");

    // Step 8: Verify cache was updated with new radio data
    const uint64_t cacheTime2 = state.commandCache.get("IF");
    TEST_ASSERT_GREATER_THAN_MESSAGE(cacheTime1, cacheTime2, "Cache should be updated with new radio response");
}

void run_audit_ws_c2_tests();    // Audit 2026-12-13 WS-C2 section at end of file
void run_audit_ws_c1_tests();    // Audit 2026-12-13 WS-C1 section at end of file
void run_w2_p2_spec_set_tests(); // Wave 2 W2-P2 section at end of file

extern "C" void run_consolidated_command_handlers_tests()
{
    // FrequencyVfoCommandHandler tests
    RUN_TEST(test_frequency_vfo_handler_fa_command);

    RUN_TEST(test_frequency_vfo_handler_ch_command);
    RUN_TEST(test_frequency_vfo_handler_vv_command);
    RUN_TEST(test_frequency_up_zero_step_no_change);
    RUN_TEST(test_frequency_up_multi_step_updates_state);
    RUN_TEST(test_frequency_dn_multi_step_updates_state);
    RUN_TEST(test_frequency_fr_local_set_does_not_trigger_if_query);
    RUN_TEST(test_frequency_fr_remote_answer_triggers_single_if_query);
    RUN_TEST(test_frequency_ft_local_set_does_not_trigger_if_query);
    RUN_TEST(test_frequency_ft_remote_answer_triggers_if_query_once);
    RUN_TEST(test_frequency_fb_usb_query_uses_cache_when_fresh);
    RUN_TEST(test_frequency_fb_usb_query_forwards_when_cache_stale);

    // ModeCommandHandler tests
    RUN_TEST(test_mode_handler_md_command);
    RUN_TEST(test_mode_handler_bu_command);

    // GainLevelCommandHandler tests
    RUN_TEST(test_gain_level_handler_ag_command);

    // Non-throwing numeric parsing regression tests (no CXX exceptions on target)
    RUN_TEST(test_pl_set_rejects_non_numeric);
    RUN_TEST(test_pl_set_rejects_out_of_range);
    RUN_TEST(test_pl_answer_updates_levels_and_forwards_full_frame);
    RUN_TEST(test_pr_query_reflects_state);
    RUN_TEST(test_as_set_rejects_non_numeric_channel);
    RUN_TEST(test_sm_answer_rejects_non_numeric_value);

    // StatusInfoCommandHandler tests
    RUN_TEST(test_status_info_if_response_tracks_active_vfo);
    RUN_TEST(test_status_info_remote_if_rx_broadcasts_release);
    RUN_TEST(test_status_info_xi_returns_tx_frequency_in_split_mode);
    RUN_TEST(test_status_info_xi_returns_rx_frequency_in_simplex_mode);
    RUN_TEST(test_status_info_xi_answer_updates_tx_vfo_b_frequency);
    RUN_TEST(test_status_info_xi_answer_updates_tx_vfo_a_frequency);
    RUN_TEST(test_status_info_xi_answer_with_wrong_width_is_dropped);
    RUN_TEST(test_status_info_if_answer_updates_split_vfo_targets);
    RUN_TEST(test_status_info_if_resend_guard_prevents_spam);

    // ReceiverProcessingCommandHandler tests
    RUN_TEST(test_receiver_processing_handler_pa_command);
    RUN_TEST(test_receiver_processing_handler_nr_command);

    // MemoryCommandHandler tests
    RUN_TEST(test_memory_handler_sv_command);
    RUN_TEST(test_memory_handler_mc_command);

    // CwCommandHandler tests
    RUN_TEST(test_cw_handler_ks_command);

    // ScanCommandHandler tests
    RUN_TEST(test_scan_handler_sc_command);

    // ToneSquelchCommandHandler tests
    RUN_TEST(test_tone_squelch_handler_sq_command);

    // MenuConfigCommandHandler tests
    RUN_TEST(test_menu_config_handler_ex_command);
    RUN_TEST(test_ex_menu_snapshot_matches_state);

    // Integration tests
    RUN_TEST(test_command_routing_priorities);
    RUN_TEST(test_consolidated_handler_coverage);

    // TX Ownership tests
    RUN_TEST(test_tx_ownership_single_source_acquire);
    RUN_TEST(test_tx_ownership_second_source_blocked);
    RUN_TEST(test_tx_ownership_owner_can_release);
    RUN_TEST(test_tx_ownership_rx_kept_when_radio_send_fails);
    RUN_TEST(test_tx_ownership_non_owner_cannot_release);
    RUN_TEST(test_tx_ownership_timeout_releases);
    RUN_TEST(test_tx_activation_time_preserved_on_reacquire);
    RUN_TEST(test_tx_ownership_radio_authority);
    RUN_TEST(test_tx_ownership_radio_tx_answer);
    RUN_TEST(test_tx_ownership_panel_can_always_force_rx);

    // Stuck TX Recovery tests
    RUN_TEST(test_stuck_tx_unsolicited_if_sets_activation_time);
    RUN_TEST(test_stuck_tx_radio_owned_tx_cleared_by_if_rx);
    RUN_TEST(test_stuck_tx_local_owner_cleared_by_radio_rx);
    RUN_TEST(test_stuck_tx_timeout_check_works_with_activation_time);
    RUN_TEST(test_stuck_tx_timeout_ignores_clock_before_activation);
    RUN_TEST(test_panel_tx_can_override_remote_ownership);
    RUN_TEST(test_if_rx_clears_local_owner_tx_state);
    RUN_TEST(test_if_tx_answer_does_not_steal_local_owner);

    // Duplicate Response Prevention tests
    RUN_TEST(test_stale_cache_no_duplicate_response);

    // Audit 2026-12-13 WS-C2: handler correctness
    run_audit_ws_c2_tests();

    // Audit 2026-12-13 WS-C1: parser classification and spec shape
    run_audit_ws_c1_tests();

    // Wave 2 W2-P2: sets validated against the spec and rebuilt
    run_w2_p2_spec_set_tests();
}

// ---- Audit 2026-12-13 WS-C2 ----
// Handler correctness: FA/FB validation + pending, RU/RD step semantics, DA/SP,
// IF/XI field widths, and no fabricated replies before the radio state is known.
// Commands are built directly so these tests do not depend on CatParser shapes.

#include "ModeCommandHandler.h"
#include "ReceiverProcessingCommandHandler.h"

namespace {

RadioCommand c2Command(const std::string_view frame, const CommandType type, const CommandSource source)
{
    RadioCommand cmd(frame.substr(0, 2), type, source, frame);
    if (const std::string_view params = frame.substr(2, frame.size() - 3); !params.empty()) {
        cmd.addParam(params);
    }
    return cmd;
}

bool c2Sent(const MockSerialHandler &serial, const std::string_view frame)
{
    return std::find(serial.sentMessages.begin(), serial.sentMessages.end(), std::string(frame)) !=
           serial.sentMessages.end();
}

bool c2SentPrefix(const MockSerialHandler &serial, const std::string_view prefix)
{
    return std::any_of(serial.sentMessages.begin(), serial.sentMessages.end(),
                       [prefix](const std::string &msg) { return msg.starts_with(prefix); });
}

} // namespace

void test_c2_fa_set_rejects_partial_frequency()
{
    initializeTestObjects();
    FrequencyVfoCommandHandler handler;
    testRadioManager->updateVfoAFrequency(7'000'000ULL);
    mockRadioSerial->clearSentMessages();

    const bool handled = handler.handleCommand(c2Command("FA0001415000;", CommandType::Set, CommandSource::UsbCdc0),
                                               *mockRadioSerial, *mockUsbSerial, *testRadioManager);

    TEST_ASSERT_FALSE(handled);
    TEST_ASSERT_FALSE(c2SentPrefix(*mockRadioSerial, "FA"));
    TEST_ASSERT_EQUAL_UINT32(7'000'000UL, static_cast<uint32_t>(testRadioManager->getVfoAFrequency()));
}

void test_c2_fa_set_rejects_out_of_range_frequency()
{
    initializeTestObjects();
    FrequencyVfoCommandHandler handler;
    mockRadioSerial->clearSentMessages();

    const bool handled = handler.handleCommand(c2Command("FA00070000000;", CommandType::Set, CommandSource::UsbCdc0),
                                               *mockRadioSerial, *mockUsbSerial, *testRadioManager);

    TEST_ASSERT_FALSE(handled);
    TEST_ASSERT_FALSE(c2SentPrefix(*mockRadioSerial, "FA"));
}

void test_c2_fb_set_rejects_non_digit_frequency()
{
    initializeTestObjects();
    FrequencyVfoCommandHandler handler;
    mockRadioSerial->clearSentMessages();

    const bool handled = handler.handleCommand(c2Command("FB0001407400x;", CommandType::Set, CommandSource::Tcp0),
                                               *mockRadioSerial, *mockUsbSerial, *testRadioManager);

    TEST_ASSERT_FALSE(handled);
    TEST_ASSERT_FALSE(c2SentPrefix(*mockRadioSerial, "FB"));
}

// While the VFO knob turns, an FA set from any AI2 client is its own echo of a broadcast
// and is dropped; TCP clients were missing from that check. An AI0 client's set goes through.
void test_fa_set_from_ai2_tcp_client_suppressed_while_knob_turns()
{
    initializeTestObjects();
    FrequencyVfoCommandHandler handler;
    auto &state = testRadioManager->getState();
    testRadioManager->updateVfoAFrequency(7'000'000ULL);
    state.panelActivity.vfoKnobActive.store(true);

    state.catPorts[CatPort::Tcp0].aiMode.store(AiMode::On);
    mockRadioSerial->clearSentMessages();
    const bool ai2Handled = handler.handleCommand(c2Command("FA00014074000;", CommandType::Set, CommandSource::Tcp0),
                                                  *mockRadioSerial, *mockUsbSerial, *testRadioManager);
    const bool ai2Sent = c2SentPrefix(*mockRadioSerial, "FA");
    const auto ai2Freq = static_cast<uint32_t>(testRadioManager->getVfoAFrequency());

    state.catPorts[CatPort::Tcp0].aiMode.store(AiMode::Off);
    mockRadioSerial->clearSentMessages();
    const bool ai0Handled = handler.handleCommand(c2Command("FA00014074000;", CommandType::Set, CommandSource::Tcp0),
                                                  *mockRadioSerial, *mockUsbSerial, *testRadioManager);
    const bool ai0Sent = c2Sent(*mockRadioSerial, "FA00014074000;");

    state.panelActivity.vfoKnobActive.store(false);
    testRadioManager->releasePrimaryControl(CommandSource::Tcp0);

    TEST_ASSERT_TRUE(ai2Handled);
    TEST_ASSERT_FALSE_MESSAGE(ai2Sent, "AI2 TCP client's FA set must be dropped while the knob turns");
    TEST_ASSERT_EQUAL_UINT32(7'000'000UL, ai2Freq);
    TEST_ASSERT_TRUE(ai0Handled);
    TEST_ASSERT_TRUE_MESSAGE(ai0Sent, "AI0 TCP client's FA set must reach the radio");
}

void test_c2_fa_client_set_is_pending_until_radio_confirms()
{
    initializeTestObjects();
    FrequencyVfoCommandHandler handler;
    auto &state = testRadioManager->getState();
    testRadioManager->updateVfoAFrequency(7'000'000ULL);
    mockRadioSerial->clearSentMessages();

    TEST_ASSERT_TRUE(handler.handleCommand(c2Command("FA00014074000;", CommandType::Set, CommandSource::UsbCdc0),
                                           *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_TRUE(c2Sent(*mockRadioSerial, "FA00014074000;"));
    TEST_ASSERT_EQUAL_UINT32(14'074'000UL, static_cast<uint32_t>(testRadioManager->getVfoAFrequency()));
    TEST_ASSERT_TRUE(state.pendingVfoA.pending.load());

    // Unconfirmed value: served to the client, but refreshed from the radio
    mockRadioSerial->clearSentMessages();
    mockUsbSerial->clearSentMessages();
    TEST_ASSERT_TRUE(handler.handleCommand(c2Command("FA;", CommandType::Read, CommandSource::UsbCdc0),
                                           *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_TRUE(c2Sent(*mockUsbSerial, "FA00014074000;"));
    TEST_ASSERT_TRUE_MESSAGE(c2Sent(*mockRadioSerial, "FA;"), "Pending FA must be refreshed from the radio");

    // Radio echo confirms the set; the next query is served from cache alone
    TEST_ASSERT_TRUE(handler.handleCommand(c2Command("FA00014074000;", CommandType::Answer, CommandSource::Remote),
                                           *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_FALSE(state.pendingVfoA.pending.load());

    mockRadioSerial->clearSentMessages();
    TEST_ASSERT_TRUE(handler.handleCommand(c2Command("FA;", CommandType::Read, CommandSource::UsbCdc0),
                                           *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_FALSE(c2Sent(*mockRadioSerial, "FA;"));
}

void test_c2_fa_pending_ignores_stale_answer()
{
    initializeTestObjects();
    FrequencyVfoCommandHandler handler;
    testRadioManager->updateVfoAFrequency(7'000'000ULL);

    TEST_ASSERT_TRUE(handler.handleCommand(c2Command("FA00014074000;", CommandType::Set, CommandSource::UsbCdc0),
                                           *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    // An answer to a poll sent before the set must not roll the VFO back
    TEST_ASSERT_TRUE(handler.handleCommand(c2Command("FA00007000000;", CommandType::Answer, CommandSource::Remote),
                                           *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_EQUAL_UINT32(14'074'000UL, static_cast<uint32_t>(testRadioManager->getVfoAFrequency()));
}

void test_c2_ru_rd_apply_step_change()
{
    initializeTestObjects();
    FrequencyVfoCommandHandler handler;
    auto &state = testRadioManager->getState();
    state.vfo.ritOn.store(true);
    state.memory.scanStatus.store(0);
    testRadioManager->updateRitOffset(100);
    mockRadioSerial->clearSentMessages();

    TEST_ASSERT_TRUE(handler.handleCommand(c2Command("RU00050;", CommandType::Set, CommandSource::UsbCdc0),
                                           *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_EQUAL_INT(150, testRadioManager->getRitOffset());
    TEST_ASSERT_TRUE(c2Sent(*mockRadioSerial, "RU00050;"));

    TEST_ASSERT_TRUE(handler.handleCommand(c2Command("RD00200;", CommandType::Set, CommandSource::UsbCdc0),
                                           *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_EQUAL_INT(-50, testRadioManager->getRitOffset());
    TEST_ASSERT_TRUE(c2Sent(*mockRadioSerial, "RD00200;"));

    // P1 is exactly 5 digits: a shorter field is rejected, offset and radio untouched
    mockRadioSerial->clearSentMessages();
    TEST_ASSERT_FALSE(handler.handleCommand(c2Command("RU0010;", CommandType::Set, CommandSource::UsbCdc0),
                                            *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_EQUAL_INT(-50, testRadioManager->getRitOffset());
    TEST_ASSERT_FALSE(c2SentPrefix(*mockRadioSerial, "RU"));

    // Offset saturates at the spec's +-9999 Hz
    TEST_ASSERT_TRUE(handler.handleCommand(c2Command("RD99999;", CommandType::Set, CommandSource::UsbCdc0),
                                           *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_EQUAL_INT(-9999, testRadioManager->getRitOffset());
}

void test_c2_bare_ru_rd_step_reads_offset_back_from_radio()
{
    initializeTestObjects();
    FrequencyVfoCommandHandler handler;
    auto &state = testRadioManager->getState();
    state.memory.scanStatus.store(0);
    state.vfo.ritOn.store(true);
    testRadioManager->updateRitOffset(0);
    mockRadioSerial->clearSentMessages();

    // Scan OFF, RIT on: a bare RU; is one RIT step. The step size is the radio's, so the
    // resulting offset is read back with IF; rather than predicted.
    TEST_ASSERT_TRUE(handler.handleCommand(c2Command("RU;", CommandType::Read, CommandSource::UsbCdc0),
                                           *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_EQUAL_UINT32(2, mockRadioSerial->sentMessages.size());
    TEST_ASSERT_EQUAL_STRING("RU;", mockRadioSerial->sentMessages[0].c_str());
    TEST_ASSERT_EQUAL_STRING("IF;", mockRadioSerial->sentMessages[1].c_str());
    TEST_ASSERT_EQUAL_INT(0, testRadioManager->getRitOffset());

    // The IF answer (P3 = " 0010", RIT on) carries the new offset
    testRadioManager->getRemoteCATHandler().parseMessage("IF00014074000      001010000020000000;");
    TEST_ASSERT_EQUAL_INT(10, testRadioManager->getRitOffset());

    mockRadioSerial->clearSentMessages();
    TEST_ASSERT_TRUE(handler.handleCommand(c2Command("RD;", CommandType::Read, CommandSource::UsbCdc0),
                                           *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_TRUE(c2Sent(*mockRadioSerial, "RD;"));
    TEST_ASSERT_TRUE(c2Sent(*mockRadioSerial, "IF;"));

    // Scan ON: RU; reads the scan speed, so no IF read-back
    state.memory.scanStatus.store(1);
    mockRadioSerial->clearSentMessages();
    TEST_ASSERT_TRUE(handler.handleCommand(c2Command("RU;", CommandType::Read, CommandSource::UsbCdc0),
                                           *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_EQUAL_UINT32(1, mockRadioSerial->sentMessages.size());
    TEST_ASSERT_EQUAL_STRING("RU;", mockRadioSerial->sentMessages[0].c_str());
    state.memory.scanStatus.store(0);
}

void test_c2_ru_rejects_junk_and_ignores_when_rit_xit_off()
{
    initializeTestObjects();
    FrequencyVfoCommandHandler handler;
    auto &state = testRadioManager->getState();
    state.memory.scanStatus.store(0);
    state.vfo.ritOn.store(true);
    testRadioManager->updateRitOffset(100);
    mockRadioSerial->clearSentMessages();

    TEST_ASSERT_FALSE(handler.handleCommand(c2Command("RU12a45;", CommandType::Set, CommandSource::UsbCdc0),
                                            *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_FALSE(handler.handleCommand(c2Command("RU123456;", CommandType::Set, CommandSource::UsbCdc0),
                                            *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_EQUAL_INT(100, testRadioManager->getRitOffset());
    TEST_ASSERT_FALSE(c2SentPrefix(*mockRadioSerial, "RU"));

    state.vfo.ritOn.store(false);
    state.vfo.xitOn.store(false);
    TEST_ASSERT_TRUE(handler.handleCommand(c2Command("RU00050;", CommandType::Set, CommandSource::UsbCdc0),
                                           *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_EQUAL_INT(100, testRadioManager->getRitOffset());
    TEST_ASSERT_FALSE(c2SentPrefix(*mockRadioSerial, "RU"));
}

void test_c2_da_set_forwarded_even_when_unchanged()
{
    initializeTestObjects();
    ModeCommandHandler handler;
    testRadioManager->getState().tx.processor.store(false);
    testRadioManager->updateDataMode(1);
    mockRadioSerial->clearSentMessages();

    TEST_ASSERT_TRUE(handler.handleCommand(c2Command("DA1;", CommandType::Set, CommandSource::UsbCdc0),
                                           *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_TRUE(c2Sent(*mockRadioSerial, "DA1;"));
}

void test_c2_sp_tracks_setting_not_split_enabled()
{
    initializeTestObjects();
    FrequencyVfoCommandHandler handler;
    auto &state = testRadioManager->getState();
    testRadioManager->updateSplitEnabled(true);

    TEST_ASSERT_TRUE(handler.handleCommand(c2Command("SP1;", CommandType::Answer, CommandSource::Remote),
                                           *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_EQUAL_UINT8(1, state.vfo.splitSetting.load());
    TEST_ASSERT_TRUE(state.vfo.split.load());

    TEST_ASSERT_TRUE(handler.handleCommand(c2Command("SP0;", CommandType::Answer, CommandSource::Remote),
                                           *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_EQUAL_UINT8(0, state.vfo.splitSetting.load());
    TEST_ASSERT_TRUE(state.vfo.split.load());

    // Cancel (set only) ends the setting operation; split itself is untouched
    mockRadioSerial->clearSentMessages();
    TEST_ASSERT_TRUE(handler.handleCommand(c2Command("SP1;", CommandType::Set, CommandSource::UsbCdc0),
                                           *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_TRUE(handler.handleCommand(c2Command("SP2;", CommandType::Set, CommandSource::UsbCdc0),
                                           *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_EQUAL_UINT8(0, state.vfo.splitSetting.load());
    TEST_ASSERT_TRUE(state.vfo.split.load());
    TEST_ASSERT_TRUE(c2Sent(*mockRadioSerial, "SP2;"));

    TEST_ASSERT_TRUE(handler.handleCommand(c2Command("SP015;", CommandType::Set, CommandSource::UsbCdc0),
                                           *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_TRUE(c2Sent(*mockRadioSerial, "SP015;"));
    TEST_ASSERT_FALSE(handler.handleCommand(c2Command("SP0x5;", CommandType::Set, CommandSource::UsbCdc0),
                                            *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_FALSE(handler.handleCommand(c2Command("SP3;", CommandType::Set, CommandSource::UsbCdc0),
                                            *mockRadioSerial, *mockUsbSerial, *testRadioManager));

    // Set 2 (SP0P2P3;): P1 must be 0, P2 0/1, P3 1-9 kHz; it confirms the setting automatically
    TEST_ASSERT_TRUE(handler.handleCommand(c2Command("SP1;", CommandType::Set, CommandSource::UsbCdc0),
                                           *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_EQUAL_UINT8(1, state.vfo.splitSetting.load());
    TEST_ASSERT_TRUE(handler.handleCommand(c2Command("SP019;", CommandType::Set, CommandSource::UsbCdc0),
                                           *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_TRUE(c2Sent(*mockRadioSerial, "SP019;"));
    TEST_ASSERT_EQUAL_UINT8(0, state.vfo.splitSetting.load());
    TEST_ASSERT_FALSE(handler.handleCommand(c2Command("SP110;", CommandType::Set, CommandSource::UsbCdc0),
                                            *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_FALSE(handler.handleCommand(c2Command("SP010;", CommandType::Set, CommandSource::UsbCdc0),
                                            *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_FALSE(handler.handleCommand(c2Command("SP025;", CommandType::Set, CommandSource::UsbCdc0),
                                            *mockRadioSerial, *mockUsbSerial, *testRadioManager));
}

void test_c2_if_local_frame_fields_are_fixed_width()
{
    initializeTestObjects();
    auto &state = testRadioManager->getState();
    testRadioManager->updateVfoAFrequency(7'100'000ULL);
    state.memory.memoryChannel.store(0);
    state.vfo.mode.store(-1);
    state.tone.function.store(static_cast<ToneFunction>(7));

    const std::string frame = StatusInfoCommandHandler::formatIFResponse(state);

    // "IF" + 35 parameter characters + ';'
    TEST_ASSERT_EQUAL_size_t_MESSAGE(38, frame.size(), frame.c_str());
    TEST_ASSERT_EQUAL_STRING_MESSAGE("000", frame.substr(25, 3).c_str(), "P6+P7 memory channel 0 -> 000");
    TEST_ASSERT_EQUAL_CHAR_MESSAGE('0', frame[29], "P9 unknown mode must stay one digit");
    TEST_ASSERT_EQUAL_CHAR_MESSAGE('0', frame[33], "P13 out-of-range tone state must stay one digit");
}

void test_c2_xi_forwards_while_mode_unknown()
{
    initializeTestObjects();
    StatusInfoCommandHandler handler;
    testRadioManager->updateVfoAFrequency(7'100'000ULL);
    testRadioManager->getState().vfo.mode.store(-1);
    mockRadioSerial->clearSentMessages();
    mockUsbSerial->clearSentMessages();

    TEST_ASSERT_TRUE(handler.handleCommand(c2Command("XI;", CommandType::Read, CommandSource::UsbCdc0),
                                           *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_TRUE(c2Sent(*mockRadioSerial, "XI;"));
    TEST_ASSERT_FALSE(c2SentPrefix(*mockUsbSerial, "XI"));
}

void test_c2_tx_query_without_cache_forwards_to_radio()
{
    initializeTestObjects();
    ReceiverProcessingCommandHandler handler;
    auto &state = testRadioManager->getState();
    state.transmitOwnership.tryAcquire(CommandSource::Remote, esp_timer_get_time());
    mockRadioSerial->clearSentMessages();
    mockUsbSerial->clearSentMessages();

    TEST_ASSERT_TRUE(handler.handleCommand(c2Command("SL;", CommandType::Read, CommandSource::UsbCdc0),
                                           *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_TRUE(c2Sent(*mockRadioSerial, "SL;"));
    TEST_ASSERT_FALSE(c2SentPrefix(*mockUsbSerial, "SL"));

    TEST_ASSERT_TRUE(handler.handleCommand(c2Command("SL05;", CommandType::Answer, CommandSource::Remote),
                                           *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    mockRadioSerial->clearSentMessages();
    mockUsbSerial->clearSentMessages();

    TEST_ASSERT_TRUE(handler.handleCommand(c2Command("SL;", CommandType::Read, CommandSource::UsbCdc0),
                                           *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    const bool answeredFromCache = c2Sent(*mockUsbSerial, "SL05;") && !c2Sent(*mockRadioSerial, "SL;");
    state.transmitOwnership.forceRelease();
    TEST_ASSERT_TRUE(answeredFromCache);
}

void test_c2_panel_sl_query_reaches_radio_before_cache()
{
    initializeTestObjects();
    ReceiverProcessingCommandHandler handler;
    mockRadioSerial->clearSentMessages();

    TEST_ASSERT_TRUE(handler.handleCommand(c2Command("SL;", CommandType::Read, CommandSource::Panel), *mockRadioSerial,
                                           *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_TRUE(c2Sent(*mockRadioSerial, "SL;"));
}

void test_c2_fw_query_not_fabricated()
{
    initializeTestObjects();
    ReceiverProcessingCommandHandler handler;
    mockRadioSerial->clearSentMessages();
    mockUsbSerial->clearSentMessages();

    TEST_ASSERT_TRUE(handler.handleCommand(c2Command("FW;", CommandType::Read, CommandSource::UsbCdc0),
                                           *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_TRUE(c2Sent(*mockRadioSerial, "FW;"));
    TEST_ASSERT_FALSE(c2SentPrefix(*mockUsbSerial, "FW"));

    // FM narrow is a valid FW answer and is served back with 4 digits
    TEST_ASSERT_TRUE(handler.handleCommand(c2Command("FW0001;", CommandType::Answer, CommandSource::Remote),
                                           *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    mockUsbSerial->clearSentMessages();
    TEST_ASSERT_TRUE(handler.handleCommand(c2Command("FW;", CommandType::Read, CommandSource::UsbCdc0),
                                           *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_TRUE(c2Sent(*mockUsbSerial, "FW0001;"));
}

void test_c2_gt_set_uses_two_digit_field()
{
    initializeTestObjects();
    ReceiverProcessingCommandHandler handler;
    mockRadioSerial->clearSentMessages();

    TEST_ASSERT_TRUE(handler.handleCommand(c2Command("GT03;", CommandType::Set, CommandSource::UsbCdc0),
                                           *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_TRUE(c2Sent(*mockRadioSerial, "GT03;"));
    mockRadioSerial->clearSentMessages();
    // P1 is exactly two digits: GT3; is rejected, not padded
    TEST_ASSERT_FALSE(handler.handleCommand(c2Command("GT3;", CommandType::Set, CommandSource::UsbCdc0),
                                            *mockRadioSerial, *mockUsbSerial, *testRadioManager));
    TEST_ASSERT_FALSE(c2SentPrefix(*mockRadioSerial, "GT"));
    TEST_ASSERT_FALSE(handler.handleCommand(c2Command("GT21;", CommandType::Set, CommandSource::UsbCdc0),
                                            *mockRadioSerial, *mockUsbSerial, *testRadioManager));
}

void run_audit_ws_c2_tests()
{
    RUN_TEST(test_c2_fa_set_rejects_partial_frequency);
    RUN_TEST(test_c2_fa_set_rejects_out_of_range_frequency);
    RUN_TEST(test_c2_fb_set_rejects_non_digit_frequency);
    RUN_TEST(test_fa_set_from_ai2_tcp_client_suppressed_while_knob_turns);
    RUN_TEST(test_c2_fa_client_set_is_pending_until_radio_confirms);
    RUN_TEST(test_c2_fa_pending_ignores_stale_answer);
    RUN_TEST(test_c2_ru_rd_apply_step_change);
    RUN_TEST(test_c2_bare_ru_rd_step_reads_offset_back_from_radio);
    RUN_TEST(test_c2_ru_rejects_junk_and_ignores_when_rit_xit_off);
    RUN_TEST(test_c2_da_set_forwarded_even_when_unchanged);
    RUN_TEST(test_c2_sp_tracks_setting_not_split_enabled);
    RUN_TEST(test_c2_if_local_frame_fields_are_fixed_width);
    RUN_TEST(test_c2_xi_forwards_while_mode_unknown);
    RUN_TEST(test_c2_tx_query_without_cache_forwards_to_radio);
    RUN_TEST(test_c2_panel_sl_query_reaches_radio_before_cache);
    RUN_TEST(test_c2_fw_query_not_fabricated);
    RUN_TEST(test_c2_gt_set_uses_two_digit_field);
}

// ---- Audit 2026-12-13 WS-C1 ----
// Parser classification and spec shape, exercised end to end: frames go through the
// local (UsbCdc0) or remote CAT handler, so CatParser and the handler are both covered.
// Formats checked against spec/ts590sg_cat_commands_v3.json.

namespace {

bool c1Sent(const MockSerialHandler &serial, const std::string_view frame)
{
    return std::find(serial.sentMessages.begin(), serial.sentMessages.end(), std::string(frame)) !=
           serial.sentMessages.end();
}

bool c1SentPrefix(const MockSerialHandler &serial, const std::string_view prefix)
{
    return std::any_of(serial.sentMessages.begin(), serial.sentMessages.end(),
                       [prefix](const std::string &msg) { return msg.starts_with(prefix); });
}

void c1Reset()
{
    initializeTestObjects();
    testRadioManager->clearCommandCache();
    mockRadioSerial->clearSentMessages();
    mockUsbSerial->clearSentMessages();
}

} // namespace

// P1a: SQ0; is the spec read (SQP1;). It must reach the radio as SQ0; -- not as the
// set SQ0000; (squelch fully open) -- and no fabricated SQ0050; reply is sent.
void test_c1_sq_read_forwards_and_routes_answer()
{
    c1Reset();
    testRadioManager->getLocalCATHandler().parseMessage("SQ0;");
    TEST_ASSERT_TRUE(c1Sent(*mockRadioSerial, "SQ0;"));
    TEST_ASSERT_FALSE(c1Sent(*mockRadioSerial, "SQ0000;"));
    TEST_ASSERT_FALSE(c1SentPrefix(*mockUsbSerial, "SQ"));

    testRadioManager->getRemoteCATHandler().parseMessage("SQ0123;");
    TEST_ASSERT_TRUE(c1Sent(*mockUsbSerial, "SQ0123;"));

    // Bare SQ; (no P1) is also a read: forwarded in spec form, never answered locally.
    mockRadioSerial->clearSentMessages();
    mockUsbSerial->clearSentMessages();
    testRadioManager->getLocalCATHandler().parseMessage("SQ;");
    TEST_ASSERT_TRUE(c1Sent(*mockRadioSerial, "SQ0;"));
    TEST_ASSERT_FALSE(c1Sent(*mockUsbSerial, "SQ0050;"));
}

void test_c1_sq_set_uses_spec_shape()
{
    c1Reset();
    testRadioManager->getLocalCATHandler().parseMessage("SQ0255;");
    TEST_ASSERT_TRUE(c1Sent(*mockRadioSerial, "SQ0255;"));

    mockRadioSerial->clearSentMessages();
    testRadioManager->getLocalCATHandler().parseMessage("SQ0256;");  // P2 > 255
    testRadioManager->getLocalCATHandler().parseMessage("SQ1050;");  // P1 must be 0
    testRadioManager->getLocalCATHandler().parseMessage("SQ050;");   // P2 must be 3 digits
    testRadioManager->getLocalCATHandler().parseMessage("SQ00050;"); // too long
    testRadioManager->getLocalCATHandler().parseMessage("SQ50;");    // the old parser took this as 50
    testRadioManager->getLocalCATHandler().parseMessage("SQ0-00;");  // signed P2
    TEST_ASSERT_FALSE(c1SentPrefix(*mockRadioSerial, "SQ"));
}

// AGP1P2P2P2: a signed P2 must not parse as 0 (which would mute AF gain).
void test_c1_ag_set_rejects_signed_level()
{
    c1Reset();
    testRadioManager->getLocalCATHandler().parseMessage("AG0-00;");
    TEST_ASSERT_FALSE(c1SentPrefix(*mockRadioSerial, "AG"));
    testRadioManager->getLocalCATHandler().parseMessage("AG0100;");
    TEST_ASSERT_TRUE(c1Sent(*mockRadioSerial, "AG0100;"));
}

// P1b: KY0; (spec Set 2 "KY0;") stops keying as KY0; -- not "KY 0;".
void test_c1_ky_stop_is_ky0()
{
    c1Reset();
    testRadioManager->getLocalCATHandler().parseMessage("KY0;");
    TEST_ASSERT_TRUE(c1Sent(*mockRadioSerial, "KY0;"));
    TEST_ASSERT_FALSE(c1Sent(*mockRadioSerial, "KY 0;"));
}

// P1b: KY text longer than a ParamValue (15 chars) is sent whole, upper-cased and
// space-padded to 24 characters after the literal-space P1.
void test_c1_ky_text_not_truncated()
{
    c1Reset();
    testRadioManager->getLocalCATHandler().parseMessage("KY cq cq de LA1ABC LA1ABC;");
    TEST_ASSERT_TRUE(c1Sent(*mockRadioSerial, "KY CQ CQ DE LA1ABC LA1ABC  ;"));

    mockRadioSerial->clearSentMessages();
    testRadioManager->getLocalCATHandler().parseMessage("KY 0123456789012345678901234;"); // 25 chars
    testRadioManager->getLocalCATHandler().parseMessage("KYCQ;");                         // no P1 space
    TEST_ASSERT_FALSE(c1SentPrefix(*mockRadioSerial, "KY"));
}

// P1c: VG has one 3-digit field (000-009); set and answer keep that width.
void test_c1_vg_uses_single_three_digit_field()
{
    c1Reset();
    testRadioManager->getLocalCATHandler().parseMessage("VG007;");
    TEST_ASSERT_TRUE(c1Sent(*mockRadioSerial, "VG007;"));
    TEST_ASSERT_FALSE(c1Sent(*mockRadioSerial, "VG5;"));

    mockRadioSerial->clearSentMessages();
    testRadioManager->getLocalCATHandler().parseMessage("VG010;"); // above spec max 009
    TEST_ASSERT_FALSE(c1SentPrefix(*mockRadioSerial, "VG"));

    testRadioManager->getLocalCATHandler().parseMessage("VG;");
    testRadioManager->getRemoteCATHandler().parseMessage("VG003;");
    TEST_ASSERT_TRUE(c1Sent(*mockUsbSerial, "VG003;"));
}

// P1d: MR reads go to the radio unchanged (space-padded channel kept), nothing is
// fabricated locally, memoryChannel is not touched, and the radio's answer is routed
// back to the requesting client.
void test_c1_mr_read_forwarded_not_fabricated()
{
    c1Reset();
    auto &state = testRadioManager->getState();
    state.memory.memoryChannel.store(42);

    testRadioManager->getLocalCATHandler().parseMessage("MR0 05;");
    TEST_ASSERT_TRUE(c1Sent(*mockRadioSerial, "MR0 05;"));
    TEST_ASSERT_FALSE(c1SentPrefix(*mockUsbSerial, "MR"));
    TEST_ASSERT_EQUAL_UINT16(42, state.memory.memoryChannel.load());

    const std::string answer = "MR0 0500014074000200000000000000000000000;";
    testRadioManager->getRemoteCATHandler().parseMessage(answer);
    TEST_ASSERT_TRUE(c1Sent(*mockUsbSerial, answer));
    TEST_ASSERT_EQUAL_UINT16(42, state.memory.memoryChannel.load());
}

// P1e: AC answers keep all three digits ("010" is RX THRU, TX IN, not stopped).
void test_c1_ac_three_digit_fields()
{
    c1Reset();
    auto &state = testRadioManager->getState();
    testRadioManager->getRemoteCATHandler().parseMessage("AC010;");
    TEST_ASSERT_FALSE(state.rx.rxAtIn.load());
    TEST_ASSERT_TRUE(state.tx.txAtIn.load());
    TEST_ASSERT_FALSE(state.tx.atTuning.load());

    testRadioManager->getLocalCATHandler().parseMessage("AC011;");
    TEST_ASSERT_TRUE(c1Sent(*mockRadioSerial, "AC011;"));
}

// AN: the radio counts the antennas 1 and 2, not 0 and 1 as in Kenwood's reference.
void test_c1_an_counts_the_antennas_from_one()
{
    c1Reset();
    auto &state = testRadioManager->getState();
    testRadioManager->getRemoteCATHandler().parseMessage("AN100;");
    TEST_ASSERT_EQUAL_UINT8(1, state.rx.mainAntenna.load());

    testRadioManager->getRemoteCATHandler().parseMessage("AN211;");
    TEST_ASSERT_EQUAL_UINT8(2, state.rx.mainAntenna.load());
    TEST_ASSERT_TRUE(state.rx.rxAnt.load());
    TEST_ASSERT_TRUE(state.tx.drvOut.load());

    testRadioManager->getLocalCATHandler().parseMessage("AN;");
    TEST_ASSERT_TRUE(c1Sent(*mockUsbSerial, "AN211;"));

    testRadioManager->getLocalCATHandler().parseMessage("AN299;");
    TEST_ASSERT_TRUE(c1Sent(*mockRadioSerial, "AN299;"));
}

// AN: a set that leaves the antenna alone does not make it known, so the next read asks the radio.
void test_c1_an_no_change_before_the_first_answer()
{
    c1Reset();
    auto &state = testRadioManager->getState();
    state.rx.mainAntenna.store(0);
    testRadioManager->getLocalCATHandler().parseMessage("AN911;");
    TEST_ASSERT_TRUE(c1Sent(*mockRadioSerial, "AN911;"));

    testRadioManager->getLocalCATHandler().parseMessage("AN;");
    TEST_ASSERT_TRUE(c1Sent(*mockRadioSerial, "AN;"));
    TEST_ASSERT_FALSE(c1SentPrefix(*mockUsbSerial, "AN0"));
}

// P1e: an all-zero SU set is a set, forwarded with all 13 flags (not "SU0;").
void test_c1_su_set_keeps_width()
{
    c1Reset();
    testRadioManager->getLocalCATHandler().parseMessage("SU0000000000000;");
    TEST_ASSERT_TRUE(c1Sent(*mockRadioSerial, "SU0000000000000;"));
    TEST_ASSERT_FALSE(c1Sent(*mockRadioSerial, "SU0;"));

    mockRadioSerial->clearSentMessages();
    testRadioManager->getLocalCATHandler().parseMessage("SU0000000000002;"); // flags are 0/1
    TEST_ASSERT_FALSE(c1SentPrefix(*mockRadioSerial, "SU"));
}

// P1f: UR/UT carry 18 two-digit bands (36 digits); the whole block is forwarded.
void test_c1_ur_ut_full_band_block()
{
    c1Reset();
    const std::string ur = "UR060606060606060606060606060606060630;";
    testRadioManager->getLocalCATHandler().parseMessage(ur);
    TEST_ASSERT_TRUE(c1Sent(*mockRadioSerial, ur));

    const std::string ut = "UT000102030405060708091011121314151617;";
    testRadioManager->getLocalCATHandler().parseMessage(ut);
    TEST_ASSERT_TRUE(c1Sent(*mockRadioSerial, ut));

    mockRadioSerial->clearSentMessages();
    testRadioManager->getLocalCATHandler().parseMessage("UR0606;");                                 // too short
    testRadioManager->getLocalCATHandler().parseMessage("UR310606060606060606060606060606060606;"); // band 31 > 30
    TEST_ASSERT_FALSE(c1SentPrefix(*mockRadioSerial, "UR"));
}

// P1g: EQ00; is the spec read (EQP1P2;): forwarded as-is and answered by the radio's
// EQP1P2P3; frame. Sets are validated and forwarded with their three digits.
void test_c1_eq_read_and_answer_shape()
{
    c1Reset();
    testRadioManager->getLocalCATHandler().parseMessage("EQ10;");
    TEST_ASSERT_TRUE(c1Sent(*mockRadioSerial, "EQ10;"));
    TEST_ASSERT_FALSE(c1SentPrefix(*mockUsbSerial, "EQ"));

    testRadioManager->getRemoteCATHandler().parseMessage("EQ106;");
    TEST_ASSERT_TRUE(c1Sent(*mockUsbSerial, "EQ106;"));

    mockRadioSerial->clearSentMessages();
    testRadioManager->getLocalCATHandler().parseMessage("EQ013;");
    TEST_ASSERT_TRUE(c1Sent(*mockRadioSerial, "EQ013;"));
    testRadioManager->getLocalCATHandler().parseMessage("EQ018;"); // curve 8 > 7
    TEST_ASSERT_FALSE(c1Sent(*mockRadioSerial, "EQ018;"));
}

// P5: MG range 000-100, ML range 000-020 per spec.
void test_c1_mg_ml_spec_ranges()
{
    c1Reset();
    testRadioManager->getLocalCATHandler().parseMessage("MG100;");
    TEST_ASSERT_TRUE(c1Sent(*mockRadioSerial, "MG100;"));
    testRadioManager->getLocalCATHandler().parseMessage("MG101;");
    TEST_ASSERT_FALSE(c1Sent(*mockRadioSerial, "MG101;"));

    testRadioManager->getLocalCATHandler().parseMessage("ML020;");
    TEST_ASSERT_TRUE(c1Sent(*mockRadioSerial, "ML020;"));
    testRadioManager->getLocalCATHandler().parseMessage("ML021;");
    TEST_ASSERT_FALSE(c1Sent(*mockRadioSerial, "ML021;"));
}

void run_audit_ws_c1_tests()
{
    RUN_TEST(test_c1_sq_read_forwards_and_routes_answer);
    RUN_TEST(test_c1_sq_set_uses_spec_shape);
    RUN_TEST(test_c1_ag_set_rejects_signed_level);
    RUN_TEST(test_c1_ky_stop_is_ky0);
    RUN_TEST(test_c1_ky_text_not_truncated);
    RUN_TEST(test_c1_vg_uses_single_three_digit_field);
    RUN_TEST(test_c1_mr_read_forwarded_not_fabricated);
    RUN_TEST(test_c1_ac_three_digit_fields);
    RUN_TEST(test_c1_an_counts_the_antennas_from_one);
    RUN_TEST(test_c1_an_no_change_before_the_first_answer);
    RUN_TEST(test_c1_su_set_keeps_width);
    RUN_TEST(test_c1_ur_ut_full_band_block);
    RUN_TEST(test_c1_eq_read_and_answer_shape);
    RUN_TEST(test_c1_mg_ml_spec_ranges);
}

// ---- Wave 2 W2-P2: Sets are validated against the spec and rebuilt ----
// A valid Set reaches the radio as the canonical frame (byte-identical to a
// well-formed client's); a Set the spec rejects gets "?;" and is not forwarded.
// Frames go through the local (UsbCdc0) or remote CAT handler. Formats checked
// against spec/ts590sg_cat_commands_v3.json.

namespace {

bool p2Sent(const MockSerialHandler &serial, const std::string_view frame)
{
    return std::find(serial.sentMessages.begin(), serial.sentMessages.end(), std::string(frame)) !=
           serial.sentMessages.end();
}

bool p2SentPrefix(const MockSerialHandler &serial, const std::string_view prefix)
{
    return std::any_of(serial.sentMessages.begin(), serial.sentMessages.end(),
                       [prefix](const std::string &msg) { return msg.starts_with(prefix); });
}

void p2Reset()
{
    initializeTestObjects();
    testRadioManager->clearCommandCache();
    mockRadioSerial->clearSentMessages();
    mockUsbSerial->clearSentMessages();
}

// A valid local set reaches the radio as exactly `expected` and is not answered "?;".
void p2ExpectForwarded(const std::string_view frame, const std::string_view expected)
{
    p2Reset();
    testRadioManager->getLocalCATHandler().parseMessage(std::string(frame));
    TEST_ASSERT_TRUE_MESSAGE(p2Sent(*mockRadioSerial, expected), std::string(frame).c_str());
    TEST_ASSERT_FALSE_MESSAGE(p2Sent(*mockUsbSerial, "?;"), std::string(frame).c_str());
}

// An invalid local set is answered "?;" and nothing with its prefix reaches the radio.
void p2ExpectRejected(const std::string_view frame)
{
    p2Reset();
    testRadioManager->getLocalCATHandler().parseMessage(std::string(frame));
    TEST_ASSERT_FALSE_MESSAGE(p2SentPrefix(*mockRadioSerial, frame.substr(0, 2)), std::string(frame).c_str());
    TEST_ASSERT_TRUE_MESSAGE(p2Sent(*mockUsbSerial, "?;"), std::string(frame).c_str());
}

} // namespace

void test_p2_ex_set_rebuilt_from_fields()
{
    p2ExpectForwarded("EX006000005;", "EX006000005;");
    p2ExpectForwarded("EX00600005;", "EX00600005;"); // unpadded value keeps its width
    p2ExpectRejected("EX0060000123456789;");         // value is 1-8 characters
}

void test_p2_eq_set()
{
    p2ExpectForwarded("EQ013;", "EQ013;");
    p2ExpectRejected("EQ018;"); // curve 0-7
    p2ExpectRejected("EQ2;");   // neither the read nor the set shape
}

void test_p2_ur_ut_set()
{
    p2ExpectForwarded("UR060606060606060606060606060606060630;", "UR060606060606060606060606060606060630;");
    p2ExpectForwarded("UT000102030405060708091011121314151617;", "UT000102030405060708091011121314151617;");
    p2ExpectRejected("UR310606060606060606060606060606060606;"); // band 0-30
    p2ExpectRejected("UT0606;");                                 // 18 bands
}

void test_p2_sc_set()
{
    p2ExpectForwarded("SC1;", "SC1;");
    p2ExpectForwarded("SC5;", "SC5;");
    p2ExpectRejected("SC2;");  // 0/1/4/5
    p2ExpectRejected("SC01;"); // was forwarded as "SC1;"
}

void test_p2_ss_set()
{
    p2ExpectForwarded("SS1200014074000;", "SS1200014074000;");
    p2ExpectRejected("SS1500014074000;"); // P2 0-4
    p2ExpectRejected("SS120001407400;");  // 11-digit frequency
}

void test_p2_su_set()
{
    p2ExpectForwarded("SU0101010101011;", "SU0101010101011;");
    p2ExpectRejected("SU2000000000000;"); // P1 0/1
    p2ExpectRejected("SU01010101010;");   // 13 flags
}

// P9: the 2-parameter AS "set" branch forwarded AS032-AS099 to the radio as reads.
void test_p2_as_set_and_dead_read_branch()
{
    p2ExpectForwarded("AS0050000710000030;", "AS0050000710000030;");
    p2ExpectRejected("AS032;");               // channel 00-31: not a read, not a set
    p2ExpectRejected("AS0050000710000080;");  // mode 8 is not in the spec enum
    p2ExpectRejected("AS00500007100000301;"); // one character too long
}

// P9: VS2 sets were parsed as "23" and rejected; "VS2;" was sent as "VS22;".
void test_p2_vs_sets()
{
    p2ExpectForwarded("VS23;", "VS23;");
    p2ExpectForwarded("VS01;", "VS01;");
    p2ExpectForwarded("VS100014074000;", "VS100014074000;");
    p2ExpectRejected("VS2;");
    TEST_ASSERT_FALSE(p2Sent(*mockRadioSerial, "VS22;"));
    p2ExpectRejected("VS27;"); // span 0-6
    p2ExpectRejected("VS04;"); // status 0-3
    p2ExpectRejected("VS5;");  // no VS5 in the spec
}

// P9: VS3/VS4 answers were rebuilt as "VS3" + params, which already start with '3'.
void test_p2_vs3_vs4_answers_not_doubled()
{
    p2Reset();
    const std::string vs3 = "VS30001400000000014070000000141400002;";
    const std::string vs4 = "VS4000140700000042;";
    testRadioManager->getLocalCATHandler().parseMessage("VS3;");
    testRadioManager->getRemoteCATHandler().parseMessage(vs3);
    testRadioManager->getLocalCATHandler().parseMessage("VS4;");
    testRadioManager->getRemoteCATHandler().parseMessage(vs4);
    TEST_ASSERT_FALSE(p2SentPrefix(*mockUsbSerial, "VS33"));
    TEST_ASSERT_FALSE(p2SentPrefix(*mockUsbSerial, "VS44"));
    for (const std::string &msg : mockUsbSerial->sentMessages) {
        if (msg.starts_with("VS3")) {
            TEST_ASSERT_EQUAL_STRING(vs3.c_str(), msg.c_str());
        } else if (msg.starts_with("VS4")) {
            TEST_ASSERT_EQUAL_STRING(vs4.c_str(), msg.c_str());
        }
    }
}

// P9: SD follows the spec range 0000-1000 (was 15-3000).
void test_p2_sd_set_spec_range()
{
    p2ExpectForwarded("SD0000;", "SD0000;");
    p2ExpectForwarded("SD1000;", "SD1000;");
    p2ExpectRejected("SD1001;");
    p2ExpectRejected("SD250;"); // 4 digits
}

void test_p2_vd_set()
{
    p2ExpectForwarded("VD0500;", "VD0500;");
    TEST_ASSERT_EQUAL_INT(500, testRadioManager->getState().tx.voxDelay.load());
    p2ExpectRejected("VD3001;");
    p2ExpectRejected("VD500;"); // was padded to "VD0500;"
}

// P8: VD; was answered "VD0500;" without asking the radio; now cache-or-forward (5 s).
void test_p2_vd_read_cache_or_forward()
{
    p2Reset();
    testRadioManager->getLocalCATHandler().parseMessage("VD;");
    TEST_ASSERT_TRUE(p2Sent(*mockRadioSerial, "VD;"));
    TEST_ASSERT_FALSE(p2SentPrefix(*mockUsbSerial, "VD"));

    testRadioManager->getRemoteCATHandler().parseMessage("VD0450;");
    mockRadioSerial->clearSentMessages();
    mockUsbSerial->clearSentMessages();
    testRadioManager->getLocalCATHandler().parseMessage("VD;");
    TEST_ASSERT_TRUE(p2Sent(*mockUsbSerial, "VD0450;"));
    TEST_ASSERT_FALSE(p2SentPrefix(*mockRadioSerial, "VD"));
}

// A malformed VD answer must not be forwarded as a fabricated (clamped) VD0000;. It
// leaves the query pending, so the radio's next valid answer still reaches the client.
void test_p2_vd_invalid_answer_not_forwarded()
{
    p2Reset();
    testRadioManager->getLocalCATHandler().parseMessage("VD;");
    testRadioManager->getRemoteCATHandler().parseMessage("VDXXXX;");
    testRadioManager->getRemoteCATHandler().parseMessage("VD9999;");
    TEST_ASSERT_FALSE(p2SentPrefix(*mockUsbSerial, "VD"));

    testRadioManager->getRemoteCATHandler().parseMessage("VD0450;");
    TEST_ASSERT_TRUE(p2Sent(*mockUsbSerial, "VD0450;"));
}

void test_p2_qr_set()
{
    p2ExpectForwarded("QR12;", "QR12;");
    TEST_ASSERT_TRUE(testRadioManager->getState().memory.quickMemoryEnabled.load());
    TEST_ASSERT_EQUAL_UINT8(2, testRadioManager->getState().memory.quickMemoryChannel.load());
    p2ExpectRejected("QR22;"); // P1 0/1
    p2ExpectRejected("QR1;");
}

// P8: QR; was answered with 38 zeros; now cache-or-forward (5 s).
void test_p2_qr_read_cache_or_forward()
{
    p2Reset();
    testRadioManager->getLocalCATHandler().parseMessage("QR;");
    TEST_ASSERT_TRUE(p2Sent(*mockRadioSerial, "QR;"));
    TEST_ASSERT_FALSE(p2SentPrefix(*mockUsbSerial, "QR"));

    testRadioManager->getRemoteCATHandler().parseMessage("QR13;");
    mockRadioSerial->clearSentMessages();
    mockUsbSerial->clearSentMessages();
    testRadioManager->getLocalCATHandler().parseMessage("QR;");
    TEST_ASSERT_TRUE(p2Sent(*mockUsbSerial, "QR13;"));
    TEST_ASSERT_FALSE(p2SentPrefix(*mockRadioSerial, "QR"));
}

void test_p2_mk_set()
{
    p2ExpectForwarded("MK3;", "MK3;");
    p2ExpectRejected("MK5;"); // keys 0-4
    p2ExpectRejected("MK;");  // was forwarded as typed
}

void test_p2_up_dn_set()
{
    p2ExpectForwarded("UP15;", "UP15;");
    p2ExpectForwarded("DN05;", "DN05;");
    // Bare UP;/DN; is forwarded unchanged: in Memory mode it steps the channel, so it is
    // not UP01;/DN01;
    p2ExpectForwarded("UP;", "UP;");
    p2ExpectForwarded("DN;", "DN;");
    p2ExpectRejected("UP5;");  // P1 is two digits
    p2ExpectRejected("DNab;"); // was forwarded as typed
}

void test_p2_me_set_rejected()
{
    p2ExpectRejected("ME0001;"); // ME is not in the spec
}

void run_w2_p2_spec_set_tests()
{
    RUN_TEST(test_p2_ex_set_rebuilt_from_fields);
    RUN_TEST(test_p2_eq_set);
    RUN_TEST(test_p2_ur_ut_set);
    RUN_TEST(test_p2_sc_set);
    RUN_TEST(test_p2_ss_set);
    RUN_TEST(test_p2_su_set);
    RUN_TEST(test_p2_as_set_and_dead_read_branch);
    RUN_TEST(test_p2_vs_sets);
    RUN_TEST(test_p2_vs3_vs4_answers_not_doubled);
    RUN_TEST(test_p2_sd_set_spec_range);
    RUN_TEST(test_p2_vd_set);
    RUN_TEST(test_p2_vd_read_cache_or_forward);
    RUN_TEST(test_p2_vd_invalid_answer_not_forwarded);
    RUN_TEST(test_p2_qr_set);
    RUN_TEST(test_p2_qr_read_cache_or_forward);
    RUN_TEST(test_p2_mk_set);
    RUN_TEST(test_p2_up_dn_set);
    RUN_TEST(test_p2_me_set_rejected);
}
