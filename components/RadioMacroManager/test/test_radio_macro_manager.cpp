#include "unity.h"
#include "test_hooks.h"
#include "../include/RadioMacroManager.h"
#include "../../SerialHandler/mock/include/MockSerialHandler.h"
#include "../../RadioCore/include/CATHandler.h"
#include "../../RadioCore/include/RadioManager.h"
#include "../../RadioCore/include/CommandDispatcher.h"
#include "../../CommandHandlers/include/MenuConfigCommandHandler.h"
#include "../../CommandHandlers/include/AntennaCommandHandler.h"
#include "../../CommandHandlers/include/FrequencyVfoCommandHandler.h"
#include "../../CommandHandlers/include/MXCommandHandler.h"
#include "MacroStorage.h"
#include <algorithm>
#include <cstddef>
#include <cstring>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

using radio::AntennaCommandHandler;
using radio::CATHandler;
using radio::CommandDispatcher;
using radio::FrequencyVfoCommandHandler;
using radio::MenuConfigCommandHandler;
using radio::MXCommandHandler;
using radio::RadioMacroManager;
using radio::RadioManager;

static std::unique_ptr<MockSerialHandler> mockRadioSerial;
static std::unique_ptr<MockSerialHandler> mockUsbSerial;
static std::unique_ptr<RadioManager> radioManager;
static std::unique_ptr<CommandDispatcher> commandDispatcher;
static std::unique_ptr<CATHandler> catHandler;
static std::unique_ptr<RadioMacroManager> macroManager;

static bool wasSent(const std::vector<std::string> &commands, std::string_view frame)
{
    return std::ranges::find(commands, frame) != commands.end();
}

void radioMacroManagerSetUp(void)
{
    // Create fresh mock serial handlers for each test
    mockRadioSerial = std::make_unique<MockSerialHandler>();
    mockUsbSerial = std::make_unique<MockSerialHandler>();

    radioManager = std::make_unique<RadioManager>(*mockRadioSerial, *mockUsbSerial);
    commandDispatcher = std::make_unique<CommandDispatcher>();

    // Register handlers needed for transverter macro commands
    auto menuConfigHandler = std::make_unique<MenuConfigCommandHandler>();
    commandDispatcher->registerHandler(std::move(menuConfigHandler));

    auto antennaHandler = std::make_unique<AntennaCommandHandler>();
    commandDispatcher->registerHandler(std::move(antennaHandler));

    auto frequencyHandler = std::make_unique<FrequencyVfoCommandHandler>();
    commandDispatcher->registerHandler(std::move(frequencyHandler));

    catHandler = std::make_unique<CATHandler>(*commandDispatcher, *radioManager, *mockRadioSerial, *mockUsbSerial,
                                              radio::CommandSource::UsbCdc0);
    macroManager = std::make_unique<RadioMacroManager>(*radioManager);
}

void radioMacroManagerTearDown(void)
{
    macroManager.reset();
    catHandler.reset();
    commandDispatcher.reset();
    radioManager.reset();
    // Give FreeRTOS IDLE task time to clean up deleted tasks
    // Need to wait longer than the keepalive task interval (1000ms)
    vTaskDelay(pdMS_TO_TICKS(1100));
    mockRadioSerial.reset();
    mockUsbSerial.reset();
}

void test_transverter_macro_enable()
{
    radioMacroManagerSetUp();
    // Test comprehensive transverter macro enable
    const bool result = macroManager->executeTransverterMacro(true);
    TEST_ASSERT_TRUE(result);

    // Check that the macro sent all required commands
    const std::vector<std::string> &commands = mockRadioSerial->sentMessages;

    // Should include menu queries
    TEST_ASSERT_TRUE(wasSent(commands, "EX0850000;")); // Read DRV connector
    TEST_ASSERT_TRUE(wasSent(commands, "EX0590000;")); // Read HF linear amp
    TEST_ASSERT_TRUE(wasSent(commands, "EX0600000;")); // Read VHF linear amp

    // Should include configuration commands (only those that need to change)
    // Note: With read-compare-set, only commands that differ from current state are sent
    // Since we start with default state (all zeros), all enable commands should be sent
    TEST_ASSERT_TRUE(wasSent(commands, "EX05600001;")); // Enable transverter (value 1 = ON)
    TEST_ASSERT_TRUE(wasSent(commands, "EX08500000;")); // Set DRV to DRO
    TEST_ASSERT_TRUE(wasSent(commands, "EX05900003;")); // Set HF amp to 3
    TEST_ASSERT_TRUE(wasSent(commands, "EX06000003;")); // Set VHF amp to 3
    TEST_ASSERT_TRUE(wasSent(commands, "AN911;"));      // Enable RX ANT and DRV
    radioMacroManagerTearDown();
}

void test_transverter_macro_disable()
{

    radioMacroManagerSetUp();
    // Test transverter macro disable
    const bool result = macroManager->executeTransverterMacro(false);
    TEST_ASSERT_TRUE(result);

    // Check that disable commands were sent
    const std::vector<std::string> &commands = mockRadioSerial->sentMessages;
    TEST_ASSERT_TRUE(wasSent(commands, "EX05600000;")); // Disable transverter
    TEST_ASSERT_TRUE(wasSent(commands, "AN900;"));      // RX ANT OFF, DRV OUT OFF (P1=9)

    // Verify that HF/VHF amplifier settings are NOT changed on disable (preserved for PTT detection)
    TEST_ASSERT_FALSE(wasSent(commands, "EX05900000;")); // Should NOT reset HF amp
    TEST_ASSERT_FALSE(wasSent(commands, "EX06000000;")); // Should NOT reset VHF amp
    radioMacroManagerTearDown();
}

// The amplifier menus are compared against the EX menu state: values already at
// the transverter target are not set again.
void test_transverter_macro_skips_amp_menus_already_at_target()
{
    radioMacroManagerSetUp();
    radioManager->getExtendedMenuState().setValue("059", "3");
    radioManager->getExtendedMenuState().setValue("060", "3");

    const bool result = macroManager->executeTransverterMacro(true);
    const std::vector<std::string> &commands = mockRadioSerial->sentMessages;
    const bool hfSet = wasSent(commands, "EX05900003;");
    const bool vhfSet = wasSent(commands, "EX06000003;");
    const bool transverterEnabled = wasSent(commands, "EX05600001;");
    radioMacroManagerTearDown();

    TEST_ASSERT_TRUE(result);
    TEST_ASSERT_TRUE(transverterEnabled);
    TEST_ASSERT_FALSE_MESSAGE(hfSet, "EX059 already 3: no set");
    TEST_ASSERT_FALSE_MESSAGE(vhfSet, "EX060 already 3: no set");
}

// =============================================================================
// MXE slot parsing (strict: "MXE" + 1-2 digits, value 1-12)
// =============================================================================

void test_mxe_parse_accepts_valid_slots(void)
{
    const auto slot1 = MXCommandHandler::parseExecuteSlot("MXE1;");
    TEST_ASSERT_TRUE(slot1.has_value());
    TEST_ASSERT_EQUAL_UINT8(0, *slot1);

    const auto slot9 = MXCommandHandler::parseExecuteSlot("MXE9;");
    TEST_ASSERT_TRUE(slot9.has_value());
    TEST_ASSERT_EQUAL_UINT8(8, *slot9);

    const auto slot12 = MXCommandHandler::parseExecuteSlot("MXE12;");
    TEST_ASSERT_TRUE(slot12.has_value());
    TEST_ASSERT_EQUAL_UINT8(11, *slot12);

    const auto unterminated = MXCommandHandler::parseExecuteSlot("MXE10");
    TEST_ASSERT_TRUE(unterminated.has_value());
    TEST_ASSERT_EQUAL_UINT8(9, *unterminated);
}

void test_mxe_parse_rejects_malformed_slots(void)
{
    // "MXE;" used to compute ';' - '0' == 11 and run slot 11.
    TEST_ASSERT_FALSE(MXCommandHandler::parseExecuteSlot("MXE;").has_value());
    TEST_ASSERT_FALSE(MXCommandHandler::parseExecuteSlot("MXE:;").has_value());
    TEST_ASSERT_FALSE(MXCommandHandler::parseExecuteSlot("MXEa;").has_value());
    TEST_ASSERT_FALSE(MXCommandHandler::parseExecuteSlot("MXE1a;").has_value());
    TEST_ASSERT_FALSE(MXCommandHandler::parseExecuteSlot("MXE0;").has_value());
    TEST_ASSERT_FALSE(MXCommandHandler::parseExecuteSlot("MXE13;").has_value());
    TEST_ASSERT_FALSE(MXCommandHandler::parseExecuteSlot("MXE99;").has_value());
    TEST_ASSERT_FALSE(MXCommandHandler::parseExecuteSlot("MXE123;").has_value());
    TEST_ASSERT_FALSE(MXCommandHandler::parseExecuteSlot("MXE1;;").has_value());
    TEST_ASSERT_FALSE(MXCommandHandler::parseExecuteSlot("MXA1;").has_value());
    TEST_ASSERT_FALSE(MXCommandHandler::parseExecuteSlot("").has_value());
}

// =============================================================================
// Macro blob format (versioned header, legacy migration, rejection)
// =============================================================================

// File-scope: each MacroStorageData is ~4.9 KB, too large for the test task stack.
static storage::MacroStorageData s_blobIn;
static storage::MacroStorageData s_blobOut;
static storage::MacroBlobBuffer s_blob;

static void fillSampleMacroData(storage::MacroStorageData &data)
{
    std::memset(&data, 0, sizeof(data));
    std::strncpy(data.macros[0].name, "20M FT8", storage::kMacroNameMaxLength - 1);
    std::strncpy(data.macros[0].command, "FA00014074000|MD2|DA1", storage::kMacroCommandMaxLength - 1);
    data.macros[0].enabled = true;
    std::strncpy(data.macros[49].name, "Last", storage::kMacroNameMaxLength - 1);
    std::strncpy(data.macros[49].command, "MD3", storage::kMacroCommandMaxLength - 1);
    data.macros[49].enabled = true;
    data.slotAssignments[0] = 1;
    data.slotAssignments[11] = 50;
    data.macroCount = 2;
}

void test_macro_blob_current_round_trip(void)
{
    fillSampleMacroData(s_blobIn);
    storage::encodeMacroBlob(s_blobIn, s_blob);

    storage::MacroBlobHeader header{};
    std::memcpy(&header, s_blob.data(), sizeof(header));
    TEST_ASSERT_EQUAL_HEX32(storage::kMacroBlobMagic, header.magic);
    TEST_ASSERT_EQUAL_UINT16(storage::kMacroBlobVersion, header.version);
    TEST_ASSERT_EQUAL_UINT16(sizeof(storage::MacroStorageData), header.payloadSize);

    std::memset(&s_blobOut, 0, sizeof(s_blobOut));
    TEST_ASSERT_EQUAL(static_cast<int>(storage::MacroBlobFormat::Current),
                      static_cast<int>(storage::decodeMacroBlob(s_blob.data(), s_blob.size(), s_blobOut)));
    TEST_ASSERT_EQUAL_MEMORY(&s_blobIn, &s_blobOut, sizeof(storage::MacroStorageData));
}

void test_macro_blob_legacy_is_migrated(void)
{
    fillSampleMacroData(s_blobIn);
    // Pre-header firmware stored the bare struct.
    std::memcpy(s_blob.data(), &s_blobIn, storage::kLegacyBlobSize);

    std::memset(&s_blobOut, 0, sizeof(s_blobOut));
    TEST_ASSERT_EQUAL(static_cast<int>(storage::MacroBlobFormat::Legacy),
                      static_cast<int>(storage::decodeMacroBlob(s_blob.data(), storage::kLegacyBlobSize, s_blobOut)));
    TEST_ASSERT_EQUAL_MEMORY(&s_blobIn, &s_blobOut, sizeof(storage::MacroStorageData));
}

static storage::MacroBlobFormat decodeIntoSentinel(const uint8_t *bytes, size_t size)
{
    std::memset(&s_blobOut, 0xA5, sizeof(s_blobOut));
    return storage::decodeMacroBlob(bytes, size, s_blobOut);
}

static void assertOutputUntouched(void)
{
    TEST_ASSERT_EQUAL_HEX8(0xA5, s_blobOut.slotAssignments[0]);
    TEST_ASSERT_EQUAL_HEX8(0xA5, static_cast<uint8_t>(s_blobOut.macros[0].name[0]));
}

void test_macro_blob_unrecognised_is_rejected(void)
{
    constexpr int kUnrecognised = static_cast<int>(storage::MacroBlobFormat::Unrecognised);
    fillSampleMacroData(s_blobIn);

    // Wrong magic
    storage::encodeMacroBlob(s_blobIn, s_blob);
    s_blob[0] ^= 0xFF;
    TEST_ASSERT_EQUAL(kUnrecognised, static_cast<int>(decodeIntoSentinel(s_blob.data(), s_blob.size())));
    assertOutputUntouched();

    // Newer version (e.g. after a firmware downgrade)
    storage::encodeMacroBlob(s_blobIn, s_blob);
    const uint16_t newerVersion = storage::kMacroBlobVersion + 1;
    std::memcpy(s_blob.data() + offsetof(storage::MacroBlobHeader, version), &newerVersion, sizeof(newerVersion));
    TEST_ASSERT_EQUAL(kUnrecognised, static_cast<int>(decodeIntoSentinel(s_blob.data(), s_blob.size())));
    assertOutputUntouched();

    // Header payload size disagrees with this firmware's struct
    storage::encodeMacroBlob(s_blobIn, s_blob);
    const uint16_t wrongPayload = sizeof(storage::MacroStorageData) - 1;
    std::memcpy(s_blob.data() + offsetof(storage::MacroBlobHeader, payloadSize), &wrongPayload, sizeof(wrongPayload));
    TEST_ASSERT_EQUAL(kUnrecognised, static_cast<int>(decodeIntoSentinel(s_blob.data(), s_blob.size())));
    assertOutputUntouched();

    // Sizes matching neither format
    storage::encodeMacroBlob(s_blobIn, s_blob);
    TEST_ASSERT_EQUAL(kUnrecognised, static_cast<int>(decodeIntoSentinel(s_blob.data(), s_blob.size() - 1)));
    assertOutputUntouched();
    TEST_ASSERT_EQUAL(kUnrecognised, static_cast<int>(decodeIntoSentinel(s_blob.data(), 0)));
    assertOutputUntouched();
    TEST_ASSERT_EQUAL(kUnrecognised, static_cast<int>(decodeIntoSentinel(nullptr, s_blob.size())));
    assertOutputUntouched();
}

void test_macro_blob_decode_sanitizes_payload(void)
{
    fillSampleMacroData(s_blobIn);
    std::memset(s_blobIn.macros[0].name, 'A', storage::kMacroNameMaxLength);       // no terminator
    std::memset(s_blobIn.macros[0].command, 'B', storage::kMacroCommandMaxLength); // no terminator
    s_blobIn.slotAssignments[3] = 99;                                              // > kMacroCountMax
    storage::encodeMacroBlob(s_blobIn, s_blob);

    TEST_ASSERT_EQUAL(static_cast<int>(storage::MacroBlobFormat::Current),
                      static_cast<int>(storage::decodeMacroBlob(s_blob.data(), s_blob.size(), s_blobOut)));
    TEST_ASSERT_EQUAL(storage::kMacroNameMaxLength - 1, std::strlen(s_blobOut.macros[0].name));
    TEST_ASSERT_EQUAL(storage::kMacroCommandMaxLength - 1, std::strlen(s_blobOut.macros[0].command));
    TEST_ASSERT_EQUAL_UINT8(0, s_blobOut.slotAssignments[3]);
    TEST_ASSERT_EQUAL_UINT8(50, s_blobOut.slotAssignments[11]);
}

// =============================================================================
// MacroStorage runtime behaviour
// =============================================================================

void test_macro_storage_ram_only_writes_are_visible_immediately(void)
{
    // Heap: a MacroStorage (~14 KB) does not fit on the test task stack.
    auto owned = std::make_unique<storage::MacroStorage>();
    auto &macroStorage = *owned;

    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_STATE, macroStorage.setMacro(1, storage::MacroDefinition{}));

    macroStorage.initRamOnly();
    TEST_ASSERT_TRUE(macroStorage.isInitialized());
    TEST_ASSERT_FALSE(macroStorage.isPersistent());
    TEST_ASSERT_EQUAL_UINT8(5, macroStorage.getCount()); // built-in defaults

    constexpr uint8_t kProbeId = 49;
    storage::MacroDefinition probe{};
    std::strncpy(probe.name, "probe", storage::kMacroNameMaxLength - 1);
    std::strncpy(probe.command, "FA00007074000|MD2", storage::kMacroCommandMaxLength - 1);
    TEST_ASSERT_EQUAL(ESP_OK, macroStorage.setMacro(kProbeId, probe));

    // The NVS write is deferred; the cache must already hold the new value.
    storage::MacroDefinition readBack{};
    TEST_ASSERT_EQUAL(ESP_OK, macroStorage.getMacro(kProbeId, readBack));
    TEST_ASSERT_EQUAL_STRING("probe", readBack.name);
    TEST_ASSERT_EQUAL_STRING("FA00007074000|MD2", readBack.command);

    TEST_ASSERT_EQUAL(ESP_OK, macroStorage.deleteMacro(kProbeId));
    TEST_ASSERT_EQUAL(ESP_ERR_NOT_FOUND, macroStorage.getMacro(kProbeId, readBack));
}

// =============================================================================
// Macro worker: slot validation and self-requeue guard
// =============================================================================

void test_execute_slot_async_rejects_invalid_slot(void)
{
    radioMacroManagerSetUp();
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, macroManager->executeSlotAsync(storage::kMacroSlotCount));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, macroManager->executeSlotAsync(255));
    radioMacroManagerTearDown();
}

void test_macro_cannot_requeue_itself(void)
{
    radioMacroManagerSetUp();
    radioManager->setMacroManager(macroManager.get());

    auto &macroStorage = radioManager->getMacroStorage();
    macroStorage.initRamOnly();

    constexpr uint8_t kSelfMacroId = 50;
    constexpr uint8_t kSlotIndex = 11; // MXE12

    storage::MacroDefinition selfMacro{};
    std::strncpy(selfMacro.name, "self", storage::kMacroNameMaxLength - 1);
    std::strncpy(selfMacro.command, "MXE12", storage::kMacroCommandMaxLength - 1);
    TEST_ASSERT_EQUAL(ESP_OK, macroStorage.setMacro(kSelfMacroId, selfMacro));
    TEST_ASSERT_EQUAL(ESP_OK, macroStorage.setSlotAssignment(kSlotIndex, kSelfMacroId));

    radioManager->resetStatistics();
    TEST_ASSERT_EQUAL(ESP_OK, macroManager->executeSlotAsync(kSlotIndex));
    vTaskDelay(pdMS_TO_TICKS(500));

    // The macro dispatches "MXE12;" once; the nested request is rejected on
    // the worker. Without the guard the worker re-runs it without blocking and
    // the count grows without bound. Allow one unrelated background dispatch.
    const uint32_t dispatched = radioManager->getStatistics().totalCommandsProcessed;
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(1, dispatched);
    TEST_ASSERT_LESS_OR_EQUAL_UINT32(2, dispatched);

    radioManager->setMacroManager(nullptr);
    radioMacroManagerTearDown();
}

// =============================================================================
// MX replies: macro IDs are always two digits on the wire
// =============================================================================

static constexpr auto kHighestMacroId = static_cast<uint8_t>(storage::kMacroCountMax);
static constexpr auto kLastSlotIndex = static_cast<uint8_t>(storage::kMacroSlotCount - 1);

static storage::MacroStorage &registerMxHandlerWithRamStorage()
{
    auto &macroStorage = radioManager->getMacroStorage();
    macroStorage.initRamOnly();
    commandDispatcher->registerHandler(std::make_unique<MXCommandHandler>(macroStorage));
    return macroStorage;
}

void test_mxa_query_lists_every_slot_as_two_digits(void)
{
    radioMacroManagerSetUp();
    auto &macroStorage = registerMxHandlerWithRamStorage();

    // Built-in defaults assign F1-F5 to macros 01-05; put the highest valid ID in the last slot.
    TEST_ASSERT_EQUAL(ESP_OK, macroStorage.setSlotAssignment(kLastSlotIndex, kHighestMacroId));

    TEST_ASSERT_TRUE(catHandler->parseMessage("MXA;"));
    TEST_ASSERT_TRUE(wasSent(mockUsbSerial->sentMessages, "MXA01,02,03,04,05,00,00,00,00,00,00,50;"));
    radioMacroManagerTearDown();
}

void test_mxr_reply_uses_two_digit_id(void)
{
    radioMacroManagerSetUp();
    auto &macroStorage = registerMxHandlerWithRamStorage();

    storage::MacroDefinition macro{};
    std::strncpy(macro.name, "top", storage::kMacroNameMaxLength - 1);
    std::strncpy(macro.command, "MD2", storage::kMacroCommandMaxLength - 1);
    TEST_ASSERT_EQUAL(ESP_OK, macroStorage.setMacro(kHighestMacroId, macro));

    TEST_ASSERT_TRUE(catHandler->parseMessage("MXR50;"));
    TEST_ASSERT_TRUE(catHandler->parseMessage("MXR49;")); // not among the built-in defaults (01-05)
    TEST_ASSERT_TRUE(wasSent(mockUsbSerial->sentMessages, "MXR50,top,MD2;"));
    TEST_ASSERT_TRUE(wasSent(mockUsbSerial->sentMessages, "MXR49,,;"));
    radioMacroManagerTearDown();
}

// =============================================================================
// MX changes: the display is told in the frames it reads as answers
// =============================================================================

static std::unique_ptr<MockSerialHandler> mockDisplaySerial;

static storage::MacroStorage &registerMxHandlerWithDisplay()
{
    mockDisplaySerial = std::make_unique<MockSerialHandler>();
    radioManager->setDisplaySerial(mockDisplaySerial.get());
    return registerMxHandlerWithRamStorage();
}

static void tearDownWithDisplay()
{
    radioManager->setDisplaySerial(nullptr);
    radioMacroManagerTearDown();
    mockDisplaySerial.reset();
}

// Dispatches one frame from source and returns everything the display got for it.
static std::string displayFramesAfter(const radio::CommandSource source, const std::string_view frame)
{
    CATHandler handler(*commandDispatcher, *radioManager, *mockRadioSerial, *mockUsbSerial, source);
    mockDisplaySerial->clearSentMessages();
    handler.parseMessage(frame);
    std::string frames;
    for (const std::string &sent : mockDisplaySerial->sentMessages) {
        frames += sent;
    }
    return frames;
}

void test_mx_change_is_announced_to_display_once(void)
{
    using enum radio::CommandSource;
    for (const auto source : {UsbCdc0, UsbCdc1, Tcp0, Tcp1, Panel, Macro}) {
        const char *name = radio::RadioCommand::sourceName(source).data();
        radioMacroManagerSetUp();
        registerMxHandlerWithDisplay();

        TEST_ASSERT_EQUAL_STRING_MESSAGE("MXR07,40M FT8,FA00007074000|MD2;",
                                         displayFramesAfter(source, "MXW07,40M FT8,FA00007074000|MD2;").c_str(), name);
        TEST_ASSERT_EQUAL_STRING_MESSAGE("MXA3,07;", displayFramesAfter(source, "MXA3,07;").c_str(), name);
        TEST_ASSERT_EQUAL_STRING_MESSAGE("MXA10,07;", displayFramesAfter(source, "MXA10,07;").c_str(), name);
        // Macro 07 was on slots 3 and 10: the delete empties both.
        TEST_ASSERT_EQUAL_STRING_MESSAGE("MXD07;MXA01,02,00,04,05,00,00,00,00,00,00,00;",
                                         displayFramesAfter(source, "MXD07;").c_str(), name);
        tearDownWithDisplay();
    }
}

void test_mx_change_from_display_is_only_acknowledged(void)
{
    radioMacroManagerSetUp();
    registerMxHandlerWithDisplay();

    constexpr auto kDisplay = radio::CommandSource::Display;
    TEST_ASSERT_EQUAL_STRING("MXW07;", displayFramesAfter(kDisplay, "MXW07,40M FT8,FA00007074000|MD2;").c_str());
    TEST_ASSERT_EQUAL_STRING("MXA3,07;", displayFramesAfter(kDisplay, "MXA3,07;").c_str());
    TEST_ASSERT_EQUAL_STRING("MXD07;", displayFramesAfter(kDisplay, "MXD07;").c_str());
    TEST_ASSERT_TRUE(mockUsbSerial->sentMessages.empty());
    tearDownWithDisplay();
}

void test_mx_failed_change_and_query_are_not_announced(void)
{
    radioMacroManagerSetUp();
    registerMxHandlerWithDisplay();

    constexpr auto kPc = radio::CommandSource::UsbCdc0;
    const std::string longName(storage::kMacroNameMaxLength, 'N');
    for (const std::string &frame :
         {std::string("MXW51,top,MD2;"), std::string("MXW07,no commands;"), "MXW07," + longName + ",MD2;",
          std::string("MXA13,05;"), std::string("MXD51;"), std::string("MXR01;"), std::string("MXA;")}) {
        TEST_ASSERT_EQUAL_STRING_MESSAGE("", displayFramesAfter(kPc, frame).c_str(), frame.c_str());
    }
    tearDownWithDisplay();
}

void test_mx_change_without_storage_is_not_announced(void)
{
    radioMacroManagerSetUp();
    mockDisplaySerial = std::make_unique<MockSerialHandler>();
    radioManager->setDisplaySerial(mockDisplaySerial.get());
    commandDispatcher->registerHandler(std::make_unique<MXCommandHandler>(radioManager->getMacroStorage()));

    constexpr auto kPc = radio::CommandSource::UsbCdc0;
    TEST_ASSERT_EQUAL_STRING("", displayFramesAfter(kPc, "MXW07,40M FT8,MD2;").c_str());
    TEST_ASSERT_EQUAL_STRING("", displayFramesAfter(kPc, "MXA3,05;").c_str());
    TEST_ASSERT_EQUAL_STRING("", displayFramesAfter(kPc, "MXD05;").c_str());
    TEST_ASSERT_TRUE(mockUsbSerial->sentMessages.empty());
    tearDownWithDisplay();
}

void test_mx_change_is_not_announced_while_uide0(void)
{
    radioMacroManagerSetUp();
    registerMxHandlerWithDisplay();
    radioManager->setDisplayCommunicationEnabled(false);

    constexpr auto kPc = radio::CommandSource::Tcp0;
    TEST_ASSERT_EQUAL_STRING("", displayFramesAfter(kPc, "MXW07,40M FT8,MD2;").c_str());
    TEST_ASSERT_EQUAL_STRING("", displayFramesAfter(kPc, "MXA3,07;").c_str());
    TEST_ASSERT_EQUAL_STRING("", displayFramesAfter(kPc, "MXD07;").c_str());
    tearDownWithDisplay();
}

void test_mx_pc_answers_do_not_change_with_display(void)
{
    radioMacroManagerSetUp();
    registerMxHandlerWithDisplay();

    for (const auto *frame : {"MXW07,40M FT8,FA00007074000|MD2;", "MXR07;", "MXA3,07;", "MXD07;", "MXA;"}) {
        catHandler->parseMessage(frame);
    }
    const std::vector<std::string> expected = {"MXW07;", "MXR07,40M FT8,FA00007074000|MD2;", "MXA3,07;", "MXD07;",
                                               "MXA01,02,00,04,05,00,00,00,00,00,00,00;"};
    TEST_ASSERT_TRUE(expected == mockUsbSerial->sentMessages);
    tearDownWithDisplay();
}

void test_mx_longest_announcement_fits_display_frame(void)
{
    radioMacroManagerSetUp();
    registerMxHandlerWithDisplay();

    constexpr size_t kDisplayFrameMax = 103; // the display drops longer frames
    const std::string texts = "07," + std::string(storage::kMacroNameMaxLength - 1, 'N') + "," +
                              std::string(storage::kMacroCommandMaxLength - 1, 'C') + ";";
    const std::string sent = displayFramesAfter(radio::CommandSource::Tcp0, "MXW" + texts);
    TEST_ASSERT_EQUAL_STRING(("MXR" + texts).c_str(), sent.c_str());
    TEST_ASSERT_LESS_OR_EQUAL(kDisplayFrameMax, sent.size());
    tearDownWithDisplay();
}

extern "C" void run_radio_macro_manager_tests(void)
{
    RUN_TEST(test_transverter_macro_enable);
    RUN_TEST(test_transverter_macro_disable);
    RUN_TEST(test_transverter_macro_skips_amp_menus_already_at_target);
    RUN_TEST(test_mxe_parse_accepts_valid_slots);
    RUN_TEST(test_mxe_parse_rejects_malformed_slots);
    RUN_TEST(test_macro_blob_current_round_trip);
    RUN_TEST(test_macro_blob_legacy_is_migrated);
    RUN_TEST(test_macro_blob_unrecognised_is_rejected);
    RUN_TEST(test_macro_blob_decode_sanitizes_payload);
    RUN_TEST(test_macro_storage_ram_only_writes_are_visible_immediately);
    RUN_TEST(test_execute_slot_async_rejects_invalid_slot);
    RUN_TEST(test_macro_cannot_requeue_itself);
    RUN_TEST(test_mxa_query_lists_every_slot_as_two_digits);
    RUN_TEST(test_mxr_reply_uses_two_digit_id);
    RUN_TEST(test_mx_change_is_announced_to_display_once);
    RUN_TEST(test_mx_change_from_display_is_only_acknowledged);
    RUN_TEST(test_mx_failed_change_and_query_are_not_announced);
    RUN_TEST(test_mx_change_without_storage_is_not_announced);
    RUN_TEST(test_mx_change_is_not_announced_while_uide0);
    RUN_TEST(test_mx_pc_answers_do_not_change_with_display);
    RUN_TEST(test_mx_longest_announcement_fits_display_frame);
}
