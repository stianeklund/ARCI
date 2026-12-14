#include "AiMode.h"
#include "CatPort.h"
#include "CatPortSessions.h"
#include "unity.h"

using radio::AiMode;
using radio::CatPort;
using radio::CatPortSessions;
using radio::CommandSource;

namespace {

void test_every_cat_port_maps_to_its_source_and_back()
{
    for (const CatPort port : radio::ALL_CAT_PORTS) {
        TEST_ASSERT_TRUE(radio::toCatPort(radio::toCommandSource(port)) == port);
    }
    TEST_ASSERT_TRUE(radio::toCommandSource(CatPort::Tcp1) == CommandSource::Tcp1);
    TEST_ASSERT_TRUE(radio::toCommandSource(CatPort::Display) == CommandSource::Display);
}

void test_radio_panel_and_macro_are_not_cat_ports()
{
    TEST_ASSERT_FALSE(radio::toCatPort(CommandSource::Remote).has_value());
    TEST_ASSERT_FALSE(radio::toCatPort(CommandSource::Panel).has_value());
    TEST_ASSERT_FALSE(radio::toCatPort(CommandSource::Macro).has_value());
}

void test_ai_mode_accepts_only_spec_values()
{
    TEST_ASSERT_TRUE(radio::toAiMode(0) == AiMode::Off);
    TEST_ASSERT_TRUE(radio::toAiMode(2) == AiMode::On);
    TEST_ASSERT_TRUE(radio::toAiMode(4) == AiMode::BackupOn);
    for (const int invalid : {-1, 1, 3, 5, 9}) {
        TEST_ASSERT_FALSE(radio::toAiMode(invalid).has_value());
    }
    TEST_ASSERT_EQUAL(4, radio::aiModeValue(AiMode::BackupOn));
}

void test_only_ai2_and_ai4_send_auto_information()
{
    TEST_ASSERT_FALSE(radio::sendsAutoInformation(AiMode::Off));
    TEST_ASSERT_TRUE(radio::sendsAutoInformation(AiMode::On));
    TEST_ASSERT_TRUE(radio::sendsAutoInformation(AiMode::BackupOn));
}

void test_sessions_start_with_display_in_ai2_and_clients_in_ai0()
{
    const CatPortSessions sessions;
    TEST_ASSERT_TRUE(sessions.aiMode(CatPort::UsbCdc0) == AiMode::Off);
    TEST_ASSERT_TRUE(sessions.aiMode(CatPort::UsbCdc1) == AiMode::Off);
    TEST_ASSERT_TRUE(sessions.aiMode(CatPort::Tcp0) == AiMode::Off);
    TEST_ASSERT_TRUE(sessions.aiMode(CatPort::Tcp1) == AiMode::Off);
    TEST_ASSERT_TRUE(sessions.aiMode(CatPort::Display) == AiMode::On);
}

void test_sessions_are_independent()
{
    CatPortSessions sessions;
    sessions[CatPort::Tcp1].aiMode.store(AiMode::BackupOn);
    sessions[CatPort::UsbCdc1].forward.localQueryTracker.recordQuery("IF", 1'000);

    TEST_ASSERT_TRUE(sessions.aiMode(CatPort::Tcp1) == AiMode::BackupOn);
    TEST_ASSERT_TRUE(sessions.aiMode(CatPort::Tcp0) == AiMode::Off);
    TEST_ASSERT_TRUE(sessions[CatPort::UsbCdc1].forward.localQueryTracker.wasRecentlyQueried("IF", 2'000));
    TEST_ASSERT_FALSE(sessions[CatPort::UsbCdc0].forward.localQueryTracker.wasRecentlyQueried("IF", 2'000));
}

} // namespace

extern "C" void run_cat_ports_tests(void)
{
    RUN_TEST(test_every_cat_port_maps_to_its_source_and_back);
    RUN_TEST(test_radio_panel_and_macro_are_not_cat_ports);
    RUN_TEST(test_ai_mode_accepts_only_spec_values);
    RUN_TEST(test_only_ai2_and_ai4_send_auto_information);
    RUN_TEST(test_sessions_start_with_display_in_ai2_and_clients_in_ai0);
    RUN_TEST(test_sessions_are_independent);
}
