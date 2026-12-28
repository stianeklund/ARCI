#include "ControlLease.h"
#include "TransmitOwnership.h"
#include "unity.h"

using radio::CommandSource;
using radio::ControlLease;
using radio::TransmitMode;
using radio::TransmitOwnership;

namespace {

// Unity 64-bit asserts are disabled in this build, so uint64_t values are compared
// with TEST_ASSERT_TRUE. Times well above zero so "before activation" readings stay positive.
constexpr uint64_t T0 = 100'000'000;
constexpr uint64_t SECOND_US = 1'000'000;
constexpr uint64_t DEFAULT_LIMIT_US = TransmitOwnership::DEFAULT_LIMIT_S * SECOND_US;

// --- TransmitOwnership ---

void test_ownership_starts_idle()
{
    const TransmitOwnership tx;
    const auto snap = tx.snapshot();
    TEST_ASSERT_FALSE(tx.isTransmitting());
    TEST_ASSERT_FALSE(snap.transmitting);
    TEST_ASSERT_FALSE(snap.owner.has_value());
    TEST_ASSERT_TRUE(snap.mode == TransmitMode::Send);
    TEST_ASSERT_TRUE(snap.sinceUs == 0);
}

void test_ownership_acquire_sets_owner_mode_and_time()
{
    TransmitOwnership tx;
    TEST_ASSERT_TRUE(tx.tryAcquire(CommandSource::UsbCdc0, T0, TransmitMode::Tune));
    const auto snap = tx.snapshot();
    TEST_ASSERT_TRUE(tx.isTransmitting());
    TEST_ASSERT_TRUE(snap.owner == CommandSource::UsbCdc0);
    TEST_ASSERT_TRUE(snap.mode == TransmitMode::Tune);
    TEST_ASSERT_TRUE(snap.sinceUs == T0);
}

void test_ownership_acquire_without_mode_defaults_to_send()
{
    TransmitOwnership tx;
    TEST_ASSERT_TRUE(tx.tryAcquire(CommandSource::UsbCdc0, T0));
    TEST_ASSERT_TRUE(tx.snapshot().mode == TransmitMode::Send);
}

void test_ownership_same_owner_reacquire_keeps_time()
{
    TransmitOwnership tx;
    TEST_ASSERT_TRUE(tx.tryAcquire(CommandSource::UsbCdc0, T0, TransmitMode::Tune));
    TEST_ASSERT_TRUE(tx.tryAcquire(CommandSource::UsbCdc0, T0 + 5'000'000));
    auto snap = tx.snapshot();
    TEST_ASSERT_TRUE(snap.sinceUs == T0);
    TEST_ASSERT_TRUE_MESSAGE(snap.mode == TransmitMode::Tune, "re-acquire without a mode keeps the mode");

    TEST_ASSERT_TRUE(tx.tryAcquire(CommandSource::UsbCdc0, T0 + 6'000'000, TransmitMode::DataSend));
    snap = tx.snapshot();
    TEST_ASSERT_TRUE(snap.sinceUs == T0);
    TEST_ASSERT_TRUE(snap.mode == TransmitMode::DataSend);
}

void test_ownership_other_source_denied_until_timeout()
{
    TransmitOwnership tx;
    TEST_ASSERT_TRUE(tx.tryAcquire(CommandSource::UsbCdc0, T0));
    TEST_ASSERT_FALSE(tx.tryAcquire(CommandSource::Tcp0, T0 + DEFAULT_LIMIT_US));
    TEST_ASSERT_TRUE(tx.owner() == CommandSource::UsbCdc0);

    const uint64_t later = T0 + DEFAULT_LIMIT_US + 1;
    TEST_ASSERT_TRUE(tx.tryAcquire(CommandSource::Tcp0, later));
    TEST_ASSERT_TRUE(tx.owner() == CommandSource::Tcp0);
    TEST_ASSERT_TRUE(tx.snapshot().sinceUs == later);
}

void test_ownership_release_only_by_owner()
{
    TransmitOwnership tx;
    TEST_ASSERT_TRUE(tx.tryAcquire(CommandSource::UsbCdc0, T0));
    TEST_ASSERT_FALSE(tx.release(CommandSource::Tcp0));
    TEST_ASSERT_TRUE(tx.isTransmitting());
    TEST_ASSERT_TRUE(tx.release(CommandSource::UsbCdc0));

    const auto snap = tx.snapshot();
    TEST_ASSERT_FALSE(snap.transmitting);
    TEST_ASSERT_FALSE(snap.owner.has_value());
    TEST_ASSERT_TRUE(snap.mode == TransmitMode::Send);
    TEST_ASSERT_TRUE(snap.sinceUs == 0);
    TEST_ASSERT_FALSE_MESSAGE(tx.release(CommandSource::UsbCdc0), "release when idle is a no-op");
}

void test_ownership_force_release()
{
    TransmitOwnership tx;
    TEST_ASSERT_FALSE_MESSAGE(tx.forceRelease(), "nothing to release when idle");
    TEST_ASSERT_TRUE(tx.tryAcquire(CommandSource::Panel, T0));
    TEST_ASSERT_TRUE(tx.forceRelease());
    TEST_ASSERT_FALSE(tx.isTransmitting());
    TEST_ASSERT_FALSE(tx.owner().has_value());
}

void test_ownership_radio_tx_without_owner_goes_to_remote()
{
    TransmitOwnership tx;
    tx.onRadioReportedTx(T0);
    const auto snap = tx.snapshot();
    TEST_ASSERT_TRUE(snap.transmitting);
    TEST_ASSERT_TRUE(snap.owner == CommandSource::Remote);
    TEST_ASSERT_TRUE(snap.mode == TransmitMode::Send);
    TEST_ASSERT_TRUE(snap.sinceUs == T0);
}

void test_ownership_radio_tx_keeps_existing_owner()
{
    TransmitOwnership tx;
    TEST_ASSERT_TRUE(tx.tryAcquire(CommandSource::UsbCdc0, T0, TransmitMode::Tune));
    tx.onRadioReportedTx(T0 + 2'000'000);
    const auto snap = tx.snapshot();
    TEST_ASSERT_TRUE(snap.owner == CommandSource::UsbCdc0);
    TEST_ASSERT_TRUE(snap.mode == TransmitMode::Tune);
    TEST_ASSERT_TRUE_MESSAGE(snap.sinceUs == T0, "a radio confirmation must not restart the timeout");
}

void test_ownership_radio_rx_reports_and_clears()
{
    TransmitOwnership tx;
    auto report = tx.onRadioReportedRx();
    TEST_ASSERT_FALSE(report.wasTransmitting);
    TEST_ASSERT_FALSE(report.previousOwner.has_value());

    TEST_ASSERT_TRUE(tx.tryAcquire(CommandSource::Tcp1, T0));
    report = tx.onRadioReportedRx();
    TEST_ASSERT_TRUE(report.wasTransmitting);
    TEST_ASSERT_TRUE(report.previousOwner == CommandSource::Tcp1);
    TEST_ASSERT_FALSE(tx.isTransmitting());
    TEST_ASSERT_FALSE(tx.owner().has_value());
}

void test_ownership_timeout_boundaries()
{
    TransmitOwnership tx;
    TEST_ASSERT_FALSE_MESSAGE(tx.isTimedOut(T0 + DEFAULT_LIMIT_US * 10), "idle never times out");

    TEST_ASSERT_TRUE(tx.tryAcquire(CommandSource::UsbCdc0, T0));
    TEST_ASSERT_FALSE(tx.isTimedOut(T0));
    TEST_ASSERT_FALSE(tx.isTimedOut(T0 + DEFAULT_LIMIT_US));
    TEST_ASSERT_TRUE(tx.isTimedOut(T0 + DEFAULT_LIMIT_US + 1));
    TEST_ASSERT_FALSE_MESSAGE(tx.isTimedOut(T0 - 1), "a clock reading older than the activation must not wrap");
}

void test_ownership_keyed_at_the_radio_lasts_while_reported()
{
    TransmitOwnership tx;
    constexpr uint64_t POLL_US = 500'000;
    uint64_t now = T0;
    for (; now < T0 + TransmitOwnership::SILENT_RADIO_LIMIT_US * 4; now += POLL_US) {
        tx.onRadioReportedTx(now);
        TEST_ASSERT_FALSE(tx.isTimedOut(now + POLL_US));
    }
    const uint64_t last = now - POLL_US;
    TEST_ASSERT_FALSE(tx.isTimedOut(last + TransmitOwnership::SILENT_RADIO_LIMIT_US));
    TEST_ASSERT_TRUE_MESSAGE(tx.isTimedOut(last + TransmitOwnership::SILENT_RADIO_LIMIT_US + 1), "the radio is silent");
    TEST_ASSERT_TRUE(tx.snapshot().sinceUs == T0);
}

void test_ownership_commanded_tx_is_limited_whatever_the_radio_reports()
{
    TransmitOwnership tx;
    const uint64_t end = T0 + DEFAULT_LIMIT_US + 1;
    TEST_ASSERT_TRUE(tx.tryAcquire(CommandSource::Panel, T0));
    tx.onRadioSentTx(T0 + 100'000, TransmitMode::Send); // The radio echoes our TX0;
    TEST_ASSERT_TRUE(tx.owner() == CommandSource::Remote);
    TEST_ASSERT_TRUE_MESSAGE(tx.snapshot().sinceUs == T0, "the echo must not restart the timeout");
    tx.onRadioReportedTx(end);
    TEST_ASSERT_TRUE(tx.isTimedOut(end));

    // Released here, but RX; got lost: the radio still transmits, so it is limited again
    TEST_ASSERT_TRUE(tx.forceRelease());
    tx.onRadioReportedTx(end);
    TEST_ASSERT_FALSE(tx.isTimedOut(end));
    const uint64_t second_end = end + DEFAULT_LIMIT_US + 1;
    tx.onRadioReportedTx(second_end);
    TEST_ASSERT_TRUE(tx.isTimedOut(second_end));

    // After RX from the radio the next one keyed at the radio is not ours
    tx.onRadioReportedRx();
    tx.onRadioSentTx(second_end, TransmitMode::Send);
    const uint64_t later = second_end + DEFAULT_LIMIT_US * 2;
    tx.onRadioReportedTx(later);
    TEST_ASSERT_FALSE(tx.isTimedOut(later));
}

void test_ownership_limit_defaults_to_30_s_and_is_bounded()
{
    TransmitOwnership tx;
    TEST_ASSERT_EQUAL_UINT32(30, tx.commandedLimitSeconds());

    TEST_ASSERT_TRUE(tx.setCommandedLimitSeconds(600));
    TEST_ASSERT_EQUAL_UINT32(600, tx.commandedLimitSeconds());
    TEST_ASSERT_FALSE(tx.setCommandedLimitSeconds(29));
    TEST_ASSERT_FALSE(tx.setCommandedLimitSeconds(601));
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(600, tx.commandedLimitSeconds(), "a refused value changes nothing");
    TEST_ASSERT_TRUE(tx.setCommandedLimitSeconds(30));
    TEST_ASSERT_EQUAL_UINT32(30, tx.commandedLimitSeconds());
}

void test_ownership_set_limit_applies_to_send_and_data_send()
{
    constexpr uint64_t LIMIT_US = 180 * SECOND_US;
    for (const TransmitMode mode : {TransmitMode::Send, TransmitMode::DataSend}) {
        TransmitOwnership tx;
        TEST_ASSERT_TRUE(tx.setCommandedLimitSeconds(180));
        TEST_ASSERT_TRUE(tx.tryAcquire(CommandSource::Panel, T0, mode));
        tx.onRadioSentTx(T0 + 100'000, mode); // The radio echoes our TXn;
        tx.onRadioReportedTx(T0 + LIMIT_US); // It answers the IF; poll all the time
        TEST_ASSERT_FALSE(tx.isTimedOut(T0 + LIMIT_US));
        TEST_ASSERT_FALSE_MESSAGE(tx.tryAcquire(CommandSource::UsbCdc0, T0 + LIMIT_US), "not timed out yet");
        TEST_ASSERT_TRUE(tx.isTimedOut(T0 + LIMIT_US + 1));
    }
}

void test_ownership_limit_changed_on_air_counts_from_the_start()
{
    TransmitOwnership tx;
    TEST_ASSERT_TRUE(tx.tryAcquire(CommandSource::UsbCdc0, T0));
    TEST_ASSERT_TRUE(tx.setCommandedLimitSeconds(600));
    tx.onRadioReportedTx(T0 + 600 * SECOND_US);
    TEST_ASSERT_FALSE(tx.isTimedOut(T0 + 600 * SECOND_US));
    TEST_ASSERT_TRUE(tx.isTimedOut(T0 + 600 * SECOND_US + 1));

    TEST_ASSERT_TRUE(tx.setCommandedLimitSeconds(60));
    TEST_ASSERT_FALSE(tx.isTimedOut(T0 + 60 * SECOND_US));
    TEST_ASSERT_TRUE(tx.isTimedOut(T0 + 60 * SECOND_US + 1));
}

void test_ownership_tune_keeps_its_limit()
{
    TransmitOwnership tx;
    TEST_ASSERT_TRUE(tx.setCommandedLimitSeconds(600));
    TEST_ASSERT_TRUE(tx.tryAcquire(CommandSource::Panel, T0, TransmitMode::Tune));
    tx.onRadioReportedTx(T0 + TransmitOwnership::FIXED_LIMIT_US);
    TEST_ASSERT_FALSE(tx.isTimedOut(T0 + TransmitOwnership::FIXED_LIMIT_US));
    TEST_ASSERT_TRUE(tx.isTimedOut(T0 + TransmitOwnership::FIXED_LIMIT_US + 1));
}

void test_ownership_silent_radio_ends_a_commanded_tx_early()
{
    TransmitOwnership tx;
    TEST_ASSERT_TRUE(tx.setCommandedLimitSeconds(600));
    TEST_ASSERT_TRUE(tx.tryAcquire(CommandSource::Panel, T0));
    TEST_ASSERT_FALSE(tx.isTimedOut(T0 + TransmitOwnership::SILENT_RADIO_LIMIT_US));
    TEST_ASSERT_TRUE_MESSAGE(tx.isTimedOut(T0 + TransmitOwnership::SILENT_RADIO_LIMIT_US + 1), "never reported");

    const uint64_t last = T0 + 100 * SECOND_US;
    tx.onRadioReportedTx(last);
    TEST_ASSERT_FALSE(tx.isTimedOut(last + TransmitOwnership::SILENT_RADIO_LIMIT_US));
    TEST_ASSERT_TRUE(tx.isTimedOut(last + TransmitOwnership::SILENT_RADIO_LIMIT_US + 1));
}

void test_ownership_tx_that_comes_back_gets_the_fixed_limit()
{
    TransmitOwnership tx;
    TEST_ASSERT_TRUE(tx.setCommandedLimitSeconds(600));
    TEST_ASSERT_TRUE(tx.tryAcquire(CommandSource::Panel, T0));
    TEST_ASSERT_TRUE(tx.forceRelease()); // RX; is lost
    const uint64_t back = T0 + 40 * SECOND_US;
    tx.onRadioReportedTx(back);
    const uint64_t end = back + TransmitOwnership::FIXED_LIMIT_US;
    tx.onRadioReportedTx(end);
    TEST_ASSERT_FALSE(tx.isTimedOut(end));
    TEST_ASSERT_TRUE(tx.isTimedOut(end + 1));

    // A new command gets the whole limit
    tx.onRadioReportedRx();
    TEST_ASSERT_TRUE(tx.tryAcquire(CommandSource::Panel, end));
    tx.onRadioSentTx(end + 100'000, TransmitMode::Send);
    tx.onRadioReportedTx(end + 599 * SECOND_US);
    TEST_ASSERT_FALSE(tx.isTimedOut(end + 600 * SECOND_US));
    TEST_ASSERT_TRUE(tx.isTimedOut(end + 600 * SECOND_US + 1));
}

void test_ownership_set_limit_leaves_tx_keyed_at_the_radio()
{
    TransmitOwnership tx;
    TEST_ASSERT_TRUE(tx.setCommandedLimitSeconds(600));
    tx.onRadioReportedTx(T0);
    TEST_ASSERT_FALSE(tx.isTimedOut(T0 + TransmitOwnership::SILENT_RADIO_LIMIT_US));
    TEST_ASSERT_TRUE(tx.isTimedOut(T0 + TransmitOwnership::SILENT_RADIO_LIMIT_US + 1));
}

void test_ownership_confirmed_by_fresh_reports_only()
{
    TransmitOwnership tx;
    TEST_ASSERT_TRUE(tx.tryAcquire(CommandSource::UsbCdc0, T0));
    TEST_ASSERT_FALSE_MESSAGE(tx.isConfirmedByRadio(T0), "our own command is no report");
    tx.onRadioReportedTx(T0 + 1);
    TEST_ASSERT_TRUE(tx.isConfirmedByRadio(T0)); // The clock was read before the report
    TEST_ASSERT_TRUE(tx.isConfirmedByRadio(T0 + 1 + TransmitOwnership::REPORT_FRESH_US));
    TEST_ASSERT_FALSE(tx.isConfirmedByRadio(T0 + 2 + TransmitOwnership::REPORT_FRESH_US));
    tx.onRadioReportedRx();
    TEST_ASSERT_FALSE(tx.isConfirmedByRadio(T0 + 1));
}

void test_ownership_owner_exists_exactly_while_transmitting()
{
    TransmitOwnership tx;
    const auto consistent = [&tx] {
        const auto snap = tx.snapshot();
        return snap.transmitting == snap.owner.has_value() && snap.transmitting == tx.isTransmitting();
    };

    TEST_ASSERT_TRUE(consistent());
    tx.onRadioReportedTx(T0);
    TEST_ASSERT_TRUE(consistent());
    TEST_ASSERT_FALSE(tx.tryAcquire(CommandSource::UsbCdc0, T0 + 1));
    TEST_ASSERT_TRUE(consistent());
    TEST_ASSERT_FALSE(tx.release(CommandSource::UsbCdc0));
    TEST_ASSERT_TRUE(consistent());
    tx.onRadioReportedRx();
    TEST_ASSERT_TRUE(consistent());
    tx.onRadioReportedRx();
    TEST_ASSERT_TRUE(consistent());
    TEST_ASSERT_TRUE(tx.tryAcquire(CommandSource::Panel, T0 + 2));
    TEST_ASSERT_TRUE(consistent());
    tx.forceRelease();
    TEST_ASSERT_TRUE(consistent());
}

void test_source_log_id()
{
    TEST_ASSERT_EQUAL(-1, radio::sourceLogId(std::nullopt));
    TEST_ASSERT_EQUAL(static_cast<int>(CommandSource::Remote), radio::sourceLogId(CommandSource::Remote));
}

// --- ControlLease ---

void test_lease_free_lease_is_granted()
{
    ControlLease lease;
    TEST_ASSERT_FALSE(lease.owner().has_value());
    TEST_ASSERT_TRUE(lease.tryAcquire(CommandSource::UsbCdc0, 1, T0));
    TEST_ASSERT_TRUE(lease.owner() == CommandSource::UsbCdc0);
}

void test_lease_owner_refreshes()
{
    ControlLease lease;
    TEST_ASSERT_TRUE(lease.tryAcquire(CommandSource::Panel, 1, T0));
    // Refresh just before expiry pushes the expiry out by a full duration.
    TEST_ASSERT_TRUE(lease.tryAcquire(CommandSource::Panel, 1, T0 + ControlLease::DEFAULT_DURATION_US - 1));
    TEST_ASSERT_FALSE(lease.tryAcquire(CommandSource::UsbCdc0, 1, T0 + ControlLease::DEFAULT_DURATION_US + 1));
    TEST_ASSERT_TRUE(lease.owner() == CommandSource::Panel);
}

void test_lease_lower_priority_waits_for_expiry()
{
    ControlLease lease;
    TEST_ASSERT_TRUE(lease.tryAcquire(CommandSource::Panel, 2, T0));
    TEST_ASSERT_FALSE(lease.tryAcquire(CommandSource::UsbCdc0, 1, T0 + ControlLease::DEFAULT_DURATION_US - 1));
    TEST_ASSERT_TRUE(lease.tryAcquire(CommandSource::UsbCdc0, 1, T0 + ControlLease::DEFAULT_DURATION_US));
    TEST_ASSERT_TRUE(lease.owner() == CommandSource::UsbCdc0);
}

void test_lease_higher_priority_takes_over()
{
    ControlLease lease;
    TEST_ASSERT_TRUE(lease.tryAcquire(CommandSource::UsbCdc0, 1, T0));
    TEST_ASSERT_TRUE(lease.tryAcquire(CommandSource::Panel, 2, T0 + 1));
    TEST_ASSERT_TRUE(lease.owner() == CommandSource::Panel);
}

void test_lease_equal_priority_only_near_expiry()
{
    ControlLease lease;
    TEST_ASSERT_TRUE(lease.tryAcquire(CommandSource::UsbCdc0, 1, T0));
    const uint64_t expiry = T0 + ControlLease::DEFAULT_DURATION_US;
    TEST_ASSERT_FALSE(lease.tryAcquire(CommandSource::Tcp0, 1, expiry - ControlLease::EQUAL_PRIORITY_GRACE_US - 1));
    TEST_ASSERT_TRUE(lease.owner() == CommandSource::UsbCdc0);
    TEST_ASSERT_TRUE(lease.tryAcquire(CommandSource::Tcp0, 1, expiry - ControlLease::EQUAL_PRIORITY_GRACE_US));
    TEST_ASSERT_TRUE(lease.owner() == CommandSource::Tcp0);
}

void test_lease_release_only_by_owner()
{
    ControlLease lease;
    TEST_ASSERT_TRUE(lease.tryAcquire(CommandSource::Panel, 2, T0));
    lease.release(CommandSource::UsbCdc0);
    TEST_ASSERT_TRUE(lease.owner() == CommandSource::Panel);
    lease.release(CommandSource::Panel);
    TEST_ASSERT_FALSE(lease.owner().has_value());
    TEST_ASSERT_TRUE_MESSAGE(lease.tryAcquire(CommandSource::UsbCdc0, 1, T0 + 1), "released lease is free at once");
}

void test_lease_force_release()
{
    ControlLease lease;
    TEST_ASSERT_TRUE(lease.tryAcquire(CommandSource::Panel, 2, T0));
    lease.forceRelease();
    TEST_ASSERT_FALSE(lease.owner().has_value());
    TEST_ASSERT_TRUE(lease.tryAcquire(CommandSource::UsbCdc0, 0, T0 + 1));
}

} // namespace

extern "C" void run_transmit_control_tests(void)
{
    RUN_TEST(test_ownership_starts_idle);
    RUN_TEST(test_ownership_acquire_sets_owner_mode_and_time);
    RUN_TEST(test_ownership_acquire_without_mode_defaults_to_send);
    RUN_TEST(test_ownership_same_owner_reacquire_keeps_time);
    RUN_TEST(test_ownership_other_source_denied_until_timeout);
    RUN_TEST(test_ownership_release_only_by_owner);
    RUN_TEST(test_ownership_force_release);
    RUN_TEST(test_ownership_radio_tx_without_owner_goes_to_remote);
    RUN_TEST(test_ownership_radio_tx_keeps_existing_owner);
    RUN_TEST(test_ownership_radio_rx_reports_and_clears);
    RUN_TEST(test_ownership_timeout_boundaries);
    RUN_TEST(test_ownership_keyed_at_the_radio_lasts_while_reported);
    RUN_TEST(test_ownership_commanded_tx_is_limited_whatever_the_radio_reports);
    RUN_TEST(test_ownership_limit_defaults_to_30_s_and_is_bounded);
    RUN_TEST(test_ownership_set_limit_applies_to_send_and_data_send);
    RUN_TEST(test_ownership_limit_changed_on_air_counts_from_the_start);
    RUN_TEST(test_ownership_tune_keeps_its_limit);
    RUN_TEST(test_ownership_silent_radio_ends_a_commanded_tx_early);
    RUN_TEST(test_ownership_tx_that_comes_back_gets_the_fixed_limit);
    RUN_TEST(test_ownership_set_limit_leaves_tx_keyed_at_the_radio);
    RUN_TEST(test_ownership_confirmed_by_fresh_reports_only);
    RUN_TEST(test_ownership_owner_exists_exactly_while_transmitting);
    RUN_TEST(test_source_log_id);
    RUN_TEST(test_lease_free_lease_is_granted);
    RUN_TEST(test_lease_owner_refreshes);
    RUN_TEST(test_lease_lower_priority_waits_for_expiry);
    RUN_TEST(test_lease_higher_priority_takes_over);
    RUN_TEST(test_lease_equal_priority_only_near_expiry);
    RUN_TEST(test_lease_release_only_by_owner);
    RUN_TEST(test_lease_force_release);
}
