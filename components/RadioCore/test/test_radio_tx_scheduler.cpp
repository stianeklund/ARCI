/**
 * @file test_radio_tx_scheduler.cpp
 * @brief LastRadioWrite (radio error attribution record) and the RadioTxScheduler
 *        inline write path.
 *
 * Unit-test builds never start the drainer (RadioTxScheduler::start), so every frame
 * is written inline under the wire lock. These tests cover what that path records for
 * error attribution: only frames the serial channel accepted.
 */

#include <memory>
#include <string>
#include "unity.h"
#include "test_hooks.h"
#include "../../SerialHandler/mock/include/MockSerialHandler.h"
#include "RadioState.h"
#include "RadioTxScheduler.h"

using radio::LastRadioWrite;
using radio::RadioTxScheduler;

namespace {
    // Heap: RadioState is large and cache-line aligned, and the scheduler holds the
    // static queue storage; keep both off the test task stack.
    struct SchedulerFixture {
        explicit SchedulerFixture(MockSerialHandler &serial)
            : state(std::make_unique<radio::RadioState>()),
              scheduler(std::make_unique<RadioTxScheduler>(serial, *state)) {}

        std::unique_ptr<radio::RadioState> state;
        std::unique_ptr<RadioTxScheduler> scheduler;
    };

    void test_last_radio_write_starts_empty() {
        const LastRadioWrite record;
        TEST_ASSERT_TRUE(record.frame().empty());
        TEST_ASSERT_TRUE(record.writeUs() == 0);
    }

    void test_last_radio_write_keeps_only_latest_frame() {
        LastRadioWrite record;
        record.record("FA00014070000;", 100);
        TEST_ASSERT_TRUE(record.frame() == "FA00014070000;");
        TEST_ASSERT_TRUE(record.writeUs() == 100);

        // A shorter frame leaves nothing of the longer one behind.
        record.record("SC;", 200);
        TEST_ASSERT_TRUE(record.frame() == "SC;");
        TEST_ASSERT_TRUE(record.writeUs() == 200);

        // A copy is a snapshot: later writes do not change it.
        const LastRadioWrite snapshot = record;
        record.record("PS;", 300);
        TEST_ASSERT_TRUE(snapshot.frame() == "SC;");
        TEST_ASSERT_TRUE(snapshot.writeUs() == 200);
    }

    void test_last_radio_write_truncates_to_capacity() {
        LastRadioWrite record;
        const std::string oversized(LastRadioWrite::FRAME_MAX + 16, 'X');
        record.record(oversized, 1);
        TEST_ASSERT_EQUAL_UINT32(LastRadioWrite::FRAME_MAX, record.frame().size());
    }

    void test_scheduler_records_each_inline_write() {
        MockSerialHandler serial;
        SchedulerFixture fixture(serial);

        TEST_ASSERT_TRUE(fixture.scheduler->send("SC;"));
        TEST_ASSERT_EQUAL(1, serial.sentMessages.size());
        const LastRadioWrite afterSend = fixture.scheduler->lastWrite();
        TEST_ASSERT_TRUE(afterSend.frame() == "SC;");
        TEST_ASSERT_TRUE(afterSend.writeUs() > 0);

        TEST_ASSERT_TRUE(fixture.scheduler->sendUrgent("RX;"));
        TEST_ASSERT_TRUE(fixture.scheduler->lastWrite().frame() == "RX;");
        TEST_ASSERT_TRUE(fixture.scheduler->lastWrite().writeUs() >= afterSend.writeUs());
    }

    // Rejected and power-off-suppressed frames never reach the radio, so they must not
    // take the blame for a radio error.
    void test_scheduler_does_not_record_unsent_frames() {
        MockSerialHandler serial;
        SchedulerFixture fixture(serial);

        TEST_ASSERT_FALSE(fixture.scheduler->send("FA"));
        TEST_ASSERT_TRUE(fixture.scheduler->lastWrite().frame().empty());

        fixture.state->powerOffRequestTime.store(1);
        TEST_ASSERT_TRUE(fixture.scheduler->send("FA;")); // suppressed is policy, not failure
        TEST_ASSERT_TRUE(serial.sentMessages.empty());
        TEST_ASSERT_TRUE(fixture.scheduler->lastWrite().frame().empty());

        TEST_ASSERT_TRUE(fixture.scheduler->send("PS0;")); // allowed through the gate
        TEST_ASSERT_TRUE(fixture.scheduler->lastWrite().frame() == "PS0;");
    }

    // A write the serial channel refused did not reach the radio either.
    void test_scheduler_does_not_record_failed_write() {
        ErrorMockSerialHandler serial;
        SchedulerFixture fixture(serial);

        TEST_ASSERT_FALSE(fixture.scheduler->sendUrgent("RX;")); // real delivery signal
        TEST_ASSERT_TRUE(fixture.scheduler->send("FA;"));        // fire-and-forget
        TEST_ASSERT_TRUE(fixture.scheduler->lastWrite().frame().empty());
    }
} // namespace

extern "C" void run_radio_tx_scheduler_tests(void) {
    RUN_TEST(test_last_radio_write_starts_empty);
    RUN_TEST(test_last_radio_write_keeps_only_latest_frame);
    RUN_TEST(test_last_radio_write_truncates_to_capacity);
    RUN_TEST(test_scheduler_records_each_inline_write);
    RUN_TEST(test_scheduler_does_not_record_unsent_frames);
    RUN_TEST(test_scheduler_does_not_record_failed_write);
}
