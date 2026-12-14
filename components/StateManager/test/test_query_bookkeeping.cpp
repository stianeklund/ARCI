#include "PendingVfoSet.h"
#include "QueryBookkeeping.h"
#include "unity.h"

using radio::CommandTimestampTable;
using radio::PendingVfoSet;
using radio::RadioQueryLog;
using AnswerCheck = radio::PendingVfoSet::AnswerCheck;

namespace {

// Unity 64-bit asserts are disabled in this build, so uint64_t values are compared
// with TEST_ASSERT_TRUE.
constexpr uint64_t T0 = 100'000'000;
constexpr uint64_t HZ = 14'074'000;

// --- PendingVfoSet ---

void test_pending_set_without_mark_is_not_pending()
{
    PendingVfoSet set;
    TEST_ASSERT_TRUE(set.checkAnswer(HZ, T0) == AnswerCheck::NotPending);
}

void test_pending_set_matching_answer_confirms_and_clears()
{
    PendingVfoSet set;
    set.mark(HZ, T0);
    TEST_ASSERT_TRUE(set.pending.load());
    TEST_ASSERT_TRUE(set.checkAnswer(HZ, T0 + 1'000) == AnswerCheck::Confirmed);
    TEST_ASSERT_FALSE(set.pending.load());
    TEST_ASSERT_TRUE(set.sinceUs.load() == 0);
    TEST_ASSERT_TRUE(set.valueHz.load() == 0);
}

void test_pending_set_mismatch_inside_window_is_stale_and_stays_pending()
{
    PendingVfoSet set;
    set.mark(HZ, T0);
    const uint64_t lastInside = T0 + PendingVfoSet::CONFIRM_WINDOW_US - 1;
    TEST_ASSERT_TRUE(set.checkAnswer(HZ - 1'000, lastInside) == AnswerCheck::Stale);
    TEST_ASSERT_TRUE(set.pending.load());
    TEST_ASSERT_TRUE(set.valueHz.load() == HZ);
}

void test_pending_set_window_elapsed_times_out_and_clears()
{
    PendingVfoSet set;
    set.mark(HZ, T0);
    const uint64_t windowEnd = T0 + PendingVfoSet::CONFIRM_WINDOW_US;
    TEST_ASSERT_TRUE(set.checkAnswer(HZ - 1'000, windowEnd) == AnswerCheck::TimedOut);
    TEST_ASSERT_FALSE(set.pending.load());
    TEST_ASSERT_TRUE(set.checkAnswer(HZ - 1'000, windowEnd) == AnswerCheck::NotPending);
}

void test_pending_set_matching_answer_after_window_times_out()
{
    PendingVfoSet set;
    set.mark(HZ, T0);
    TEST_ASSERT_TRUE(set.checkAnswer(HZ, T0 + PendingVfoSet::CONFIRM_WINDOW_US) == AnswerCheck::TimedOut);
    TEST_ASSERT_FALSE(set.pending.load());
}

// --- RadioQueryLog ---

void test_query_log_unknown_command_was_not_queried()
{
    const RadioQueryLog log;
    TEST_ASSERT_FALSE(log.wasRecentlyQueried("FA", T0));
    TEST_ASSERT_TRUE(log.lastQueryUs("FA") == 0);
}

void test_query_log_default_window_boundaries()
{
    const RadioQueryLog log;
    log.recordQuery("FA", T0);
    TEST_ASSERT_TRUE(log.lastQueryUs("FA") == T0);
    TEST_ASSERT_TRUE(log.wasRecentlyQueried("FA", T0 + RadioQueryLog::DEFAULT_WINDOW_US - 1));
    TEST_ASSERT_FALSE(log.wasRecentlyQueried("FA", T0 + RadioQueryLog::DEFAULT_WINDOW_US));
    TEST_ASSERT_FALSE(log.wasRecentlyQueried("FB", T0));
}

void test_query_log_custom_window_and_clear()
{
    const RadioQueryLog log;
    log.recordQuery("EX0450000", T0);
    TEST_ASSERT_TRUE(log.wasRecentlyQueried("EX0450000", T0 + 199'999, 200'000));
    TEST_ASSERT_FALSE(log.wasRecentlyQueried("EX0450000", T0 + 200'000, 200'000));
    log.clear();
    TEST_ASSERT_TRUE(log.lastQueryUs("EX0450000") == 0);
}

// --- CommandTimestampTable ---

void test_table_invalidate_makes_entry_stale()
{
    const CommandTimestampTable table;
    table.record("IF", T0);
    TEST_ASSERT_TRUE(table.isFresh("IF", T0 + 1, 1'000));
    table.invalidate("IF");
    TEST_ASSERT_FALSE(table.isFresh("IF", T0 + 1, 1'000));
    TEST_ASSERT_TRUE(table.get("IF") == 0);
}

} // namespace

extern "C" void run_query_bookkeeping_tests(void)
{
    RUN_TEST(test_pending_set_without_mark_is_not_pending);
    RUN_TEST(test_pending_set_matching_answer_confirms_and_clears);
    RUN_TEST(test_pending_set_mismatch_inside_window_is_stale_and_stays_pending);
    RUN_TEST(test_pending_set_window_elapsed_times_out_and_clears);
    RUN_TEST(test_pending_set_matching_answer_after_window_times_out);
    RUN_TEST(test_query_log_unknown_command_was_not_queried);
    RUN_TEST(test_query_log_default_window_boundaries);
    RUN_TEST(test_query_log_custom_window_and_clear);
    RUN_TEST(test_table_invalidate_makes_entry_stale);
}
