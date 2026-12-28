/**
 * @file test_push_switch.cpp
 * @brief PushSwitch: debounce, short press and hold.
 */

#include "unity.h"
#include "test_hooks.h"
#include "PushSwitch.h"

using Event = PushSwitch::Event;

namespace {
constexpr int64_t MS = 1000;
constexpr int64_t T0 = 1'000 * MS;

void expect(const Event expected, const Event actual, const char *what)
{
    TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(expected), static_cast<int>(actual), what);
}

void test_push_switch_short_press()
{
    PushSwitch knob;
    expect(Event::Press, knob.update(true, T0), "first edge acts at once");
    TEST_ASSERT_TRUE(knob.isPressed());
    expect(Event::None, knob.update(true, T0 + 100 * MS), "still down");
    expect(Event::ShortRelease, knob.update(false, T0 + 150 * MS), "released");
    TEST_ASSERT_FALSE(knob.isPressed());
}

// Without this a bouncing contact opens the menu and closes it again.
void test_push_switch_ignores_bounce()
{
    PushSwitch knob;
    expect(Event::Press, knob.update(true, T0), "press");
    expect(Event::None, knob.update(false, T0 + 2 * MS), "bounce up");
    expect(Event::None, knob.update(true, T0 + 4 * MS), "bounce down");
    expect(Event::ShortRelease, knob.update(false, T0 + 120 * MS), "release");
    expect(Event::None, knob.update(true, T0 + 122 * MS), "bounce down after the release");
    expect(Event::None, knob.update(false, T0 + 125 * MS), "settled");
    expect(Event::None, knob.update(false, T0 + 200 * MS), "nothing left");
}

// A level that settled inside the debounce time is found by the periodic update.
void test_push_switch_recovers_a_release_inside_the_debounce_time()
{
    PushSwitch knob;
    expect(Event::Press, knob.update(true, T0), "press");
    expect(Event::None, knob.update(false, T0 + 10 * MS), "too early");
    expect(Event::ShortRelease, knob.update(false, T0 + 20 * MS), "periodic update");
}

void test_push_switch_hold_reports_once_while_down()
{
    PushSwitch knob;
    expect(Event::Press, knob.update(true, T0), "press");
    expect(Event::None, knob.update(true, T0 + 499 * MS), "not yet");
    expect(Event::Hold, knob.update(true, T0 + 500 * MS), "hold");
    expect(Event::None, knob.update(true, T0 + 900 * MS), "once");
    expect(Event::None, knob.update(false, T0 + 1000 * MS), "the release after a hold is no short press");
    expect(Event::Press, knob.update(true, T0 + 1200 * MS), "next press");
}

void test_push_switch_late_update_still_sees_a_hold()
{
    PushSwitch knob;
    expect(Event::Press, knob.update(true, T0), "press");
    expect(Event::Hold, knob.update(false, T0 + 700 * MS), "held, although no update ran while down");
}

void test_push_switch_down_at_start_is_not_a_press()
{
    PushSwitch knob;
    knob.reset(true);
    expect(Event::None, knob.update(true, T0), "still down");
    expect(Event::None, knob.update(false, T0 + 50 * MS), "released");
    expect(Event::Press, knob.update(true, T0 + 200 * MS), "first real press");
}
} // namespace

extern "C" void run_push_switch_tests(void)
{
    RUN_TEST(test_push_switch_short_press);
    RUN_TEST(test_push_switch_ignores_bounce);
    RUN_TEST(test_push_switch_recovers_a_release_inside_the_debounce_time);
    RUN_TEST(test_push_switch_hold_reports_once_while_down);
    RUN_TEST(test_push_switch_late_update_still_sees_a_hold);
    RUN_TEST(test_push_switch_down_at_start_is_not_a_press);
}
