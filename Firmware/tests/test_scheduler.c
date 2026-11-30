#include "unity.h"
#include "tests.h"
#include "scheduler.h"

static int s_calls_a;
static int s_calls_b;
static void task_a(void) {
    s_calls_a++;
}
static void task_b(void) {
    s_calls_b++;
}

static void test_runs_at_period(void) {
    Sched_Task_t t[] = {{"a", task_a, 5U, 0U, 0U}, {"b", task_b, 10U, 0U, 0U}};
    s_calls_a = 0;
    s_calls_b = 0;
    Sched_Init(t, 2U, 0U);
    for (uint32_t ms = 0U; ms <= 100U; ms++) {
        Sched_Run(t, 2U, ms);
    }
    TEST_ASSERT_EQUAL_INT(20, s_calls_a);
    TEST_ASSERT_EQUAL_INT(10, s_calls_b);
    TEST_ASSERT_EQUAL_UINT32(0U, t[0].overruns);
}

static void test_overrun_is_counted_and_resynced(void) {
    Sched_Task_t t[] = {{"a", task_a, 5U, 0U, 0U}};
    s_calls_a = 0;
    Sched_Init(t, 1U, 0U);
    Sched_Run(t, 1U, 23U);               /* main loop blocked for 23 ms */
    TEST_ASSERT_EQUAL_INT(1, s_calls_a); /* runs once, not 4 times */
    TEST_ASSERT_EQUAL_UINT32(1U, t[0].overruns);
    Sched_Run(t, 1U, 27U);
    TEST_ASSERT_EQUAL_INT(1, s_calls_a);
    Sched_Run(t, 1U, 28U);
    TEST_ASSERT_EQUAL_INT(2, s_calls_a);
}

static void test_tick_wraparound(void) {
    Sched_Task_t t[] = {{"a", task_a, 10U, 0U, 0U}};
    s_calls_a = 0;
    Sched_Init(t, 1U, 0xFFFFFFF0U);
    Sched_Run(t, 1U, 0xFFFFFFFAU); /* 10 ms later */
    Sched_Run(t, 1U, 0x00000004U); /* 20 ms later, counter wrapped */
    TEST_ASSERT_EQUAL_INT(2, s_calls_a);
    TEST_ASSERT_EQUAL_UINT32(0U, t[0].overruns);
}

void run_scheduler_tests(void) {
    RUN_TEST(test_runs_at_period);
    RUN_TEST(test_overrun_is_counted_and_resynced);
    RUN_TEST(test_tick_wraparound);
}
