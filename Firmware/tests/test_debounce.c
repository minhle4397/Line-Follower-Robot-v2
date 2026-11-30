#include "unity.h"
#include "tests.h"
#include "debounce.h"

static void test_keeps_initial_value(void) {
    Debounce_t d;
    Debounce_Init(&d, 0, 100U, 0U);
    TEST_ASSERT_EQUAL_INT32(0, Debounce_Update(&d, 0, 50U));
}

static void test_accepts_after_hold_time(void) {
    Debounce_t d;
    Debounce_Init(&d, 0, 100U, 0U);
    TEST_ASSERT_EQUAL_INT32(0, Debounce_Update(&d, 1, 10U));
    TEST_ASSERT_EQUAL_INT32(0, Debounce_Update(&d, 1, 109U));
    TEST_ASSERT_EQUAL_INT32(1, Debounce_Update(&d, 1, 110U));
}

static void test_glitch_restarts_timer(void) {
    Debounce_t d;
    Debounce_Init(&d, 0, 100U, 0U);
    (void)Debounce_Update(&d, 1, 10U);
    (void)Debounce_Update(&d, 0, 60U); /* glitch back */
    (void)Debounce_Update(&d, 1, 70U);
    TEST_ASSERT_EQUAL_INT32(0, Debounce_Update(&d, 1, 160U));
    TEST_ASSERT_EQUAL_INT32(1, Debounce_Update(&d, 1, 170U));
}

static void test_tick_wraparound(void) {
    Debounce_t d;
    Debounce_Init(&d, 0, 100U, 0xFFFFFFC0U);
    (void)Debounce_Update(&d, 1, 0xFFFFFFF0U);
    TEST_ASSERT_EQUAL_INT32(1, Debounce_Update(&d, 1, 0x00000060U)); /* 112 ms later */
}

void run_debounce_tests(void) {
    RUN_TEST(test_keeps_initial_value);
    RUN_TEST(test_accepts_after_hold_time);
    RUN_TEST(test_glitch_restarts_timer);
    RUN_TEST(test_tick_wraparound);
}
