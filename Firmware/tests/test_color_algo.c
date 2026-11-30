#include "unity.h"
#include "tests.h"
#include "color_algo.h"

static void test_too_dark_is_none(void) {
    const ColorRaw_t c = {.c = 10, .r = 5, .g = 2, .b = 2};
    TEST_ASSERT_EQUAL_INT(COLOR_NONE, ColorAlgo_Classify(&c));
}

static void test_red_green_blue(void) {
    const ColorRaw_t red = {.c = 1000, .r = 600, .g = 200, .b = 200};
    const ColorRaw_t green = {.c = 1000, .r = 250, .g = 450, .b = 300};
    const ColorRaw_t blue = {.c = 1000, .r = 200, .g = 300, .b = 500};
    TEST_ASSERT_EQUAL_INT(COLOR_RED, ColorAlgo_Classify(&red));
    TEST_ASSERT_EQUAL_INT(COLOR_GREEN, ColorAlgo_Classify(&green));
    TEST_ASSERT_EQUAL_INT(COLOR_BLUE, ColorAlgo_Classify(&blue));
}

static void test_classification_does_not_depend_on_brightness(void) {
    const ColorRaw_t dim = {.c = 200, .r = 120, .g = 40, .b = 40};
    const ColorRaw_t bright = {.c = 20000, .r = 12000, .g = 4000, .b = 4000};
    TEST_ASSERT_EQUAL_INT(COLOR_RED, ColorAlgo_Classify(&dim));
    TEST_ASSERT_EQUAL_INT(COLOR_RED, ColorAlgo_Classify(&bright));
}

static void test_white_and_null_are_none(void) {
    const ColorRaw_t white = {.c = 3000, .r = 1000, .g = 1000, .b = 1000};
    TEST_ASSERT_EQUAL_INT(COLOR_NONE, ColorAlgo_Classify(&white));
    TEST_ASSERT_EQUAL_INT(COLOR_NONE, ColorAlgo_Classify(0));
}

static void test_presence_relative_change(void) {
    TEST_ASSERT_FALSE(ColorAlgo_IsPresent(1100U, 1000U)); /* +10 %: lighting change */
    TEST_ASSERT_TRUE(ColorAlgo_IsPresent(1500U, 1000U));  /* +50 % */
    TEST_ASSERT_TRUE(ColorAlgo_IsPresent(400U, 1000U));   /* -60 %: package shades it */
}

static void test_presence_minimum_counts_in_the_dark(void) {
    TEST_ASSERT_FALSE(ColorAlgo_IsPresent(60U, 20U)); /* +200 % but only 40 counts */
    TEST_ASSERT_TRUE(ColorAlgo_IsPresent(120U, 20U)); /* +100 counts */
}

static void test_names(void) {
    TEST_ASSERT_EQUAL_STRING("red", ColorAlgo_Name(COLOR_RED));
    TEST_ASSERT_EQUAL_STRING("blue", ColorAlgo_Name(COLOR_BLUE));
    TEST_ASSERT_EQUAL_STRING("none", ColorAlgo_Name(COLOR_NONE));
}

void run_color_algo_tests(void) {
    RUN_TEST(test_too_dark_is_none);
    RUN_TEST(test_red_green_blue);
    RUN_TEST(test_classification_does_not_depend_on_brightness);
    RUN_TEST(test_white_and_null_are_none);
    RUN_TEST(test_presence_relative_change);
    RUN_TEST(test_presence_minimum_counts_in_the_dark);
    RUN_TEST(test_names);
}
