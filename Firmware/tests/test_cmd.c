#include "unity.h"
#include "tests.h"
#include "cmd.h"

static void test_plain_commands(void) {
    TEST_ASSERT_EQUAL_INT(CMD_START, Cmd_Parse("start").type);
    TEST_ASSERT_EQUAL_INT(CMD_STOP, Cmd_Parse("  STOP \r").type);
    TEST_ASSERT_EQUAL_INT(CMD_CAL, Cmd_Parse("Cal").type);
    TEST_ASSERT_EQUAL_INT(CMD_GET, Cmd_Parse("get").type);
}

static void test_setters(void) {
    Cmd_t c = Cmd_Parse("kp=0.08");
    TEST_ASSERT_EQUAL_INT(CMD_SET_KP, c.type);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.08f, c.value);

    c = Cmd_Parse("speed=0.3");
    TEST_ASSERT_EQUAL_INT(CMD_SET_SPEED, c.type);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.3f, c.value);

    c = Cmd_Parse("wkp=350");
    TEST_ASSERT_EQUAL_INT(CMD_SET_WKP, c.type);
    TEST_ASSERT_EQUAL_FLOAT(350.0f, c.value);
    c = Cmd_Parse("WKI=2000");
    TEST_ASSERT_EQUAL_INT(CMD_SET_WKI, c.type);
    TEST_ASSERT_EQUAL_FLOAT(2000.0f, c.value);

    c = Cmd_Parse("KD=-1e-3");
    TEST_ASSERT_EQUAL_INT(CMD_SET_KD, c.type);
    TEST_ASSERT_FLOAT_WITHIN(1e-9f, -0.001f, c.value);
}

static void test_bad_values(void) {
    TEST_ASSERT_EQUAL_INT(CMD_BAD_VALUE, Cmd_Parse("kp=").type);
    TEST_ASSERT_EQUAL_INT(CMD_BAD_VALUE, Cmd_Parse("kp=abc").type);
    TEST_ASSERT_EQUAL_INT(CMD_BAD_VALUE, Cmd_Parse("kp=1.2x").type);
}

static void test_unknown_and_empty(void) {
    TEST_ASSERT_EQUAL_INT(CMD_UNKNOWN, Cmd_Parse("fly").type);
    TEST_ASSERT_EQUAL_INT(CMD_UNKNOWN, Cmd_Parse("foo=1").type);
    TEST_ASSERT_EQUAL_INT(CMD_UNKNOWN, Cmd_Parse("startx").type);
    TEST_ASSERT_EQUAL_INT(CMD_NONE, Cmd_Parse("   ").type);
    TEST_ASSERT_EQUAL_INT(CMD_NONE, Cmd_Parse(0).type);
}

static void test_overlong_line_does_not_overflow(void) {
    TEST_ASSERT_EQUAL_INT(
        CMD_UNKNOWN,
        Cmd_Parse("start_this_is_a_very_long_line_that_exceeds_the_internal_buffer").type);
}

void run_cmd_tests(void) {
    RUN_TEST(test_plain_commands);
    RUN_TEST(test_setters);
    RUN_TEST(test_bad_values);
    RUN_TEST(test_unknown_and_empty);
    RUN_TEST(test_overlong_line_does_not_overflow);
}
