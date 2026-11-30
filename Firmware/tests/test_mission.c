/*
 * Mission state machine tests with a tiny "virtual car":
 *  - wheel speed commands are integrated into distance and heading (ideal motors)
 *  - the line is straight along the start heading: turning the car moves the
 *    line under the sensor bar; beyond +-50 mm of wheel arc it is lost
 *  - FOLLOW keeps the car on the line (steering is tested in sim/)
 * The track (loading bar, line end, package) is scripted per test.
 */
#include "unity.h"
#include "tests.h"
#include "app_config.h"
#include "mission.h"

#include <math.h>

#define DT_MS APP_CTRL_PERIOD_MS

typedef struct {
    Mission_t m;
    MissionIn_t in;
    MissionOut_t out;
    float load_at_mm;  /* loading bar position (< 0: none) */
    float end_at_mm;   /* line end, distance after the loading bar (< 0: none) */
    float bar_dist_mm; /* odometer when the bar was reached */
    bool line_gap;     /* force "line lost" */
    uint32_t calib_samples;
    float turn_min;
    float turn_max;
    uint32_t beeps[8];
} Car_t;

static Car_t s_car;

static void car_reset(void) {
    s_car = (Car_t){0};
    s_car.load_at_mm = APP_LOAD_DIST_MM;
    s_car.end_at_mm = APP_DELIVER_DIST_MM;
    s_car.bar_dist_mm = -1.0f;
    s_car.in.color_ok = true;
    s_car.in.color = COLOR_NONE;
    Mission_Init(&s_car.m, 0U);
}

/* Sensor model for the current car pose. */
static void sense(void) {
    MissionIn_t *in = &s_car.in;
    const float d = in->dist_mm;
    const bool past_end = (s_car.bar_dist_mm >= 0.0f) && (s_car.end_at_mm >= 0.0f) &&
                          (d >= (s_car.bar_dist_mm + s_car.end_at_mm));

    in->line_ok =
        in->line_calibrated && (fabsf(in->turn_mm) < 50.0f) && !past_end && !s_car.line_gap;
    in->pos = (int16_t)(in->turn_mm * 40.0f); /* car turned left -> line on the right */
    in->line_sum = in->line_ok ? 1500 : 0;
    if ((s_car.load_at_mm >= 0.0f) && (d >= s_car.load_at_mm) && (d < (s_car.load_at_mm + 26.0f))) {
        in->line_sum = 3000; /* loading bar under the sensors */
        if (s_car.bar_dist_mm < 0.0f) {
            s_car.bar_dist_mm = s_car.load_at_mm;
        }
    }
}

static void step(void) {
    MissionIn_t *in = &s_car.in;
    MissionOut_t *o = &s_car.out;
    float vl = 0.0f;
    float vr = 0.0f;

    sense();
    Mission_Step(&s_car.m, in, o);
    in->cmd = MIS_CMD_NONE;

    if (o->calib_reset) {
        s_car.calib_samples = 0U;
        in->line_calibrated = false;
    }
    if (o->calib_sample) {
        s_car.calib_samples++;
        s_car.turn_min = fminf(s_car.turn_min, in->turn_mm);
        s_car.turn_max = fmaxf(s_car.turn_max, in->turn_mm);
    }
    if ((o->beep != MIS_BEEP_NONE) && ((uint32_t)o->beep < 8U)) {
        s_car.beeps[o->beep]++;
        TEST_ASSERT_EQUAL_INT(MIS_DRIVE_BRAKE, o->drive); /* beeps only while braked */
    }
    if (o->drive == MIS_DRIVE_FOLLOW) {
        vl = o->v_mps;
        vr = o->v_mps;
        TEST_ASSERT_TRUE(o->v_mps >= APP_MIN_SPEED_MPS); /* assignment: >= 0.1 m/s */
    } else if (o->drive == MIS_DRIVE_WHEELS) {
        vl = o->v_left_mps;
        vr = o->v_right_mps;
    }
    in->dist_mm += 0.5f * (vl + vr) * (float)DT_MS;
    in->turn_mm += 0.5f * (vr - vl) * (float)DT_MS;
    in->speed_mps = 0.5f * (vl + vr);
    in->now_ms += DT_MS;
}

/* The calibration "succeeds" when the car swept far enough to both sides. */
static void step_with_calibration(void) {
    step();
    if ((s_car.m.state == MIS_CALIB) && (s_car.turn_min < -40.0f) && (s_car.turn_max > 40.0f)) {
        s_car.in.line_calibrated = true;
    }
}

static bool run_until(MissionState_t st, uint32_t max_ms) {
    const uint32_t end = s_car.in.now_ms + max_ms;
    while (s_car.in.now_ms < end) {
        step_with_calibration();
        if (s_car.m.state == st) {
            return true;
        }
    }
    return false;
}

static void run_ms(uint32_t ms) {
    const uint32_t end = s_car.in.now_ms + ms;
    while (s_car.in.now_ms < end) {
        step_with_calibration();
    }
}

static void go_to_load_wait(void) {
    TEST_ASSERT_TRUE(run_until(MIS_TO_LOAD, 30000U));
    TEST_ASSERT_TRUE(run_until(MIS_WAIT_LOAD, 30000U));
}

/* -------------------------------------------------------------------------- */
static void test_boot_calibrates_by_sweeping_and_aligns(void) {
    car_reset();
    run_ms(APP_BOOT_WAIT_MS - 50U);
    TEST_ASSERT_EQUAL_INT(MIS_BOOT, s_car.m.state);
    TEST_ASSERT_TRUE(run_until(MIS_CALIB, 200U));
    TEST_ASSERT_EQUAL_UINT32(1U, s_car.beeps[MIS_BEEP_CALIB]);

    TEST_ASSERT_TRUE(run_until(MIS_START_DELAY, 20000U));
    TEST_ASSERT_FLOAT_WITHIN(3.0f, APP_CALIB_SWEEP_MM, s_car.turn_max);
    TEST_ASSERT_FLOAT_WITHIN(3.0f, -APP_CALIB_SWEEP_MM, s_car.turn_min);
    TEST_ASSERT_TRUE(s_car.calib_samples > 100U);
    TEST_ASSERT_INT16_WITHIN(APP_ALIGN_TOL, 0, s_car.in.pos); /* aligned on the line */
    TEST_ASSERT_EQUAL_UINT32(1U, s_car.beeps[MIS_BEEP_READY]);

    TEST_ASSERT_TRUE(run_until(MIS_TO_LOAD, APP_START_DELAY_MS + 50U));
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 0.0f, s_car.in.dist_mm); /* did not move while waiting */
}

static void test_calibration_failure_retries_then_faults(void) {
    car_reset();
    TEST_ASSERT_TRUE(run_until(MIS_CALIB, 5000U));
    /* never calibrated: plain step() instead of step_with_calibration() */
    for (uint32_t t = 0U; (t < 60000U) && (s_car.m.state != MIS_FAULT); t += DT_MS) {
        step();
    }
    TEST_ASSERT_EQUAL_INT(MIS_FAULT, s_car.m.state);
    TEST_ASSERT_EQUAL_UINT32(1U + APP_CALIB_RETRIES, s_car.beeps[MIS_BEEP_CALIB]);
    TEST_ASSERT_EQUAL_INT(MIS_DRIVE_BRAKE, s_car.out.drive);
}

static void test_stops_on_loading_bar(void) {
    car_reset();
    go_to_load_wait();
    /* odometer starts at 0 on the line: bar at 2000 mm, stop offset 0 */
    TEST_ASSERT_FLOAT_WITHIN(3.0f, APP_LOAD_DIST_MM + APP_LOAD_STOP_OFFSET_MM, s_car.in.dist_mm);
    run_ms(100U);
    TEST_ASSERT_EQUAL_INT(MIS_DRIVE_BRAKE, s_car.out.drive);
}

static void test_bar_like_junction_before_search_window_is_ignored(void) {
    car_reset();
    s_car.load_at_mm = 600.0f; /* "bar" too early: e.g. a junction */
    TEST_ASSERT_TRUE(run_until(MIS_TO_LOAD, 30000U));
    run_ms(4000U);
    TEST_ASSERT_EQUAL_INT(MIS_TO_LOAD, s_car.m.state);
}

static void test_no_loading_bar_faults(void) {
    car_reset();
    s_car.load_at_mm = -1.0f;
    TEST_ASSERT_TRUE(run_until(MIS_TO_LOAD, 30000U));
    TEST_ASSERT_TRUE(run_until(MIS_FAULT, 30000U));
    TEST_ASSERT_FLOAT_WITHIN(5.0f, APP_LOAD_DIST_MM + APP_LOAD_SEARCH_MM, s_car.in.dist_mm);
}

static void deliver_and_check(Color_t color, LineBias_t expected_bias, MissionBeep_t beep) {
    car_reset();
    go_to_load_wait();
    const float bar = s_car.in.dist_mm;

    run_ms(1000U); /* nothing on the car yet */
    TEST_ASSERT_EQUAL_INT(MIS_WAIT_LOAD, s_car.m.state);

    s_car.in.package = true;
    s_car.in.color = color;
    run_ms(APP_LOAD_STABLE_MS - 100U);
    TEST_ASSERT_EQUAL_INT(MIS_WAIT_LOAD, s_car.m.state); /* not stable long enough */
    TEST_ASSERT_TRUE(run_until(MIS_LOAD_DELAY, 200U));
    TEST_ASSERT_EQUAL_UINT32(1U, s_car.beeps[beep]);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, bar, s_car.in.dist_mm); /* waits standing still */

    TEST_ASSERT_TRUE(run_until(MIS_DELIVER, APP_LOAD_DELAY_MS + 50U));
    step();
    TEST_ASSERT_EQUAL_INT(MIS_DRIVE_FOLLOW, s_car.out.drive);
    TEST_ASSERT_EQUAL_INT(expected_bias, s_car.out.bias);

    TEST_ASSERT_TRUE(run_until(MIS_DONE, 60000U));
    /* line end = bar + end_at; the sensor reports it late -> negative offset */
    TEST_ASSERT_FLOAT_WITHIN(2.0f, bar + APP_DELIVER_DIST_MM + APP_END_STOP_OFFSET_MM,
                             s_car.in.dist_mm);
    TEST_ASSERT_EQUAL_UINT32(1U, s_car.beeps[MIS_BEEP_DONE]);
}

static void test_red_package_goes_left(void) {
    deliver_and_check(COLOR_RED, LINE_BIAS_LEFT, MIS_BEEP_RED);
}

static void test_blue_package_goes_right(void) {
    deliver_and_check(COLOR_BLUE, LINE_BIAS_RIGHT, MIS_BEEP_BLUE);
}

static void test_unknown_color_beeps_and_waits(void) {
    car_reset();
    go_to_load_wait();
    s_car.in.package = true;
    s_car.in.color = COLOR_GREEN;
    run_ms(APP_LOAD_STABLE_MS + 2000U);
    TEST_ASSERT_EQUAL_INT(MIS_WAIT_LOAD, s_car.m.state);
    TEST_ASSERT_EQUAL_UINT32(1U, s_car.beeps[MIS_BEEP_UNKNOWN]); /* once, not every period */
    s_car.in.color = COLOR_BLUE;
    TEST_ASSERT_TRUE(run_until(MIS_LOAD_DELAY, 200U));
}

static void test_package_removed_during_delay(void) {
    car_reset();
    go_to_load_wait();
    s_car.in.package = true;
    s_car.in.color = COLOR_RED;
    TEST_ASSERT_TRUE(run_until(MIS_LOAD_DELAY, APP_LOAD_STABLE_MS + 100U));
    s_car.in.package = false;
    step();
    TEST_ASSERT_EQUAL_INT(MIS_WAIT_LOAD, s_car.m.state);
}

static void test_short_line_loss_recovers_and_keeps_distance(void) {
    car_reset();
    TEST_ASSERT_TRUE(run_until(MIS_TO_LOAD, 30000U));
    run_ms(1000U);
    s_car.line_gap = true;
    TEST_ASSERT_TRUE(run_until(MIS_LOST, 50U));
    run_ms(100U);
    s_car.line_gap = false;
    TEST_ASSERT_TRUE(run_until(MIS_TO_LOAD, 50U));
    TEST_ASSERT_TRUE(run_until(MIS_WAIT_LOAD, 30000U)); /* bar still found at 2000 mm */
    TEST_ASSERT_FLOAT_WITHIN(3.0f, APP_LOAD_DIST_MM, s_car.in.dist_mm);
}

static void test_long_line_loss_faults(void) {
    car_reset();
    TEST_ASSERT_TRUE(run_until(MIS_TO_LOAD, 30000U));
    run_ms(500U);
    s_car.line_gap = true;
    TEST_ASSERT_TRUE(run_until(MIS_FAULT, APP_LOST_TIMEOUT_MS + 50U));
    TEST_ASSERT_EQUAL_UINT32(1U, s_car.beeps[MIS_BEEP_FAULT]);
}

static void test_stop_and_start_commands(void) {
    car_reset();
    TEST_ASSERT_TRUE(run_until(MIS_TO_LOAD, 30000U));
    run_ms(500U);
    s_car.in.cmd = MIS_CMD_STOP;
    step();
    TEST_ASSERT_EQUAL_INT(MIS_STOPPED, s_car.m.state);
    TEST_ASSERT_EQUAL_INT(MIS_DRIVE_BRAKE, s_car.out.drive);
    s_car.in.cmd = MIS_CMD_START; /* already calibrated: align, then go */
    step();
    TEST_ASSERT_EQUAL_INT(MIS_ALIGN, s_car.m.state);
}

static void test_state_names(void) {
    TEST_ASSERT_EQUAL_STRING("BOOT", Mission_StateName(MIS_BOOT));
    TEST_ASSERT_EQUAL_STRING("FAULT", Mission_StateName(MIS_FAULT));
    TEST_ASSERT_EQUAL_STRING("?", Mission_StateName(MIS_STATE_COUNT));
}

void run_mission_tests(void) {
    RUN_TEST(test_boot_calibrates_by_sweeping_and_aligns);
    RUN_TEST(test_calibration_failure_retries_then_faults);
    RUN_TEST(test_stops_on_loading_bar);
    RUN_TEST(test_bar_like_junction_before_search_window_is_ignored);
    RUN_TEST(test_no_loading_bar_faults);
    RUN_TEST(test_red_package_goes_left);
    RUN_TEST(test_blue_package_goes_right);
    RUN_TEST(test_unknown_color_beeps_and_waits);
    RUN_TEST(test_package_removed_during_delay);
    RUN_TEST(test_short_line_loss_recovers_and_keeps_distance);
    RUN_TEST(test_long_line_loss_faults);
    RUN_TEST(test_stop_and_start_commands);
    RUN_TEST(test_state_names);
}
