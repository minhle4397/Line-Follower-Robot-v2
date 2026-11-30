/**
 * @file sim.c
 * @brief Software-in-the-loop simulation of the line follower.
 *
 * Runs the REAL firmware modules (line_algo.c, pid.c) and the REAL tuning
 * values (app_config.h) against a kinematic model of the car on a track made
 * of straight lines and arcs (and one fork).
 *
 * Model: differential drive, first-order motor lag, ADC noise, no wheel slip. The result is a
 * starting point for tuning, not a proof.
 *
 * Pass criteria:
 *   - tracking error at the sensor bar centre <= 3 mm (after settle time)
 *   - steering output saturated in less than 5 % of the steps
 *   - line never lost
 *
 * Usage:  ./sim             -> runs all scenarios, exit code 0 if all pass
 *         ./sim --csv N     -> CSV trace of scenario N (default 0)
 */

#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app_config.h"
#include "line_algo.h"
#include "pid.h"

// Mechanical parameters
#define SENSOR_PITCH_M 0.017f // distance between 2 IR sensors
#define LOOKAHEAD_M 0.080f    // sensor array in front of the wheel axle
#define WHEEL_BASE_M 0.200f   // distance between 2 wheel
#define V_MAX_MPS 1.2f        // speed at duty = 1000 (3S battery, loaded)
#define SPOT_RADIUS_M 0.0046f // radius of the IR spot on the floor (8mm)
#define MOTOR_TAU_S 0.060f // wheel speed lag (motor + 1kg load), estimate
#define ADC_NOISE 30 // +/- ADC counts of noise on every reading

//Track
#define LINE_HALF_WIDTH_M 0.013f //black line 26mm wide
#define R_UTURN_M 0.500f
#define R_FORK_M 0.800f

//Pass criteria
#define PASS_ERROR_MM 3.0f
#define PASS_SAT_RATIO 0.05f

#define PI_F 3.14159265f
#define MAX_SEGMENTS 4U

//One piece of track. curvature = 1/R, + = turns RIGHT, 0 = straight
typedef struct{
    float length_m;
    float curvature;
} Segment_t;

typedef struct{
    const char *name;
    float speed_mps; //base speed
    float y0_m; //initial line offset, + = line on the right
    float th0_rad; //initial heading, + = car turned left
    float settle_s; //error is checked only after this time
    Segment_t seg[MAX_SEGMENTS];
    float fork_at_m; // < 0: no fork. Else: a 2nd branch starts here
    LineBias_t bias; //which branch to follow at the fork
} Scenario_t;

typedef struct{
    bool lost;
    float max_err_mm;
    float sat_ratio;
} Result_t;

/* clang-format off */
static const Scenario_t k_scenarios[] = {
    /* name              v     y0      th0     settle  segments                                              fork   bias */
    {"offset +15 mm",    0.3f, 0.015f, 0.0f,   1.5f, {{1.5f, 0.0f}},                                        -1.0f, LINE_BIAS_NONE},
    {"offset -20 mm",    0.3f,-0.020f, 0.0f,   1.5f, {{1.5f, 0.0f}},                                        -1.0f, LINE_BIAS_NONE},
    {"heading +10 deg",  0.3f, 0.0f,   0.175f, 1.5f, {{1.5f, 0.0f}},                                        -1.0f, LINE_BIAS_NONE},
    {"U-turn R500",      0.3f, 0.0f,   0.0f,   0.0f, {{0.3f, 0.0f}, {PI_F * R_UTURN_M, -1.0f / R_UTURN_M}, {0.5f, 0.0f}}, -1.0f, LINE_BIAS_NONE},
    {"U-turn R500 fast", 0.5f, 0.0f,   0.0f,   0.0f, {{0.3f, 0.0f}, {PI_F * R_UTURN_M, -1.0f / R_UTURN_M}, {0.5f, 0.0f}}, -1.0f, LINE_BIAS_NONE},
    {"S-curve R800",     0.3f, 0.0f,   0.0f,   0.0f, {{0.3f, 0.0f}, {0.6f, 1.0f / R_FORK_M}, {0.6f, -1.0f / R_FORK_M}, {0.3f, 0.0f}}, -1.0f, LINE_BIAS_NONE},
    {"fork -> LEFT (red)",   0.3f, 0.0f, 0.0f, 0.0f, {{0.5f, 0.0f}, {0.6f, -1.0f / R_FORK_M}, {0.4f, 0.0f}}, 0.5f, LINE_BIAS_LEFT},
    {"fork -> RIGHT (blue)", 0.3f, 0.0f, 0.0f, 0.0f, {{0.5f, 0.0f}, {0.6f,  1.0f / R_FORK_M}, {0.4f, 0.0f}}, 0.5f, LINE_BIAS_RIGHT},
};
/* clang-format on */
#define N_SCENARIOS (sizeof(k_scenarios) / sizeof(k_scenarios[0]))

/* Curvature of the followed line at distance s from the start. */
static float curvature_at(const Scenario_t *sc, float s) {
    float start = 0.0f;
    for (uint32_t i = 0U; i < MAX_SEGMENTS; i++) {
        start += sc->seg[i].length_m;
        if (s < start) {
            return sc->seg[i].curvature;
        }
    }
    return 0.0f;
}

static float track_length(const Scenario_t *sc) {
    float len = 0.0f;
    for (uint32_t i = 0U; i < MAX_SEGMENTS; i++) {
        len += sc->seg[i].length_m;
    }
    return len;
}
/*
 * How far the line bends sideways between the axle (s) and the sensor bar
 * (s + L), for a heading-aligned car: integral of (s + L - x) * k(x) dx.
 * On a constant arc this is k * L^2 / 2; when entering a curve it grows
 * smoothly from 0, as on the real track.
 */
static float bend_ahead(const Scenario_t *sc, float s) {
    const uint32_t n = 16U;
    const float dx = LOOKAHEAD_M / (float)n;
    float sum = 0.0f;
    for (uint32_t i = 0U; i < n; i++) {
        const float x = s + (((float)i + 0.5f) * dx); /* midpoint rule */
        sum += ((s + LOOKAHEAD_M) - x) * curvature_at(sc, x) * dx;
    }
    return sum;
}

/* Fraction (0..1) of an IR spot centred at s_m that sees a line centred at c_m. */
static float coverage(float s_m, float c_m) {
    const float a = fmaxf(s_m - SPOT_RADIUS_M, c_m - LINE_HALF_WIDTH_M);
    const float b = fminf(s_m + SPOT_RADIUS_M, c_m + LINE_HALF_WIDTH_M);
    return fmaxf(0.0f, b - a) / (2.0f * SPOT_RADIUS_M);
}

/* Tiny deterministic random generator: same noise on every run (repeatable test). */
static uint32_t s_rng = 1U;
static int32_t noise(int32_t amplitude) {
    s_rng = (s_rng * 1664525U) + 1013904223U; /* LCG, Numerical Recipes */
    return (int32_t)((s_rng >> 16) % (uint32_t)((2 * amplitude) + 1)) - amplitude;
}

/*
 * Fake ADC. line_m: line position seen by the sensor bar (+ = right).
 * other_m: position of a 2nd line (fork), or NAN if there is none.
 * Black line -> high reading (not inverted).
 */
static void fake_adc(float line_m, float other_m, int32_t noise_amp, uint16_t raw[LINE_N]) {
    for (uint32_t i = 0U; i < LINE_N; i++) {
        const float s = ((float)i - 2.0f) * SENSOR_PITCH_M;
        float c = coverage(s, line_m);
        if (!isnan(other_m)) {
            c = fmaxf(c, coverage(s, other_m));
        }
        const int32_t v = (int32_t)(300.0f + (2500.0f * c)) + noise(noise_amp);
        raw[i] = (uint16_t)((v < 0) ? 0 : v);
    }
}

static void calibrate(LineCal_t *cal) {
    LineAlgo_CalReset(cal, false);
    for (float o = -0.06f; o <= 0.06f; o += 0.0005f) { /* sweep like the real car */
        uint16_t r[LINE_N];
        fake_adc(o, NAN, 0, r);
        LineAlgo_CalUpdate(cal, r);
    }
}

static Result_t run_scenario(const Scenario_t *sc, bool csv) {
    LineCal_t cal;
    calibrate(&cal);
    s_rng = 1U;

    Pid_t steer = {.kp = APP_STEER_KP,
                   .ki = APP_STEER_KI,
                   .kd = APP_STEER_KD,
                   .i_max = APP_STEER_I_MAX,
                   .out_max = APP_STEER_OUT_MAX};
    Pid_Reset(&steer);

    Result_t res = {.lost = false, .max_err_mm = 0.0f, .sat_ratio = 0.0f};
    const float base = sc->speed_mps / V_MAX_MPS * 1000.0f;
    const float len = track_length(sc);
    float y = sc->y0_m;
    float th = sc->th0_rad;
    float s = 0.0f;           /* distance along the track [m] */
    float vl = sc->speed_mps; /* actual wheel speeds [m/s]   */
    float vr = vl;
    uint32_t steps = 0U;
    uint32_t saturated = 0U;

    if (csv) {
        printf("t,s_m,err_mm,pos,u,duty_l,duty_r\n");
    }

    while (s < len) {
        const float t = (float)steps * APP_CTRL_DT_S;

        /* 1. What the sensor bar sees: offset + heading + curvature ahead. */
        const float line_m = y + (LOOKAHEAD_M * sinf(th)) + bend_ahead(sc, s);

        /* 2. Fork: the other branch drifts away from ours by d^2 / R. */
        float other_m = NAN;
        const float d = (s + LOOKAHEAD_M) - sc->fork_at_m;
        if ((sc->fork_at_m >= 0.0f) && (d > 0.0f)) {
            const float side = (sc->bias == LINE_BIAS_LEFT) ? 1.0f : -1.0f;
            other_m = line_m + (side * d * d / R_FORK_M);
        }

        /* 3. Firmware: position -> PID -> wheel duties. */
        uint16_t raw[LINE_N];
        int16_t pos;
        fake_adc(line_m, other_m, ADC_NOISE, raw);
        if (!LineAlgo_PositionBiased(&cal, raw, sc->bias, &pos)) {
            res.lost = true;
            break;
        }
        const float u = Pid_Update(&steer, (float)pos, APP_CTRL_DT_S);
        const float dl = fminf(fmaxf(base + u, -1000.0f), 1000.0f);
        const float dr = fminf(fmaxf(base - u, -1000.0f), 1000.0f);

        /* 4. Motors: the wheel speed follows the duty with a first-order lag. */
        const float a = APP_CTRL_DT_S / (MOTOR_TAU_S + APP_CTRL_DT_S);
        vl += a * ((dl / 1000.0f * V_MAX_MPS) - vl);
        vr += a * ((dr / 1000.0f * V_MAX_MPS) - vr);

        /* 5. Car: differential-drive kinematics, relative to the line. */
        const float v = 0.5f * (vl + vr);
        const float w = (vr - vl) / WHEEL_BASE_M;
        th += (w + (v * curvature_at(sc, s))) * APP_CTRL_DT_S; /* line turns under the car */
        y += v * sinf(th) * APP_CTRL_DT_S;
        s += v * cosf(th) * APP_CTRL_DT_S;

        /* 6. Statistics. Tracking point = sensor bar centre. */
        const float err_mm = line_m * 1000.0f;
        if ((t >= sc->settle_s) && (fabsf(err_mm) > res.max_err_mm)) {
            res.max_err_mm = fabsf(err_mm);
        }
        if (fabsf(u) >= (APP_STEER_OUT_MAX - 0.5f)) {
            saturated++;
        }
        steps++;

        if (csv) {
            printf("%.3f,%.4f,%.3f,%d,%.1f,%.0f,%.0f\n", (double)t, (double)s, (double)err_mm, pos,
                   (double)u, (double)dl, (double)dr);
        }
        if (t > 30.0f) { /* car stopped or going backwards */
            res.lost = true;
            break;
        }
    }
    res.sat_ratio = (steps > 0U) ? ((float)saturated / (float)steps) : 0.0f;
    return res;
}

int main(int argc, char **argv) {
    if ((argc > 1) && (strcmp(argv[1], "--csv") == 0)) {
        const unsigned long n = (argc > 2) ? strtoul(argv[2], NULL, 10) : 0UL;
        if (n >= N_SCENARIOS) {
            fprintf(stderr, "scenario index 0..%u\n", (unsigned)(N_SCENARIOS - 1U));
            return 1;
        }
        (void)run_scenario(&k_scenarios[n], true);
        return 0;
    }

    bool all_ok = true;
    for (uint32_t i = 0U; i < N_SCENARIOS; i++) {
        const Scenario_t *sc = &k_scenarios[i];
        const Result_t r = run_scenario(sc, false);
        const bool ok =
            !r.lost && (r.max_err_mm <= PASS_ERROR_MM) && (r.sat_ratio <= PASS_SAT_RATIO);
        all_ok = all_ok && ok;
        if (r.lost) {
            printf("[FAIL] %u %-22s line lost\n", (unsigned)i, sc->name);
        } else {
            printf("[%s] %u %-22s max error %5.2f mm, saturated %4.1f %%\n", ok ? " OK " : "FAIL",
                   (unsigned)i, sc->name, (double)r.max_err_mm, (double)(r.sat_ratio * 100.0f));
        }
    }
    return all_ok ? 0 : 1;
}
