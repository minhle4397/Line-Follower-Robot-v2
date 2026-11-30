/**
 * @file mission.c
 * @brief Mission state machine (see mission.h). No hardware access here.
 *
 * Conventions: turn_mm > 0 = car turned left (CCW). A wheel command
 * v_left = -w, v_right = +w turns the car left for w > 0.
 */
#include "mission.h"
#include "app_config.h"

#include <math.h>

#define MIS_ROTATE_TOL_MM 2.0f  /* calibration leg reached          */
#define MIS_ALIGN_MAX_MPS 0.05f /* wheel speed while aligning       */
#define MIS_ALIGN_MIN_MPS 0.02f /* below this the wheels do not move */
#define MIS_SETTLED_MPS 0.02f   /* "standing still"                 */

static const char *const k_names[MIS_STATE_COUNT] = {
    "BOOT",       "CALIB",   "ALIGN", "START_DELAY", "TO_LOAD", "STOP_AT_LOAD", "WAIT_LOAD",
    "LOAD_DELAY", "DELIVER", "LOST",  "STOP_AT_END", "DONE",    "STOPPED",      "FAULT"};

/* -------------------------------------------------------------------------- */
/* Helpers                                                                    */
/* -------------------------------------------------------------------------- */
static float clampf(float x, float lim) {
    if (x > lim) {
        return lim;
    }
    if (x < -lim) {
        return -lim;
    }
    return x;
}

static void enter(Mission_t *m, MissionState_t next, uint32_t now_ms, MissionBeep_t beep) {
    m->state = next;
    m->since_ms = now_ms;
    m->entered = true;
    m->hold = false;
    m->pending_beep = beep;
}

static uint32_t in_state_ms(const Mission_t *m, const MissionIn_t *in) {
    return in->now_ms - m->since_ms; /* wrap-safe */
}

static void fault(Mission_t *m, const MissionIn_t *in, const char *why) {
    m->fault = why;
    enter(m, MIS_FAULT, in->now_ms, MIS_BEEP_FAULT);
}

/* true once @p cond has been true for @p ms without interruption */
static bool held_for(Mission_t *m, bool cond, uint32_t now_ms, uint32_t ms) {
    if (!cond) {
        m->hold = false;
        return false;
    }
    if (!m->hold) {
        m->hold = true;
        m->hold_since_ms = now_ms;
    }
    return (now_ms - m->hold_since_ms) >= ms;
}

/* Turn on the spot: w > 0 = left (CCW). */
static void rotate(MissionOut_t *out, float w_mps) {
    out->drive = MIS_DRIVE_WHEELS;
    out->v_left_mps = -w_mps;
    out->v_right_mps = w_mps;
}

static void follow(MissionOut_t *out, float v_mps, LineBias_t bias, bool reset) {
    out->drive = MIS_DRIVE_FOLLOW;
    out->v_mps = v_mps;
    out->bias = bias;
    out->follow_reset = reset;
}

/* Calibration leg targets, relative to the heading at the start:
 * +A, -A, +A, -A, ..., 0 (back to the line). */
static float calib_target(uint8_t leg) {
    if (leg >= (uint8_t)(2U * APP_CALIB_PASSES)) {
        return 0.0f;
    }
    return ((leg % 2U) == 0U) ? APP_CALIB_SWEEP_MM : -APP_CALIB_SWEEP_MM;
}

static void start_calibration(Mission_t *m, const MissionIn_t *in, MissionOut_t *out) {
    m->calib_leg = 0U;
    m->turn_ref_mm = in->turn_mm;
    out->calib_reset = true;
    enter(m, MIS_CALIB, in->now_ms, MIS_BEEP_CALIB);
}

static void start_stop_at(Mission_t *m, const MissionIn_t *in, MissionState_t st, float offset_mm) {
    m->stop_target_mm = in->dist_mm + offset_mm;
    m->heading_ref_mm = in->turn_mm;
    enter(m, st, in->now_ms, MIS_BEEP_NONE);
}

/* Drive straight to stop_target_mm (forwards or backwards), holding the heading.
 * @return true when the car stands still on the target (or after a timeout). */
static bool stop_at(Mission_t *m, const MissionIn_t *in, MissionOut_t *out) {
    const float err_mm = m->stop_target_mm - in->dist_mm;
    const float v = clampf(APP_POS_KP * err_mm / 1000.0f, APP_POS_VMAX_MPS);
    const float w = APP_HEADING_KP * (m->heading_ref_mm - in->turn_mm) / 1000.0f;

    out->drive = MIS_DRIVE_WHEELS;
    out->v_left_mps = v - w;
    out->v_right_mps = v + w;

    const bool still =
        (fabsf(err_mm) <= APP_POS_TOL_MM) && (fabsf(in->speed_mps) <= MIS_SETTLED_MPS);
    if (held_for(m, still, in->now_ms, APP_POS_SETTLE_MS)) {
        return true;
    }
    return in_state_ms(m, in) >= APP_POS_TIMEOUT_MS;
}

static void go_lost(Mission_t *m, const MissionIn_t *in) {
    m->lost_from = m->state;
    enter(m, MIS_LOST, in->now_ms, MIS_BEEP_NONE);
}

/* -------------------------------------------------------------------------- */
/* Commands (valid in any state)                                              */
/* -------------------------------------------------------------------------- */
static bool is_idle(MissionState_t s) {
    return (s == MIS_BOOT) || (s == MIS_DONE) || (s == MIS_STOPPED) || (s == MIS_FAULT);
}

static bool handle_command(Mission_t *m, const MissionIn_t *in, MissionOut_t *out) {
    switch (in->cmd) {
    case MIS_CMD_STOP:
        enter(m, MIS_STOPPED, in->now_ms, MIS_BEEP_NONE);
        return true;
    case MIS_CMD_CAL:
        if (is_idle(m->state)) {
            m->calib_tries = 0U;
            start_calibration(m, in, out);
            return true;
        }
        break;
    case MIS_CMD_START:
        if (is_idle(m->state)) {
            if (in->line_calibrated) {
                enter(m, MIS_ALIGN, in->now_ms, MIS_BEEP_NONE);
            } else {
                m->calib_tries = 0U;
                start_calibration(m, in, out);
            }
            return true;
        }
        break;
    case MIS_CMD_NONE:
    default:
        break;
    }
    return false;
}

/* -------------------------------------------------------------------------- */
/* States                                                                     */
/* -------------------------------------------------------------------------- */
static void st_calib(Mission_t *m, const MissionIn_t *in, MissionOut_t *out) {
    out->calib_sample = true;
    if (in_state_ms(m, in) >= APP_CALIB_TIMEOUT_MS) {
        fault(m, in, "calibration timeout (wheels blocked?)");
        return;
    }
    const float rel = in->turn_mm - m->turn_ref_mm;
    float err = calib_target(m->calib_leg) - rel;
    while ((fabsf(err) <= MIS_ROTATE_TOL_MM) && (m->calib_leg < (uint8_t)(2U * APP_CALIB_PASSES))) {
        m->calib_leg++; /* leg reached: go straight on to the next one */
        err = calib_target(m->calib_leg) - rel;
    }
    if (fabsf(err) > MIS_ROTATE_TOL_MM) {
        rotate(out, (err > 0.0f) ? APP_CALIB_WHEEL_MPS : -APP_CALIB_WHEEL_MPS);
        return;
    }
    /* all legs done, back on the line */
    if (in->line_calibrated) {
        enter(m, MIS_ALIGN, in->now_ms, MIS_BEEP_NONE);
    } else if (m->calib_tries < APP_CALIB_RETRIES) {
        m->calib_tries++;
        start_calibration(m, in, out);
    } else {
        fault(m, in, "calibration failed (no contrast)");
    }
}

static void st_align(Mission_t *m, const MissionIn_t *in, MissionOut_t *out) {
    if (in_state_ms(m, in) >= APP_ALIGN_TIMEOUT_MS) {
        fault(m, in, "align timeout (car not on the line?)");
        return;
    }
    if (!in->line_ok) {
        m->hold = false;
        return; /* braked: wait for the line (timeout above) */
    }
    const bool aligned = (in->pos > -APP_ALIGN_TOL) && (in->pos < APP_ALIGN_TOL);
    if (held_for(m, aligned, in->now_ms, APP_ALIGN_HOLD_MS)) {
        enter(m, MIS_START_DELAY, in->now_ms, MIS_BEEP_READY);
        return;
    }
    if (!aligned) {
        /* line on the right (pos > 0) -> turn right (w < 0) */
        float w = clampf(-(float)in->pos * (MIS_ALIGN_MAX_MPS / 2000.0f), MIS_ALIGN_MAX_MPS);
        if (fabsf(w) < MIS_ALIGN_MIN_MPS) {
            w = (w > 0.0f) ? MIS_ALIGN_MIN_MPS : -MIS_ALIGN_MIN_MPS;
        }
        rotate(out, w);
    }
}

static void st_to_load(Mission_t *m, const MissionIn_t *in, MissionOut_t *out) {
    const float d = in->dist_mm - m->leg_start_mm;
    const bool slow = d >= (APP_LOAD_DIST_MM - APP_SLOW_WINDOW_MM);
    const bool search = d >= (APP_LOAD_DIST_MM - APP_LOAD_SEARCH_MM);

    if (!in->line_ok) {
        go_lost(m, in);
        return;
    }
    if (d > (APP_LOAD_DIST_MM + APP_LOAD_SEARCH_MM)) {
        fault(m, in, "loading bar not found");
        return;
    }
    m->cross_ticks =
        (search && (in->line_sum >= APP_CROSSBAR_SUM)) ? (uint8_t)(m->cross_ticks + 1U) : 0U;
    if (m->cross_ticks >= APP_CROSSBAR_TICKS) {
        start_stop_at(m, in, MIS_STOP_AT_LOAD, APP_LOAD_STOP_OFFSET_MM);
        return;
    }
    follow(out, slow ? APP_APPROACH_MPS : m->cruise_mps, LINE_BIAS_NONE, m->entered);
}

static void st_wait_load(Mission_t *m, const MissionIn_t *in) {
    if (!in->color_ok) {
        fault(m, in, "no color sensor");
        return;
    }
    if (!in->package) {
        m->unknown_beeped = false;
    }
    if (!held_for(m, in->package, in->now_ms, APP_LOAD_STABLE_MS)) {
        return;
    }
    if ((in->color == COLOR_RED) || (in->color == COLOR_BLUE)) {
        m->cargo = in->color;
        enter(m, MIS_LOAD_DELAY, in->now_ms,
              (in->color == COLOR_RED) ? MIS_BEEP_RED : MIS_BEEP_BLUE);
    } else if (!m->unknown_beeped) {
        m->unknown_beeped = true; /* package there, color unreadable: keep waiting */
        m->pending_beep = MIS_BEEP_UNKNOWN;
    }
}

static void st_load_delay(Mission_t *m, const MissionIn_t *in) {
    if (!in->package) {
        enter(m, MIS_WAIT_LOAD, in->now_ms, MIS_BEEP_NONE); /* package removed */
        return;
    }
    if (in_state_ms(m, in) >= APP_LOAD_DELAY_MS) {
        m->leg_start_mm = in->dist_mm;
        enter(m, MIS_DELIVER, in->now_ms, MIS_BEEP_NONE);
    }
}

static void st_deliver(Mission_t *m, const MissionIn_t *in, MissionOut_t *out) {
    const float d = in->dist_mm - m->leg_start_mm;
    const LineBias_t bias = (m->cargo == COLOR_RED) ? LINE_BIAS_LEFT : LINE_BIAS_RIGHT;

    if (!in->line_ok) {
        if (d >= (APP_DELIVER_DIST_MM - APP_END_WINDOW_MM)) {
            start_stop_at(m, in, MIS_STOP_AT_END, APP_END_STOP_OFFSET_MM);
        } else {
            go_lost(m, in);
        }
        return;
    }
    const bool slow = d >= (APP_DELIVER_DIST_MM - APP_SLOW_WINDOW_MM);
    follow(out, slow ? APP_APPROACH_MPS : m->cruise_mps, bias, m->entered);
}

static void st_lost(Mission_t *m, const MissionIn_t *in, MissionOut_t *out) {
    if (in->line_ok) {
        enter(m, m->lost_from, in->now_ms, MIS_BEEP_NONE); /* keeps leg_start_mm */
        return;
    }
    if (in_state_ms(m, in) >= APP_LOST_TIMEOUT_MS) {
        fault(m, in, "line lost");
        return;
    }
    /* Creep forward, turning towards the side where the line was last seen. */
    const float t = (m->last_pos >= 0) ? APP_LOST_TURN_MPS : -APP_LOST_TURN_MPS;
    out->drive = MIS_DRIVE_WHEELS;
    out->v_left_mps = APP_LOST_SPEED_MPS + t;
    out->v_right_mps = APP_LOST_SPEED_MPS - t;
}

/* -------------------------------------------------------------------------- */
/* Public API                                                                 */
/* -------------------------------------------------------------------------- */
void Mission_Init(Mission_t *m, uint32_t now_ms) {
    *m = (Mission_t){0};
    m->cruise_mps = APP_CRUISE_MPS;
    m->cargo = COLOR_NONE;
    m->fault = "";
    m->pending_beep = MIS_BEEP_NONE;
    m->state = MIS_BOOT;
    m->since_ms = now_ms;
    m->entered = true;
}

void Mission_Step(Mission_t *m, const MissionIn_t *in, MissionOut_t *out) {
    const MissionState_t before = m->state;

    *out = (MissionOut_t){0}; /* default: brake, no action */
    out->drive = MIS_DRIVE_BRAKE;
    out->bias = LINE_BIAS_NONE;

    if (in->line_ok) {
        m->last_pos = in->pos;
    }

    if (!handle_command(m, in, out)) {
        switch (m->state) {
        case MIS_BOOT:
            if (in_state_ms(m, in) >= APP_BOOT_WAIT_MS) {
                out->color_baseline = true; /* bay is empty at boot */
                m->calib_tries = 0U;
                start_calibration(m, in, out);
            }
            break;
        case MIS_CALIB:
            st_calib(m, in, out);
            break;
        case MIS_ALIGN:
            st_align(m, in, out);
            break;
        case MIS_START_DELAY:
            if (in_state_ms(m, in) >= APP_START_DELAY_MS) {
                m->leg_start_mm = in->dist_mm;
                enter(m, MIS_TO_LOAD, in->now_ms, MIS_BEEP_NONE);
            }
            break;
        case MIS_TO_LOAD:
            st_to_load(m, in, out);
            break;
        case MIS_STOP_AT_LOAD:
            if (stop_at(m, in, out)) {
                enter(m, MIS_WAIT_LOAD, in->now_ms, MIS_BEEP_NONE);
            }
            break;
        case MIS_WAIT_LOAD:
            st_wait_load(m, in);
            break;
        case MIS_LOAD_DELAY:
            st_load_delay(m, in);
            break;
        case MIS_DELIVER:
            st_deliver(m, in, out);
            break;
        case MIS_LOST:
            st_lost(m, in, out);
            break;
        case MIS_STOP_AT_END:
            if (stop_at(m, in, out)) {
                enter(m, MIS_DONE, in->now_ms, MIS_BEEP_DONE);
            }
            break;
        case MIS_DONE:
        case MIS_STOPPED:
        case MIS_FAULT:
        case MIS_STATE_COUNT:
        default:
            break;
        }
    }

    if (m->state == before) {
        m->entered = false; /* stayed in the state for a full step */
    }
    if (m->pending_beep != MIS_BEEP_NONE) {
        out->beep = m->pending_beep; /* beeps use the motor coil: car must stand still */
        out->drive = MIS_DRIVE_BRAKE;
        m->pending_beep = MIS_BEEP_NONE;
    }
}

const char *Mission_StateName(MissionState_t s) {
    return (s < MIS_STATE_COUNT) ? k_names[s] : "?";
}
