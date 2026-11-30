/**
 * @file app_config.h
 * @brief Application tuning parameters.
 *
 * Steering values come from sim/ (see README). Values marked MEASURE must be
 * checked on the real track. Most gains can also be changed at runtime from
 * the USB console (kp=, ki=, kd=, wkp=, wki=, speed=).
 *
 * Pure macros, no includes: shared by the firmware, the unit tests and sim/.
 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* ---- Task periods ---------------------------------------------------------- */
#define APP_CTRL_PERIOD_MS 5U /* line following loop: 200 Hz */
#define APP_CTRL_DT_S 0.005f
#define APP_COLOR_PERIOD_MS 25U /* >= TCS34725 integration time (24 ms) */
#define APP_COMM_PERIOD_MS 10U
#define APP_TELE_PERIOD_MS 100U

/* ---- Steering PID (outer loop, input: line position -2000..2000) ----------- */
#define APP_STEER_KP 0.4f
#define APP_STEER_KI 1.0f
#define APP_STEER_KD 0.004f
#define APP_STEER_I_MAX 200.0f // KI * I_MAX = 200: half of OUT_MAX
#define APP_STEER_OUT_MAX 400.0f
#define APP_BASE_SPEED 250 // ~0.3 m/s (V_MAX ~1.2 m/s), used by sim/

/* The steering output u is a per-mille duty difference (as in sim/).
 * With the speed loop it becomes a wheel speed difference: u / 1000 * V_MAX. */
#define APP_V_MAX_MPS 1.2f /* wheel speed at duty 1000, 3S battery, loaded */

/* ---- Wheel speed PI (inner loop, one per wheel) ------------------------------
 * duty = feed-forward (v / V_MAX * 1000) + PI(v_set - v_measured)
 * Chosen with a motor-lag model: ~80 ms rise time, robust to tau 30..100 ms. */
#define APP_WHEEL_KP 600.0f    /* per-mille duty per m/s */
#define APP_WHEEL_KI 4000.0f   /* per-mille duty per m   */
#define APP_WHEEL_I_MAX 0.075f /* KI * I_MAX = 300 per-mille */
#define APP_ACCEL_MPS2 1.0f    /* speed ramp: limits current peaks (TB6612 1.2 A) */

/* ---- Speeds ---------------------------------------------------------------- */
#define APP_CRUISE_MPS 0.30f    /* margin ~2 mm on the +-3 mm tolerance (sim) */
#define APP_APPROACH_MPS 0.12f  /* before the loading bar and the line end   */
#define APP_MIN_SPEED_MPS 0.10f /* assignment: v >= 0.1 m/s                 */

/* ---- Boot and calibration ---------------------------------------------------- */
#define APP_BOOT_WAIT_MS 2500U    /* supply + sensors settle, hands away   */
#define APP_CALIB_SWEEP_MM 61.0f  /* wheel arc for 35 deg: 0.61 rad * 100 mm */
#define APP_CALIB_WHEEL_MPS 0.06f /* rotation speed of each wheel          */
#define APP_CALIB_PASSES 2U       /* left-right sweeps                     */
#define APP_CALIB_RETRIES 2U
#define APP_CALIB_TIMEOUT_MS 12000U
#define APP_ALIGN_TOL 120 /* |pos| below this = aligned (~2 mm)    */
#define APP_ALIGN_HOLD_MS 300U
#define APP_ALIGN_TIMEOUT_MS 4000U
#define APP_START_DELAY_MS 3000U

/* ---- Loading zone -------------------------------------------------------------- */
#define APP_LOAD_DIST_MM 2000.0f     /* MEASURE: start -> loading bar          */
#define APP_LOAD_SEARCH_MM 500.0f    /* look for the bar in DIST +- SEARCH     */
#define APP_SLOW_WINDOW_MM 300.0f    /* slow down this far before a target     */
#define APP_CROSSBAR_SUM 2400        /* MEASURE: normal line 1000-2000, bar ~3000 */
#define APP_CROSSBAR_TICKS 3U        /* consecutive control periods            */
#define APP_LOAD_STOP_OFFSET_MM 0.0f /* MEASURE: stop point after detection    */
#define APP_LOAD_STABLE_MS 1500U     /* package present this long = loaded     */
#define APP_LOAD_DELAY_MS 2000U      /* then wait, hands away                  */
#define APP_COLOR_HOLD_MS 200U       /* color must be stable this long         */
#define APP_PRESENT_HOLD_MS 100U     /* debounce of the presence signal        */

/* ---- Delivery and end of line -------------------------------------------------- */
#define APP_DELIVER_DIST_MM 3000.0f  /* MEASURE: loading bar -> end of line      */
#define APP_END_WINDOW_MM 400.0f     /* line loss before DIST - WINDOW = lost    */
#define APP_END_STOP_OFFSET_MM -4.0f /* MEASURE: sensor sees the end ~4 mm late  */

/* ---- Position control (stop at the bar / at the end) --------------------------- */
#define APP_POS_KP 4.0f /* m/s per m of remaining distance */
#define APP_POS_VMAX_MPS 0.10f
#define APP_POS_TOL_MM 1.5f
#define APP_POS_SETTLE_MS 200U
#define APP_POS_TIMEOUT_MS 3000U
#define APP_HEADING_KP 2.0f /* wheel m/s per m of heading error (straight moves) */

/* ---- Line lost ------------------------------------------------------------------ */
#define APP_LOST_TIMEOUT_MS 400U
#define APP_LOST_SPEED_MPS 0.10f
#define APP_LOST_TURN_MPS 0.08f

#endif /* APP_CONFIG_H */
