/**
 * @file mission.h
 * @brief Mission state machine of the delivery robot (pure C, unit-tested).
 *
 * The mission does not touch any hardware: every control period app.c fills a
 * MissionIn_t from the sensors, calls Mission_Step() and applies the returned
 * MissionOut_t (wheel speeds, line bias, calibration, beeps). This makes the
 * whole behaviour testable on the PC with scripted inputs.
 *
 *   BOOT -> CALIB -> ALIGN -> START_DELAY -> TO_LOAD -> STOP_AT_LOAD -> WAIT_LOAD
 *        -> LOAD_DELAY -> DELIVER -> STOP_AT_END -> DONE
 *   any line loss: LOST (short search) -> back, or FAULT
 *   "stop" command: STOPPED from any state
 */
#ifndef MISSION_H
#define MISSION_H

#include <stdbool.h>
#include <stdint.h>

#include "color_algo.h"
#include "line_algo.h"

typedef enum {
    MIS_BOOT = 0,
    MIS_CALIB,
    MIS_ALIGN,
    MIS_START_DELAY,
    MIS_TO_LOAD,
    MIS_STOP_AT_LOAD,
    MIS_WAIT_LOAD,
    MIS_LOAD_DELAY,
    MIS_DELIVER,
    MIS_LOST,
    MIS_STOP_AT_END,
    MIS_DONE,
    MIS_STOPPED,
    MIS_FAULT,
    MIS_STATE_COUNT
} MissionState_t;

typedef enum { MIS_CMD_NONE = 0, MIS_CMD_START, MIS_CMD_STOP, MIS_CMD_CAL } MissionCmd_t;

typedef enum {
    MIS_DRIVE_BRAKE = 0, /* both wheels braked                      */
    MIS_DRIVE_FOLLOW,    /* follow the line at v_mps with bias      */
    MIS_DRIVE_WHEELS     /* wheel speeds v_left / v_right (no line) */
} MissionDrive_t;

typedef enum {
    MIS_BEEP_NONE = 0,
    MIS_BEEP_CALIB,   /* 1 short: calibration starts         */
    MIS_BEEP_READY,   /* 2 short: calibrated, aligned        */
    MIS_BEEP_RED,     /* 1 low: red package                  */
    MIS_BEEP_BLUE,    /* 2 high: blue package                */
    MIS_BEEP_UNKNOWN, /* 3 short: package color not readable */
    MIS_BEEP_DONE,    /* 1 long: arrived                     */
    MIS_BEEP_FAULT    /* 3 low: fault                        */
} MissionBeep_t;

/** Sensor values for one control period. */
typedef struct {
    uint32_t now_ms;
    MissionCmd_t cmd;
    bool line_calibrated;
    bool line_ok; /* a line is seen (with the bias of the last output)   */
    int16_t pos;  /* -2000 (left) .. +2000 (right)                       */
    int32_t line_sum;
    float dist_mm;   /* mean distance of both wheels since boot             */
    float turn_mm;   /* (right - left) / 2 since boot, + = turned left (CCW) */
    float speed_mps; /* mean measured wheel speed                           */
    bool color_ok;   /* color sensor answers                                */
    bool package;    /* debounced: something is on the cargo bay            */
    Color_t color;   /* debounced color of the package                      */
} MissionIn_t;

/** What the application must do during this control period. */
typedef struct {
    MissionDrive_t drive;
    float v_mps;         /* FOLLOW: forward speed                     */
    LineBias_t bias;     /* FOLLOW: which branch at a fork            */
    bool follow_reset;   /* FOLLOW: reset the steering PID            */
    float v_left_mps;    /* WHEELS                                    */
    float v_right_mps;   /* WHEELS                                    */
    bool calib_reset;    /* start a new line sensor calibration       */
    bool calib_sample;   /* feed one calibration sample               */
    bool color_baseline; /* store the clear value of the empty bay    */
    MissionBeep_t beep;  /* executed by app.c while the car is braked */
} MissionOut_t;

typedef struct {
    float cruise_mps; /* follow speed outside the slow zones (console: speed=) */
    MissionState_t state;
    uint32_t since_ms;        /* time the current state was entered */
    bool entered;             /* true during the first step of a state */
    MissionState_t lost_from; /* state to return to after LOST      */
    /* calibration */
    uint8_t calib_leg;
    uint8_t calib_tries;
    float turn_ref_mm;
    /* alignment / settling */
    bool hold;
    uint32_t hold_since_ms;
    /* distances */
    float leg_start_mm;
    float stop_target_mm;
    float heading_ref_mm;
    uint8_t cross_ticks;
    /* package */
    Color_t cargo;
    bool unknown_beeped;
    /* line lost */
    int16_t last_pos;
    const char *fault; /* reason of the last FAULT, for the console */
    MissionBeep_t pending_beep;
} Mission_t;

void Mission_Init(Mission_t *m, uint32_t now_ms);
void Mission_Step(Mission_t *m, const MissionIn_t *in, MissionOut_t *out);

const char *Mission_StateName(MissionState_t s);

#endif /* MISSION_H */
