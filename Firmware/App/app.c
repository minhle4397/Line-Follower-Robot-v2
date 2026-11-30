/**
 * @file app.c
 * @brief Application layer: sensors -> mission -> cascade control -> motors.
 *
 * Layering rule: this file only includes ECU-abstraction and service headers,
 * never stm32f1xx_hal.h. The decisions are made by mission.c (pure C,
 * unit-tested); this file only moves data between the drivers and the mission
 * and runs the two control loops:
 *
 *   line pos --> steering PID --> wheel speed set points --> wheel PI (x2) --> duty
 *   (outer loop, 200 Hz)                                     (inner loop, encoders)
 */
#include "app.h"
#include "app_config.h"
#include "mission.h"

#include "color_sensor.h"
#include "encoder.h"
#include "line_sensor.h"
#include "motor.h"

#include "cmd.h"
#include "debounce.h"
#include "log.h"
#include "pid.h"
#include "scheduler.h"
#include "systime.h"

#include <stdbool.h>
#include <stdint.h>

/* ---- Wiring (check during bring-up) --------------------------------------- */
#define APP_MOTOR_LEFT MOTOR_A
#define APP_MOTOR_RIGHT MOTOR_B
#define APP_ENC_LEFT ENCODER_A
#define APP_ENC_RIGHT ENCODER_B

enum { WHEEL_L = 0, WHEEL_R, WHEEL_COUNT };

typedef struct {
    Mission_t mission;
    MissionIn_t in;
    MissionOut_t out;
    MissionCmd_t pending_cmd;
    MissionState_t last_state;

    LineReading_t line;
    Pid_t steer;
    Pid_t wheel[WHEEL_COUNT];
    float v_ramp[WHEEL_COUNT]; /* speed set point after the acceleration limit */
    float v_meas[WHEEL_COUNT];

    bool color_ok;
    ColorRaw_t color_raw;
    uint16_t empty_clear;
    bool empty_valid;
    Debounce_t present;
    Debounce_t color;

    bool telemetry_on;
} App_Ctx_t;

static App_Ctx_t s_app;

/* -------------------------------------------------------------------------- */
/* Helpers                                                                    */
/* -------------------------------------------------------------------------- */
static long milli(float x) {
    return (long)(x * 1000.0f); /* newlib-nano has no %f */
}

static float clampf(float x, float lim) {
    if (x > lim) {
        return lim;
    }
    if (x < -lim) {
        return -lim;
    }
    return x;
}

static void wheel_pid_init(Pid_t *p, float kp, float ki) {
    *p = (Pid_t){.kp = kp,
                 .ki = ki,
                 .kd = 0.0f,
                 .i_max = (ki > 0.0f) ? (300.0f / ki) : 0.0f, /* KI * I_MAX = 300 */
                 .out_max = (float)MOTOR_DUTY_MAX};
    Pid_Reset(p);
}

static void beep(uint8_t n, uint16_t freq_hz, uint16_t ms) {
    for (uint8_t i = 0U; i < n; i++) {
        Motor_Beep(freq_hz, ms);
        SysTime_DelayMs(60U);
    }
}

static void play(MissionBeep_t b) {
    switch (b) {
    case MIS_BEEP_CALIB:
        beep(1U, 1000U, 80U);
        break;
    case MIS_BEEP_READY:
        beep(2U, 1500U, 60U);
        break;
    case MIS_BEEP_RED:
        beep(1U, 600U, 250U);
        break;
    case MIS_BEEP_BLUE:
        beep(2U, 2000U, 80U);
        break;
    case MIS_BEEP_UNKNOWN:
        beep(3U, 1200U, 60U);
        break;
    case MIS_BEEP_DONE:
        beep(1U, 1000U, 500U);
        break;
    case MIS_BEEP_FAULT:
        beep(3U, 400U, 120U);
        break;
    case MIS_BEEP_NONE:
    default:
        break;
    }
}

/* -------------------------------------------------------------------------- */
/* Cascade control                                                            */
/* -------------------------------------------------------------------------- */
static void brake(void) {
    Motor_BrakeAll();
    for (uint32_t i = 0U; i < (uint32_t)WHEEL_COUNT; i++) {
        Pid_Reset(&s_app.wheel[i]);
        s_app.v_ramp[i] = 0.0f;
    }
}

/* Inner loop: each wheel follows its speed set point (feed-forward + PI). */
static void wheels(float v_left, float v_right) {
    const float target[WHEEL_COUNT] = {v_left, v_right};
    const Motor_Id_t motor[WHEEL_COUNT] = {APP_MOTOR_LEFT, APP_MOTOR_RIGHT};
    const float step = APP_ACCEL_MPS2 * APP_CTRL_DT_S;

    for (uint32_t i = 0U; i < (uint32_t)WHEEL_COUNT; i++) {
        s_app.v_ramp[i] += clampf(target[i] - s_app.v_ramp[i], step);
        const float ff = s_app.v_ramp[i] / APP_V_MAX_MPS * (float)MOTOR_DUTY_MAX;
        const float fb =
            Pid_Update(&s_app.wheel[i], s_app.v_ramp[i] - s_app.v_meas[i], APP_CTRL_DT_S);
        const float duty = clampf(ff + fb, (float)MOTOR_DUTY_MAX);
        Motor_SetDuty(motor[i], (int16_t)duty);
    }
}

static void actuate(const MissionOut_t *out) {
    switch (out->drive) {
    case MIS_DRIVE_FOLLOW: {
        if (out->follow_reset) {
            Pid_Reset(&s_app.steer);
        }
        /* Outer loop: u is a per-mille duty difference (as tuned in sim/). */
        const float u =
            s_app.line.ok ? Pid_Update(&s_app.steer, (float)s_app.line.pos, APP_CTRL_DT_S) : 0.0f;
        const float dv = u / (float)MOTOR_DUTY_MAX * APP_V_MAX_MPS;
        wheels(out->v_mps + dv, out->v_mps - dv); /* line on the right: left wheel faster */
        break;
    }
    case MIS_DRIVE_WHEELS:
        wheels(out->v_left_mps, out->v_right_mps);
        break;
    case MIS_DRIVE_BRAKE:
    default:
        brake();
        break;
    }
}

/* -------------------------------------------------------------------------- */
/* Tasks                                                                      */
/* -------------------------------------------------------------------------- */
static void task_control(void) {
    MissionIn_t *in = &s_app.in;

    /* 1. Sensors */
    Encoder_Update();
    LineSensor_Read(s_app.out.bias, &s_app.line); /* bias chosen in the last period */
    const float dl = Encoder_GetDistanceMm(APP_ENC_LEFT);
    const float dr = Encoder_GetDistanceMm(APP_ENC_RIGHT);
    s_app.v_meas[WHEEL_L] = Encoder_GetSpeedMps(APP_ENC_LEFT);
    s_app.v_meas[WHEEL_R] = Encoder_GetSpeedMps(APP_ENC_RIGHT);

    in->now_ms = SysTime_Ms();
    in->cmd = s_app.pending_cmd;
    s_app.pending_cmd = MIS_CMD_NONE;
    in->line_calibrated = LineSensor_IsCalibrated();
    in->line_ok = s_app.line.ok;
    in->pos = s_app.line.pos;
    in->line_sum = s_app.line.sum;
    in->dist_mm = 0.5f * (dl + dr);
    in->turn_mm = 0.5f * (dr - dl);
    in->speed_mps = 0.5f * (s_app.v_meas[WHEEL_L] + s_app.v_meas[WHEEL_R]);
    in->color_ok = s_app.color_ok;
    in->package = (s_app.present.value != 0);
    in->color = (Color_t)s_app.color.value;

    /* 2. Decide */
    Mission_Step(&s_app.mission, in, &s_app.out);

    /* 3. Act */
    if (s_app.out.calib_reset) {
        LineSensor_CalibrationStart();
    }
    if (s_app.out.calib_sample) {
        LineSensor_CalibrationStep();
    }
    if (s_app.out.color_baseline && s_app.color_ok) {
        s_app.empty_clear = s_app.color_raw.c;
        s_app.empty_valid = true;
    }
    actuate(&s_app.out);

    if (s_app.mission.state != s_app.last_state) {
        Log_Printf("state %s -> %s\r\n", Mission_StateName(s_app.last_state),
                   Mission_StateName(s_app.mission.state));
        if (s_app.mission.state == MIS_FAULT) {
            Log_Printf("FAULT: %s\r\n", s_app.mission.fault);
        }
        s_app.last_state = s_app.mission.state;
    }
    if (s_app.out.beep != MIS_BEEP_NONE) {
        play(s_app.out.beep); /* blocking, the car is braked */
    }
}

static void task_color(void) {
    const uint32_t now = SysTime_Ms();

    if (!s_app.color_ok || !ColorSensor_Read(&s_app.color_raw)) {
        (void)Debounce_Update(&s_app.present, 0, now);
        return;
    }
    const bool present =
        s_app.empty_valid && ColorAlgo_IsPresent(s_app.color_raw.c, s_app.empty_clear);
    (void)Debounce_Update(&s_app.present, present ? 1 : 0, now);
    (void)Debounce_Update(&s_app.color, (int32_t)ColorAlgo_Classify(&s_app.color_raw), now);
}

static void print_params(void) {
    uint16_t raw[LINE_N];
    LineSensor_GetRaw(raw);

    Log_Printf("state=%s fault='%s' cal=%d dropped=%lu\r\n", Mission_StateName(s_app.mission.state),
               s_app.mission.fault, LineSensor_IsCalibrated() ? 1 : 0,
               (unsigned long)Log_GetDroppedCount());
    Log_Printf("steer kp=%ld ki=%ld kd=%ld wheel kp=%ld ki=%ld (x1000) cruise=%ld mm/s\r\n",
               milli(s_app.steer.kp), milli(s_app.steer.ki), milli(s_app.steer.kd),
               milli(s_app.wheel[0].kp), milli(s_app.wheel[0].ki), milli(s_app.mission.cruise_mps));
    Log_Printf("adc=%u,%u,%u,%u,%u pos=%d sum=%ld\r\n", raw[0], raw[1], raw[2], raw[3], raw[4],
               s_app.line.pos, (long)s_app.line.sum);
    Log_Printf("dist=%ld mm turn=%ld mm v=%ld,%ld mm/s\r\n", (long)s_app.in.dist_mm,
               (long)s_app.in.turn_mm, milli(s_app.v_meas[WHEEL_L]), milli(s_app.v_meas[WHEEL_R]));
    Log_Printf("color_sensor=%d rgbc=%u,%u,%u,%u empty_c=%u package=%ld color=%s\r\n",
               s_app.color_ok ? 1 : 0, s_app.color_raw.r, s_app.color_raw.g, s_app.color_raw.b,
               s_app.color_raw.c, s_app.empty_clear, (long)s_app.present.value,
               ColorAlgo_Name((Color_t)s_app.color.value));
}

static void print_help(void) {
    Log_Printf("cmds: start stop cal get beep help tele=<0|1>\r\n");
    Log_Printf("      kp= ki= kd= (steering)  wkp= wki= (wheel speed)  speed=<m/s>\r\n");
}

static bool car_braked(void) {
    return s_app.out.drive == MIS_DRIVE_BRAKE;
}

static void handle_command(const Cmd_t *cmd) {
    bool changed = false;

    switch (cmd->type) {
    case CMD_START:
        s_app.pending_cmd = MIS_CMD_START;
        break;
    case CMD_STOP:
        s_app.pending_cmd = MIS_CMD_STOP;
        break;
    case CMD_CAL:
        s_app.pending_cmd = MIS_CMD_CAL;
        break;
    case CMD_GET:
        print_params();
        break;
    case CMD_HELP:
        print_help();
        break;
    case CMD_BEEP:
        if (car_braked()) {
            Motor_Beep(1000U, 150U);
        }
        break;
    case CMD_SET_KP:
    case CMD_SET_KI:
    case CMD_SET_KD:
        if (cmd->value < 0.0f) {
            Log_Printf("ERR gain must be >= 0\r\n");
        } else {
            if (cmd->type == CMD_SET_KP) {
                s_app.steer.kp = cmd->value;
            } else if (cmd->type == CMD_SET_KI) {
                s_app.steer.ki = cmd->value;
                s_app.steer.i_max = (cmd->value > 0.0f) ? (200.0f / cmd->value) : 0.0f;
            } else {
                s_app.steer.kd = cmd->value;
            }
            changed = true;
        }
        break;
    case CMD_SET_WKP:
    case CMD_SET_WKI:
        if (cmd->value < 0.0f) {
            Log_Printf("ERR gain must be >= 0\r\n");
            break;
        }
        for (uint32_t i = 0U; i < (uint32_t)WHEEL_COUNT; i++) {
            const float kp = (cmd->type == CMD_SET_WKP) ? cmd->value : s_app.wheel[i].kp;
            const float ki = (cmd->type == CMD_SET_WKI) ? cmd->value : s_app.wheel[i].ki;
            wheel_pid_init(&s_app.wheel[i], kp, ki);
        }
        changed = true;
        break;
    case CMD_SET_SPEED:
        if ((cmd->value < APP_MIN_SPEED_MPS) || (cmd->value > 0.8f)) {
            Log_Printf("ERR speed 0.1 .. 0.8 m/s\r\n");
        } else {
            s_app.mission.cruise_mps = cmd->value;
            changed = true;
        }
        break;
    case CMD_SET_TELE:
        s_app.telemetry_on = (cmd->value != 0.0f);
        if (s_app.telemetry_on) {
            Log_Printf("T,ms,state,pos,sum,v_l,v_r,duty_l,duty_r,dist,package,color\r\n");
        }
        break;
    case CMD_BAD_VALUE:
        Log_Printf("ERR bad value\r\n");
        break;
    case CMD_UNKNOWN:
        Log_Printf("ERR unknown command, try 'help'\r\n");
        break;
    case CMD_NONE:
    default:
        break;
    }
    if (changed) {
        Log_Printf("OK\r\n");
    }
}

static void task_comm(void) {
    char line[40];

    while (Log_ReadLine(line, (uint32_t)sizeof(line))) {
        const Cmd_t cmd = Cmd_Parse(line);
        handle_command(&cmd);
    }
}

static void task_telemetry(void) {
    if (!s_app.telemetry_on) {
        return;
    }
    Log_Printf("T,%lu,%s,%d,%ld,%ld,%ld,%d,%d,%ld,%ld,%s\r\n", (unsigned long)SysTime_Ms(),
               Mission_StateName(s_app.mission.state), s_app.line.pos, (long)s_app.line.sum,
               milli(s_app.v_meas[WHEEL_L]), milli(s_app.v_meas[WHEEL_R]),
               Motor_GetDuty(APP_MOTOR_LEFT), Motor_GetDuty(APP_MOTOR_RIGHT),
               (long)s_app.in.dist_mm, (long)s_app.present.value,
               ColorAlgo_Name((Color_t)s_app.color.value));
}

/* clang-format off */
static Sched_Task_t s_tasks[] = {
    {"ctrl",  task_control,   APP_CTRL_PERIOD_MS,  0U, 0U},
    {"color", task_color,     APP_COLOR_PERIOD_MS, 0U, 0U},
    {"comm",  task_comm,      APP_COMM_PERIOD_MS,  0U, 0U},
    {"tele",  task_telemetry, APP_TELE_PERIOD_MS,  0U, 0U},
};
/* clang-format on */
#define APP_TASK_COUNT ((uint32_t)(sizeof(s_tasks) / sizeof(s_tasks[0])))

/* -------------------------------------------------------------------------- */
/* Public API                                                                 */
/* -------------------------------------------------------------------------- */
void App_Init(void) {
    const uint32_t now = SysTime_Ms();

    s_app.steer = (Pid_t){.kp = APP_STEER_KP,
                          .ki = APP_STEER_KI,
                          .kd = APP_STEER_KD,
                          .i_max = APP_STEER_I_MAX,
                          .out_max = APP_STEER_OUT_MAX};
    Pid_Reset(&s_app.steer);
    for (uint32_t i = 0U; i < (uint32_t)WHEEL_COUNT; i++) {
        wheel_pid_init(&s_app.wheel[i], APP_WHEEL_KP, APP_WHEEL_KI);
    }
    Debounce_Init(&s_app.present, 0, APP_PRESENT_HOLD_MS, now);
    Debounce_Init(&s_app.color, (int32_t)COLOR_NONE, APP_COLOR_HOLD_MS, now);

    Log_Init();
    Motor_Init();
    Encoder_Init();
    LineSensor_Init();
    s_app.color_ok = ColorSensor_Init(); /* checked again at the loading zone */

    Mission_Init(&s_app.mission, now);
    s_app.last_state = s_app.mission.state;
    Sched_Init(s_tasks, APP_TASK_COUNT, now);
}

void App_Run(void) {
    Sched_Run(s_tasks, APP_TASK_COUNT, SysTime_Ms());
}
