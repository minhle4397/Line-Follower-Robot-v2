/**
 * @file    cmd.h
 * @brief   Text command parser for the USB console (pure C, unit-tested).
 *
 * Grammar (case-insensitive, surrounding spaces ignored):
 *   start | stop | cal | get | help | beep
 *   kp=<float> | ki=<float> | kd=<float>     steering PID
 *   wkp=<float> | wki=<float>                wheel speed PI
 *   speed=<m/s> | tele=<0|1>
 */
#ifndef CMD_H
#define CMD_H

typedef enum {
    CMD_NONE = 0, /* empty line */
    CMD_START,
    CMD_STOP,
    CMD_CAL,
    CMD_GET,
    CMD_HELP,
    CMD_BEEP,
    CMD_SET_KP,
    CMD_SET_KI,
    CMD_SET_KD,
    CMD_SET_WKP,
    CMD_SET_WKI,
    CMD_SET_SPEED,
    CMD_SET_TELE,
    CMD_BAD_VALUE, /* known key, value not a number */
    CMD_UNKNOWN
} Cmd_Type_t;

typedef struct {
    Cmd_Type_t type;
    float value; /* valid for CMD_SET_* only */
} Cmd_t;

Cmd_t Cmd_Parse(const char *line);

#endif /* CMD_H */
