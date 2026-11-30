/**
 * @file    cmd.c
 */
#include "cmd.h"
#include <ctype.h>
#include <stdlib.h>
#include <string.h>

#define CMD_MAX_LEN 32U

typedef struct {
    const char *name;
    Cmd_Type_t type;
} CmdEntry_t;

static const CmdEntry_t k_plain[] = {
    {"start", CMD_START}, {"stop", CMD_STOP}, {"cal", CMD_CAL},
    {"get", CMD_GET},     {"help", CMD_HELP}, {"beep", CMD_BEEP},
};

static const CmdEntry_t k_setters[] = {
    {"kp", CMD_SET_KP},   {"ki", CMD_SET_KI},       {"kd", CMD_SET_KD},     {"wkp", CMD_SET_WKP},
    {"wki", CMD_SET_WKI}, {"speed", CMD_SET_SPEED}, {"tele", CMD_SET_TELE},
};

#define ARRAY_LEN(a) (sizeof(a) / sizeof((a)[0]))

/* Copy @p in to @p out lower-cased, without leading/trailing whitespace. */
static void normalize(const char *in, char out[CMD_MAX_LEN + 1U]) {
    size_t n = 0U;

    while ((*in != '\0') && (isspace((unsigned char)*in) != 0)) {
        in++;
    }
    while ((*in != '\0') && (n < CMD_MAX_LEN)) {
        out[n++] = (char)tolower((unsigned char)*in);
        in++;
    }
    while ((n > 0U) && (isspace((unsigned char)out[n - 1U]) != 0)) {
        n--;
    }
    out[n] = '\0';
}

Cmd_t Cmd_Parse(const char *line) {
    Cmd_t cmd = {CMD_UNKNOWN, 0.0f};
    char buf[CMD_MAX_LEN + 1U];

    if (line == 0) {
        cmd.type = CMD_NONE;
        return cmd;
    }
    normalize(line, buf);
    if (buf[0] == '\0') {
        cmd.type = CMD_NONE;
        return cmd;
    }

    char *eq = strchr(buf, '=');
    if (eq == 0) {
        for (size_t i = 0U; i < ARRAY_LEN(k_plain); i++) {
            if (strcmp(buf, k_plain[i].name) == 0) {
                cmd.type = k_plain[i].type;
                break;
            }
        }
        return cmd;
    }

    *eq = '\0';
    const char *key = buf;
    const char *val = eq + 1;
    for (size_t i = 0U; i < ARRAY_LEN(k_setters); i++) {
        if (strcmp(key, k_setters[i].name) == 0) {
            char *end = 0;
            const float v = strtof(val, &end);
            if ((end == val) || (*end != '\0')) {
                cmd.type = CMD_BAD_VALUE;
            } else {
                cmd.type = k_setters[i].type;
                cmd.value = v;
            }
            break;
        }
    }
    return cmd;
}
