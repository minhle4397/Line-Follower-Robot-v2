/**
 * @file pid.c
 */

#include "pid.h"
#include <stdbool.h>

static float clampf(float x, float lim) {
    if (x > lim) {
        return lim;
    }
    if (x < -lim) {
        return -lim;
    }
    return x;
}

void Pid_Reset(Pid_t *p) {
    p->integ = 0.0f;
    p->prev_err = 0.0f;
    p->first = true;
}

float Pid_Update(Pid_t *p, float err, float dt) {
    if (dt <= 0.0f) {
        return 0.0f;
    }
    if(p->first) {
        p->prev_err = err;
        p->first = false; //no derivative kick
    }
    p->integ = clampf(p->integ + (err * dt), p->i_max); // anti windup

    const float out = (p->kp * err) + (p->ki * p->integ) + (p->kd * (err - p->prev_err) / dt);
    p->prev_err = err;
    return clampf(out, p->out_max);
}
