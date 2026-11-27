/**
 * @file pid.h
 * @brief Discrete PID controller with integral anti-windup
 */
#ifndef PID_H
#define PID_H

#include <stdbool.h>

typedef struct {
    float kp;
    float ki;
    float kd;
    float i_max;    // integral limit
    float out_max;  // output limit
    float integ;    // state
    float prev_err; // state
    bool first;     // true sau Pid_Reset
} Pid_t;

void Pid_Reset(Pid_t *p);
float Pid_Update(Pid_t *p, float err, float dt);

#endif
