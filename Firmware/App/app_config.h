/**
 * @file app_config.h
 * @brief tuning parameter
 */

#ifndef APP_CONFIG_H
#define APP_CONFIG_H

// Task period
#define APP_CTRL_PERIOD_MS 5U // line following loop: 200Hz
#define APP_CTRL_DT_S 0.005f

// Steering PID
#define APP_STEER_KP 0.4f
#define APP_STEER_KI 1.0f
#define APP_STEER_KD 0.004f
#define APP_STEER_I_MAX 200.0f // KI*I_MAX = 200: half of OUT_MAX
#define APP_STEER_OUT_MAX 400.0f
#define APP_BASE_SPEED 250 //~0.3 m/s (V_MAX ~1.2 m/s)

#endif
