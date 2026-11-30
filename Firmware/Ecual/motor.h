/**
 * @file    motor.h
 * @brief   DC motor driver for TB6612FNG (PWM on TIM1 CH1/CH2).
 */
#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

typedef enum { MOTOR_A = 0, MOTOR_B, MOTOR_COUNT } Motor_Id_t;

#define MOTOR_DUTY_MAX 1000 /* duty is expressed in per-mille */

void Motor_Init(void);

/** @param duty  -MOTOR_DUTY_MAX..+MOTOR_DUTY_MAX (sign = direction). */
void Motor_SetDuty(Motor_Id_t id, int16_t duty);
int16_t Motor_GetDuty(Motor_Id_t id);

void Motor_Coast(Motor_Id_t id); /* outputs off, wheel spins freely */
void Motor_Brake(Motor_Id_t id); /* short brake                      */
void Motor_BrakeAll(void);

/**
 * @brief Use the motor coil as a buzzer (the board has no LED/buzzer).
 * @note  BLOCKING. Only call while the car is standing still.
 */
void Motor_Beep(uint16_t freq_hz, uint16_t duration_ms);

#endif /* MOTOR_H */
