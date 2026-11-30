/**
 * @file encoder.h
 * @brief Quadrature encoders on TIM3 (A) and TIM4 (B), hardware encoder mode.
 */
#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>

typedef enum { ENCODER_A = 0, ENCODER_B, ENCODER_COUNT } Encoder_Id_t;

void Encoder_Init(void);

/**
 * @brief Sample the counters.
 * @note  Must be called before the 16-bit counter moves more than 32767 counts.
 */
void Encoder_Update(void);

int32_t Encoder_GetTotal(Encoder_Id_t id); /* counts since Encoder_Init      */
float Encoder_GetDistanceMm(Encoder_Id_t id);
float Encoder_GetSpeedMps(Encoder_Id_t id); /* average over the speed window */

#endif /* ENCODER_H */
