/**
 * @file ecual_cfg.h
 * @brief Board-level configuration of the ECU Abstraction layer.
 *
 * Flip these switches during bring-up instead of editing driver code.
 */
#ifndef ECUAL_CFG_H
#define ECUAL_CFG_H

/* ---- Motors (TB6612FNG) -------------------------------------------------- */
/* Set to 1 if a positive duty makes the wheel spin backwards. */
#define MOTOR_A_REVERSED 0
#define MOTOR_B_REVERSED 0

/* ---- Encoders (TIM3 = A, TIM4 = B) --------------------------------------- */
/* Set to 1 if the count decreases while the wheel moves forward. */
#define ENCODER_A_REVERSED 0
#define ENCODER_B_REVERSED 0

/* JGB37-520, 11 pulses / motor turn, gear 30:1, timer counts 4 edges (x4). */
#define ENC_PPR_MOTOR 11U
#define ENC_QUAD_FACTOR 4U
#define GEAR_RATIO 30U
#define ENC_COUNTS_PER_REV (ENC_PPR_MOTOR * ENC_QUAD_FACTOR * GEAR_RATIO) /* 1320 */
#define WHEEL_DIAMETER_MM 85.0f
/* 0.2023 mm per count. Calibrate: drive 2 m, divide by the counts. */
#define MM_PER_COUNT (3.14159265f * WHEEL_DIAMETER_MM / (float)ENC_COUNTS_PER_REV)
#define WHEEL_BASE_MM 200.0f /* distance between the two wheels */

/* Encoder_Update() is called every ENCODER_SAMPLE_MS. Speed is the sum of the
 * last ENCODER_SPEED_WINDOW samples (20 ms): ~10 counts at 0.1 m/s. */
#define ENCODER_SAMPLE_MS 5U
#define ENCODER_SPEED_WINDOW 4U

/* ---- Line sensor (ADC1 IN0..IN4 = O1..O5) -------------------------------- */
/* 1 if the line gives a LOWER ADC value than the background. */
#define LINE_SENSOR_INVERTED 0
/* Index 0 must be the LEFT-most sensor (looking forward).
 * Set to 1 if O1 is on the right side of the car. */
#define LINE_SENSOR_MIRRORED 0
/* Minimum contrast (ADC counts) per channel for a valid calibration. */
#define LINE_SENSOR_MIN_SPAN 1000U

/* ---- Color sensor (TCS34725 on I2C1) ------------------------------------- */
#define COLOR_SENSOR_ATIME 0xF6U /* (256 - 246) * 2.4 ms = 24 ms */
#define COLOR_SENSOR_GAIN 0x01U  /* 0:1x 1:4x 2:16x 3:60x       */

#endif /* ECUAL_CFG_H */
