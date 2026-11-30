/**
 * @file line_sensor.h
 * @brief 5-channel IR line sensor on ADC1 IN0..IN4 (continuous scan + DMA).
 */
#ifndef LINE_SENSOR_H
#define LINE_SENSOR_H

#include <stdbool.h>
#include <stdint.h>
#include "line_algo.h"

typedef struct {
    bool ok;     /* line seen */
    int16_t pos; /* -2000 (left) .. +2000 (right), valid if ok */
    int32_t sum; /* total blackness, 0 .. 5000 (cross bar detection) */
} LineReading_t;

void LineSensor_Init(void);

void LineSensor_CalibrationStart(void);
void LineSensor_CalibrationStep(void); /* call repeatedly while the car sweeps */
bool LineSensor_IsCalibrated(void);

/** Position and sum from ONE consistent snapshot of the 5 channels. */
void LineSensor_Read(LineBias_t bias, LineReading_t *out);
void LineSensor_GetRaw(uint16_t raw[LINE_N]);

#endif /* LINE_SENSOR_H */
