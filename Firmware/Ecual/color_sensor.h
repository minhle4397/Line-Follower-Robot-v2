/**
 * @file    color_sensor.h
 * @brief   TCS34725 RGBC color sensor on I2C1 (PB8 = SCL, PB9 = SDA).
 */
#ifndef COLOR_SENSOR_H
#define COLOR_SENSOR_H

#include <stdbool.h>
#include "color_algo.h"

/** @return false if the sensor does not answer or the ID is wrong. */
bool ColorSensor_Init(void);
bool ColorSensor_IsPresent(void);
bool ColorSensor_Read(ColorRaw_t *out);

#endif /* COLOR_SENSOR_H */
