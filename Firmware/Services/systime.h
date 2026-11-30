/**
 * @file    systime.h
 * @brief   System time service, so that App/ never calls HAL directly.
 */
#ifndef SYSTIME_H
#define SYSTIME_H

#include <stdint.h>

uint32_t SysTime_Ms(void);
void SysTime_DelayMs(uint32_t ms);

#endif /* SYSTIME_H */
