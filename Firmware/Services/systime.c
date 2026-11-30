/**
 * @file    systime.c
 */
#include "systime.h"
#include "main.h"

uint32_t SysTime_Ms(void) {
    return HAL_GetTick();
}

void SysTime_DelayMs(uint32_t ms) {
    HAL_Delay(ms);
}
