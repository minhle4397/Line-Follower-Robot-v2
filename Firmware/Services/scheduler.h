/**
 * @file    scheduler.h
 * @brief   Minimal cooperative time-triggered scheduler (pure C, unit-tested).
 *
 * Tasks run from the main loop, never from interrupts. A task that is late by
 * more than one full period counts as an overrun and is re-synchronized
 * instead of running several times in a row.
 */
#ifndef SCHEDULER_H
#define SCHEDULER_H

#include <stdint.h>

typedef void (*Sched_Fn_t)(void);

typedef struct {
    const char *name;
    Sched_Fn_t fn;
    uint32_t period_ms;
    uint32_t last_ms;  /* internal */
    uint32_t overruns; /* diagnostics */
} Sched_Task_t;

void Sched_Init(Sched_Task_t *tasks, uint32_t count, uint32_t now_ms);
void Sched_Run(Sched_Task_t *tasks, uint32_t count, uint32_t now_ms);

#endif /* SCHEDULER_H */
