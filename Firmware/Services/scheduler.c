/**
 * @file    scheduler.c
 */
#include "scheduler.h"

void Sched_Init(Sched_Task_t *tasks, uint32_t count, uint32_t now_ms) {
    for (uint32_t i = 0U; i < count; i++) {
        tasks[i].last_ms = now_ms;
        tasks[i].overruns = 0U;
    }
}

void Sched_Run(Sched_Task_t *tasks, uint32_t count, uint32_t now_ms) {
    for (uint32_t i = 0U; i < count; i++) {
        Sched_Task_t *t = &tasks[i];
        const uint32_t elapsed = now_ms - t->last_ms; /* wrap-safe */

        if ((t->period_ms == 0U) || (elapsed < t->period_ms)) {
            continue;
        }
        if (elapsed >= (2U * t->period_ms)) {
            t->overruns++;
            t->last_ms = now_ms; /* re-sync, skip missed slots */
        } else {
            t->last_ms += t->period_ms; /* keep phase, no drift */
        }
        if (t->fn != 0) {
            t->fn();
        }
    }
}
