/**
 * @file debounce.c
 */
#include "debounce.h"

void Debounce_Init(Debounce_t *d, int32_t initial, uint32_t hold_ms, uint32_t now_ms) {
    d->hold_ms = hold_ms;
    d->value = initial;
    d->candidate = initial;
    d->since_ms = now_ms;
}

int32_t Debounce_Update(Debounce_t *d, int32_t sample, uint32_t now_ms) {
    if (sample != d->candidate) {
        d->candidate = sample; /* new value: restart the timer */
        d->since_ms = now_ms;
    }
    if ((d->candidate != d->value) && ((now_ms - d->since_ms) >= d->hold_ms)) {
        d->value = d->candidate; /* wrap-safe unsigned subtraction */
    }
    return d->value;
}
