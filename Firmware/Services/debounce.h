/**
 * @file debounce.h
 * @brief Accept a new value only after it has been stable for a minimum time.
 *
 * Used for slow, noisy decisions such as "a package is on the car" or
 * "the color is red". Pure C, unit-tested on the host.
 */
#ifndef DEBOUNCE_H
#define DEBOUNCE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t hold_ms;  /* how long a new value must stay the same     */
    int32_t value;     /* accepted (debounced) value                  */
    int32_t candidate; /* last raw value seen                         */
    uint32_t since_ms; /* when the candidate first appeared           */
} Debounce_t;

void Debounce_Init(Debounce_t *d, int32_t initial, uint32_t hold_ms, uint32_t now_ms);

/** @return the debounced value after taking @p sample into account. */
int32_t Debounce_Update(Debounce_t *d, int32_t sample, uint32_t now_ms);

#endif /* DEBOUNCE_H */
