/**
 * @file    ring_buffer.h
 * @brief   Lock-free single-producer / single-consumer byte FIFO.
 *
 */
#ifndef RING_BUFFER_H
#define RING_BUFFER_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint8_t *buf;
    uint16_t size;          /* power of two, <= 32768 */
    volatile uint16_t head; /* free-running write index */
    volatile uint16_t tail; /* free-running read index  */
} RingBuf_t;

/** @return false if @p size is not a power of two (or 0 / too big). */
bool RingBuf_Init(RingBuf_t *rb, uint8_t *storage, uint16_t size);
bool RingBuf_Put(RingBuf_t *rb, uint8_t byte);  /* false if full  */
bool RingBuf_Get(RingBuf_t *rb, uint8_t *byte); /* false if empty */
uint16_t RingBuf_Count(const RingBuf_t *rb);
void RingBuf_Clear(RingBuf_t *rb); /* consumer side only */

#endif /* RING_BUFFER_H */
