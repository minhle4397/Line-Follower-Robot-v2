/**
 * @file    ring_buffer.c
 */
#include "ring_buffer.h"

bool RingBuf_Init(RingBuf_t *rb, uint8_t *storage, uint16_t size) {
    if ((storage == 0) || (size == 0U) || (size > 32768U) || ((size & (size - 1U)) != 0U)) {
        return false;
    }
    rb->buf = storage;
    rb->size = size;
    rb->head = 0U;
    rb->tail = 0U;
    return true;
}

uint16_t RingBuf_Count(const RingBuf_t *rb) {
    return (uint16_t)(rb->head - rb->tail);
}

bool RingBuf_Put(RingBuf_t *rb, uint8_t byte) {
    const uint16_t head = rb->head;
    if ((uint16_t)(head - rb->tail) >= rb->size) {
        return false;
    }
    rb->buf[head & (uint16_t)(rb->size - 1U)] = byte;
    rb->head = (uint16_t)(head + 1U); /* publish after the data is written */
    return true;
}

bool RingBuf_Get(RingBuf_t *rb, uint8_t *byte) {
    const uint16_t tail = rb->tail;
    if (rb->head == tail) {
        return false;
    }
    *byte = rb->buf[tail & (uint16_t)(rb->size - 1U)];
    rb->tail = (uint16_t)(tail + 1U);
    return true;
}

void RingBuf_Clear(RingBuf_t *rb) {
    rb->tail = rb->head;
}
