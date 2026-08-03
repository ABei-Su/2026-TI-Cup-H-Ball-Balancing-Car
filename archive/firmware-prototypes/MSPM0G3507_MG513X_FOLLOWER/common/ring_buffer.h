#ifndef RING_BUFFER_H
#define RING_BUFFER_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint8_t *storage;
    uint16_t capacity;
    volatile uint16_t head;
    volatile uint16_t tail;
    volatile uint32_t overflow_count;
} ring_buffer_t;

void ring_buffer_init(ring_buffer_t *buffer, uint8_t *storage, uint16_t capacity);
bool ring_buffer_push_isr(ring_buffer_t *buffer, uint8_t value);
bool ring_buffer_pop(ring_buffer_t *buffer, uint8_t *value);
uint32_t ring_buffer_overflow_count(const ring_buffer_t *buffer);

#endif
