#include "common/ring_buffer.h"

void ring_buffer_init(ring_buffer_t *buffer, uint8_t *storage, uint16_t capacity)
{
    buffer->storage = storage;
    buffer->capacity = capacity;
    buffer->head = 0U;
    buffer->tail = 0U;
    buffer->overflow_count = 0U;
}

bool ring_buffer_push_isr(ring_buffer_t *buffer, uint8_t value)
{
    uint16_t next = (uint16_t)(buffer->head + 1U);
    if (next >= buffer->capacity) {
        next = 0U;
    }
    if (next == buffer->tail) {
        buffer->overflow_count++;
        return false;
    }
    buffer->storage[buffer->head] = value;
    buffer->head = next;
    return true;
}

bool ring_buffer_pop(ring_buffer_t *buffer, uint8_t *value)
{
    uint16_t tail = buffer->tail;
    if (tail == buffer->head) {
        return false;
    }
    *value = buffer->storage[tail];
    tail++;
    if (tail >= buffer->capacity) {
        tail = 0U;
    }
    buffer->tail = tail;
    return true;
}

uint32_t ring_buffer_overflow_count(const ring_buffer_t *buffer)
{
    return buffer->overflow_count;
}
