/* Multi-producer, single-consumer byte queue between the tasks that create
 * log records and the logger task that writes them to the SD card. A push
 * is all-or-nothing: if a whole frame does not fit, it is dropped and
 * counted, so the file never contains half a frame. */
#ifndef LOGQ_H
#define LOGQ_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint8_t *buf;
    uint32_t size;          /* power of two */
    volatile uint32_t head; /* written by producers (inside critical section) */
    volatile uint32_t tail; /* written by the consumer only */
    volatile uint32_t dropped;
    volatile uint32_t high_water;
} logq_t;

bool logq_init(logq_t *q, uint8_t *buf, uint32_t size);
bool logq_push(logq_t *q, const uint8_t *data, size_t len);
size_t logq_pop(logq_t *q, uint8_t *out, size_t max);
uint32_t logq_used(const logq_t *q);

#endif
