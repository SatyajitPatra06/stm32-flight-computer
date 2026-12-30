/* Helper for a UART receiving into a circular DMA buffer: hands the bytes
 * between the last read position and the DMA write position to a sink, in
 * one or two contiguous chunks. */
#ifndef DMARX_H
#define DMARX_H
#include <stddef.h>
#include <stdint.h>

typedef void (*dmarx_sink_t)(void *ctx, const uint8_t *data, size_t len);

/* `now` is size - NDTR. Returns the new read position. A full lap of the
 * buffer between two calls cannot be detected here: size the buffer so the
 * IDLE/half/complete interrupts always come first. */
size_t dmarx_consume(const uint8_t *buf, size_t size, size_t last, size_t now,
                     dmarx_sink_t sink, void *ctx);
#endif
