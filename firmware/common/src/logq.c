#include "logq.h"

#include "port.h"

bool logq_init(logq_t *q, uint8_t *buf, uint32_t size)
{
    if (size == 0 || (size & (size - 1)) != 0) return false;
    q->buf = buf;
    q->size = size;
    q->head = q->tail = 0;
    q->dropped = 0;
    q->high_water = 0;
    return true;
}

uint32_t logq_used(const logq_t *q)
{
    return q->head - q->tail;
}

bool logq_push(logq_t *q, const uint8_t *data, size_t len)
{
    bool ok = false;
    PORT_ENTER_CRITICAL();
    uint32_t used = q->head - q->tail;
    if (len <= q->size - used) {
        uint32_t h = q->head;
        for (size_t i = 0; i < len; i++) q->buf[(h + i) & (q->size - 1)] = data[i];
        q->head = h + (uint32_t)len;
        used += (uint32_t)len;
        if (used > q->high_water) q->high_water = used;
        ok = true;
    } else {
        q->dropped++;
    }
    PORT_EXIT_CRITICAL();
    return ok;
}

size_t logq_pop(logq_t *q, uint8_t *out, size_t max)
{
    uint32_t used = q->head - q->tail; /* head read once: a racing push only adds */
    PORT_COMPILER_BARRIER();           /* read data only after reading head */
    size_t n = used < max ? used : max;
    uint32_t t = q->tail;
    for (size_t i = 0; i < n; i++) out[i] = q->buf[(t + i) & (q->size - 1)];
    PORT_COMPILER_BARRIER();           /* finish reading before releasing space */
    q->tail = t + (uint32_t)n;
    return n;
}
