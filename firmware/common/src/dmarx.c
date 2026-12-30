#include "dmarx.h"

size_t dmarx_consume(const uint8_t *buf, size_t size, size_t last, size_t now,
                     dmarx_sink_t sink, void *ctx)
{
    if (now >= size) now = 0; /* NDTR reload race: size - 0 */
    if (last >= size) last = 0;
    if (now == last) return last;
    if (now > last) {
        sink(ctx, buf + last, now - last);
    } else {
        sink(ctx, buf + last, size - last);
        if (now) sink(ctx, buf, now);
    }
    return now;
}
