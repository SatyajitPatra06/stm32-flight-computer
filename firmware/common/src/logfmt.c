#include "logfmt.h"

#include <string.h>

#include "crc.h"

size_t logfmt_encode(uint8_t type, uint32_t t_ms, const void *payload, uint8_t len, uint8_t *out)
{
    if (len > LOG_MAX_PAYLOAD) return 0;
    out[0] = LOG_SYNC0;
    out[1] = LOG_SYNC1;
    out[2] = type;
    out[3] = len;
    out[4] = (uint8_t)t_ms;
    out[5] = (uint8_t)(t_ms >> 8);
    out[6] = (uint8_t)(t_ms >> 16);
    out[7] = (uint8_t)(t_ms >> 24);
    if (len) memcpy(out + LOG_HDR_LEN, payload, len);
    uint16_t crc = crc16_ccitt(0xFFFF, out + 2, (size_t)len + 6);
    out[LOG_HDR_LEN + len] = (uint8_t)crc;
    out[LOG_HDR_LEN + len + 1] = (uint8_t)(crc >> 8);
    return (size_t)LOG_HDR_LEN + len + 2;
}

void logfmt_decoder_init(logfmt_decoder_t *d)
{
    memset(d, 0, sizeof(*d));
}

/* Drop n bytes from the front of the buffer. */
static void shift(logfmt_decoder_t *d, size_t n)
{
    memmove(d->buf, d->buf + n, d->have - n);
    d->have -= n;
}

size_t logfmt_decode(logfmt_decoder_t *d, const uint8_t *data, size_t len,
                     void (*on_frame)(void *ctx, const log_frame_t *f), void *ctx)
{
    size_t frames = 0;
    while (len || d->have) {
        /* Top up the buffer. */
        size_t take = sizeof(d->buf) - d->have;
        if (take > len) take = len;
        memcpy(d->buf + d->have, data, take);
        d->have += take; data += take; len -= take;

        /* Find sync. */
        size_t i = 0;
        while (i + 1 < d->have && !(d->buf[i] == LOG_SYNC0 && d->buf[i + 1] == LOG_SYNC1)) i++;
        if (i + 1 >= d->have && !(d->have && d->buf[d->have - 1] == LOG_SYNC0)) i = d->have;
        if (i) { d->bytes_skipped += i; shift(d, i); }

        if (d->have < LOG_HDR_LEN) { if (!len) break; continue; }
        uint8_t plen = d->buf[3];
        if (plen > LOG_MAX_PAYLOAD) { d->bytes_skipped++; shift(d, 1); continue; }
        size_t flen = (size_t)LOG_HDR_LEN + plen + 2;
        if (d->have < flen) { if (!len) break; continue; }

        uint16_t want = (uint16_t)(d->buf[LOG_HDR_LEN + plen] | (d->buf[LOG_HDR_LEN + plen + 1] << 8));
        if (crc16_ccitt(0xFFFF, d->buf + 2, (size_t)plen + 6) != want) {
            d->crc_errors++;
            d->bytes_skipped++;
            shift(d, 1);
            continue;
        }
        log_frame_t f;
        f.type = d->buf[2];
        f.len = plen;
        f.t_ms = (uint32_t)d->buf[4] | ((uint32_t)d->buf[5] << 8) | ((uint32_t)d->buf[6] << 16) | ((uint32_t)d->buf[7] << 24);
        memcpy(f.payload, d->buf + LOG_HDR_LEN, plen);
        d->frames_ok++;
        frames++;
        if (on_frame) on_frame(ctx, &f);
        shift(d, flen);
    }
    return frames;
}
