#ifndef MIPI_FORMAT_H
#define MIPI_FORMAT_H

#include <stdint.h>
#include <string.h>

/* All LCD0 sources use the same surface. One RAW16 row fills one Y row. */
enum {
    MIPI_IMAGE_WIDTH = 640, MIPI_HEIGHT = 480,
    MIPI_WIDTH = 2 * MIPI_IMAGE_WIDTH,
    MIPI_Y_BYTES = MIPI_WIDTH * MIPI_HEIGHT,
    MIPI_NV12_BYTES = MIPI_Y_BYTES * 3 / 2,
    /* Leave two blocks for scanout and the producer outside the waiting queue. */
    MIPI_QUEUE_DEPTH = 3, MIPI_POOL_BLOCKS = MIPI_QUEUE_DEPTH + 2
};

/* NT533 stores RAW16 low byte first, the same order used on MIPI. */
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error "MIPI RAW16 copy requires little-endian samples"
#endif

/* Neutral Cb/Cr makes each byte in Y a grayscale RGB pixel. */
static inline void mipi_pack_raw16(uint8_t *nv12, const uint16_t *raw)
{
    memcpy(nv12, raw, MIPI_Y_BYTES);
    memset(nv12 + MIPI_Y_BYTES, 128, MIPI_Y_BYTES / 2);
}

#endif
