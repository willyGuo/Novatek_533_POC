#ifndef FFC_SHADING_MATH_H
#define FFC_SHADING_MATH_H

#include <stdint.h>
#include <stddef.h>

/* C = (open - mean(open)) - (shutter - mean(shutter)).
 * Compute in signed wide arithmetic; preserve the relative DC level. */
static inline int ffc_shading_build(const uint16_t *open_raw,
    const uint16_t *shutter_raw, int16_t *correction, size_t count,
    const unsigned char *exclude)
{
    size_t i;
    int64_t sum = 0;
    if (!open_raw || !shutter_raw || !correction || !count) return -1;
    int64_t valid = 0;
    for (i = 0; i < count; ++i) {
        if (exclude && (exclude[i >> 3] & (1U << (i & 7)))) continue;
        sum += (int32_t)open_raw[i] - (int32_t)shutter_raw[i];
        ++valid;
    }
    if (!valid) return -1;
    for (i = 0; i < count; ++i) {
        if (exclude && (exclude[i >> 3] & (1U << (i & 7)))) {
            correction[i] = 0;
            continue;
        }
        int64_t n = ((int64_t)open_raw[i] - shutter_raw[i]) * valid - sum;
        int64_t c = n >= 0 ? (n + valid / 2) / valid : -((-n + valid / 2) / valid);
        if (c < -32768 || c > 32767) return -1;
        correction[i] = (int16_t)c;
    }
    return 0;
}

#endif
