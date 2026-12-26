/* Pack disjoint Q4 preview rows before the ISP. Statistics use the unfiltered input. */
#include "../AGC/agc_frame.h"
#include "preview_pack.h"
#include "../Noise/nr_worker.h"
#include "../Noise/Temporal_NR/temporal_nr_kernel.h"
#include "../Noise/Spatial_NR/spatial_nr_kernel.h"
#if defined(__ARM_NEON) || defined(__ARM_NEON__) || defined(__aarch64__)
#include <arm_neon.h>
#define AGC_WEIGHTED_TONE_NEON 1
#endif

static int apply_lut(const uint16_t *input, size_t input_stride,
    uint16_t *output, size_t output_stride, uint32_t width, uint32_t height,
    const uint16_t lut[AGC_WEIGHTED_BINS], int q3);

int agc_weighted_apply_lut_u12(const uint16_t *input, size_t input_stride,
    uint16_t *output, size_t output_stride, uint32_t width, uint32_t height,
    const uint16_t lut[AGC_WEIGHTED_BINS])
{
    return apply_lut(input, input_stride, output, output_stride, width, height, lut, 0);
}

int agc_weighted_apply_lut_q3(const uint16_t *input, size_t input_stride,
    uint16_t *output, size_t output_stride, uint32_t width, uint32_t height,
    const uint16_t lut[AGC_WEIGHTED_BINS])
{
    return apply_lut(input, input_stride, output, output_stride, width, height, lut, 1);
}

static int apply_lut(const uint16_t *input, size_t input_stride,
    uint16_t *output, size_t output_stride, uint32_t width, uint32_t height,
    const uint16_t lut[AGC_WEIGHTED_BINS], int q3)
{
    if (!lut ||
        !weighted_frame_layout_valid(input, input_stride, width, height) ||
        !weighted_frame_layout_valid(output, output_stride, width, height) ||
        (input == output && input_stride != output_stride))
        return -1;
    for (uint32_t y = 0; y < height; y++) {
        const uint16_t *in = (const uint16_t *)((const uint8_t *)input + y * input_stride);
        uint16_t *out = (uint16_t *)((uint8_t *)output + y * output_stride);
        for (uint32_t x = 0; x < width; x++) {
            uint16_t pixel = in[x];
            if (!q3) {
                out[x] = lut[pixel > 4095U ? 4095U : pixel];
            } else {
                /* Interpolate before quantizing the exported AGC output. */
                unsigned i = pixel >> 3, f = pixel & 7U;
                out[x] = i >= 4095U ? lut[4095] :
                    (uint16_t)(((8U - f) * lut[i] + f * lut[i + 1] + 4U) >> 3);
            }
        }
    }
    return 0;
}

static inline uint16_t pack_tone_q4(uint16_t pixel, uint16_t offset, unsigned shift)
{
    uint32_t dn = pixel > offset ? pixel - offset : 0;
    uint32_t packed = dn << shift;
    return (uint16_t)(packed > 65520U ? 65520U : packed);
}

#ifdef AGC_WEIGHTED_TONE_NEON
static inline uint16x8_t pack_tone_q4x8(uint16x8_t pixels, uint16_t offset, unsigned shift)
{
    pixels = vqsubq_u16(pixels, vdupq_n_u16(offset));
    return vminq_u16(vqshlq_u16(pixels, vdupq_n_s16((int16_t)shift)), vdupq_n_u16(65520U));
}
#endif

/* Without Spatial NR, scale on input. With Spatial NR, defer scaling and
 * reuse the newly written temporal history, or stage Q4 in a rolling row. */
static inline __attribute__((always_inline)) void pack_input_row(const uint16_t *row,
    uint16_t *dst, size_t width, size_t index, uint16_t *stats, int input_q3,
    const TEMPORAL_NR_FRAME *filter, const AGC_WEIGHTED_TONE *tone)
{
    const unsigned shift = tone ? tone->input_gain_shift : 0;
    const uint16_t offset = tone ? tone->input_offset_dn << 4 : 0;
    size_t x = 0;
#ifdef AGC_WEIGHTED_TONE_NEON
    for (; width - x >= 8U; x += 8U) {
        uint16x8_t raw = vld1q_u16(row + x);
        uint16x8_t pixels = input_q3 ?
            vshlq_n_u16(vminq_u16(raw, vdupq_n_u16(4095U << 3)), 1) :
            vshlq_n_u16(vminq_u16(raw, vdupq_n_u16(4095)), 4);
        if (stats) vst1q_u16(stats + x, input_q3 ? vrshrq_n_u16(pixels, 4) : raw);
        pixels = temporal_nr_apply_q4x8(filter, index + x, pixels);
        if (tone) pixels = pack_tone_q4x8(pixels, offset, shift);
        if (dst) vst1q_u16(dst + x, pixels);
    }
#endif
    for (; x < width; ++x) {
        uint16_t raw = row[x];
        uint16_t pixel = input_q3 ?
            (uint16_t)((raw > 32760U ? 32760U : raw) << 1) :
            (uint16_t)((raw > 4095U ? 4095U : raw) << 4);
        if (stats) stats[x] = input_q3 ? (uint16_t)((pixel + 8U) >> 4) : raw;
        pixel = temporal_nr_apply_q4(filter, index + x, pixel);
        if (tone) pixel = pack_tone_q4(pixel, offset, shift);
        if (dst) dst[x] = pixel;
    }
}

static inline __attribute__((always_inline)) void pack_spatial_nr_level(
    const uint16_t *above, const uint16_t *center,
    const uint16_t *below, uint16_t *dst, uint32_t width, unsigned level,
    const AGC_WEIGHTED_TONE *tone)
{
    const unsigned shift = tone ? tone->input_gain_shift : 0;
    const uint16_t offset = tone ? tone->input_offset_dn << 4 : 0;
    uint32_t x = 0;
#ifdef AGC_WEIGHTED_TONE_NEON
    /* Keep the vertical results in registers for the horizontal pass.
     * Replicate the edge lane only when there is no neighbouring pixel. */
    if (width >= 8U) {
        uint16x8_t cur = spatial_nr_column_q4x8(above, center, below, level);
        uint16x8_t prev = vdupq_n_u16(vgetq_lane_u16(cur, 0));
        for (; width - x >= 16U; x += 8U) {
            uint16x8_t next = spatial_nr_column_q4x8(above + x + 8U, center + x + 8U,
                below + x + 8U, level);
            uint16x8_t q4 = spatial_nr_row_q4x8(prev, cur, next, level);
            vst1q_u16(dst + x, tone ? pack_tone_q4x8(q4, offset, shift) : q4);
            prev = cur;
            cur = next;
        }
        uint16_t edge = x + 8U == width ? vgetq_lane_u16(cur, 7) :
            spatial_nr_column_q4(above[x + 8U], center[x + 8U], below[x + 8U], level);
        uint16x8_t q4 = spatial_nr_row_q4x8(prev, cur, vdupq_n_u16(edge), level);
        vst1q_u16(dst + x, tone ? pack_tone_q4x8(q4, offset, shift) : q4);
        x += 8U;
        if (x == width) return;
    }
#endif
    uint16_t mid = spatial_nr_column_q4(above[x], center[x], below[x], level);
    uint16_t left = x ? spatial_nr_column_q4(above[x - 1U], center[x - 1U], below[x - 1U], level) : mid;
    for (; x < width; ++x) {
        uint16_t right = x + 1U == width ? mid :
            spatial_nr_column_q4(above[x + 1U], center[x + 1U], below[x + 1U], level);
        uint16_t q4 = spatial_nr_row_q4(left, mid, right, level);
        dst[x] = tone ? pack_tone_q4(q4, offset, shift) : q4;
        left = mid;
        mid = right;
    }
}

/* Select the strength and identity/normalized path outside the vector
 * loops. Explicit constant arguments let both passes share one kernel. */
static inline __attribute__((always_inline)) void pack_spatial_nr_select(
    const uint16_t *above, const uint16_t *center,
    const uint16_t *below, uint16_t *dst, uint32_t width, unsigned level,
    const AGC_WEIGHTED_TONE *tone)
{
    switch (level) {
    case SPATIAL_NR_LOW:
        pack_spatial_nr_level(above, center, below, dst, width, SPATIAL_NR_LOW, tone);
        break;
    case SPATIAL_NR_MEDIUM:
        pack_spatial_nr_level(above, center, below, dst, width, SPATIAL_NR_MEDIUM, tone);
        break;
    default:
        pack_spatial_nr_level(above, center, below, dst, width, SPATIAL_NR_HIGH, tone);
        break;
    }
}

static void pack_spatial_nr_row(const uint16_t *above, const uint16_t *center,
    const uint16_t *below, uint16_t *dst, uint32_t width, unsigned level,
    const AGC_WEIGHTED_TONE *tone)
{
    if (tone)
        pack_spatial_nr_select(above, center, below, dst, width, level, tone);
    else
        pack_spatial_nr_select(above, center, below, dst, width, level, NULL);
}

typedef struct {
    const uint16_t *input;
    size_t stride;
    uint32_t width, height;
    const AGC_WEIGHTED_TONE *tone;
    const AGC_ISP_PREVIEW *preview;
    uint16_t *stats;
    TEMPORAL_NR_FRAME filter;
    const uint16_t *border[2]; /* Q4 rows split-1 and split, before spatial filtering. */
} PREVIEW_ROWS;

static inline const uint16_t *spatial_input(const PREVIEW_ROWS *frame, uint32_t y,
    uint16_t *scratch)
{
    const uint16_t *src = (const uint16_t *)((const uint8_t *)frame->input + y * frame->stride);
    const size_t index = (size_t)y * frame->width;
    const TEMPORAL_NR_FRAME *filter = &frame->filter;
    const int input_q3 = frame->preview->input_q3;
    if (input_q3 && filter->history && filter->valid && !frame->stats)
        pack_input_row(src, NULL, frame->width, index, NULL, 1, filter, NULL);
    else
        pack_input_row(src, filter->history ? NULL : scratch, frame->width, index,
            frame->stats ? frame->stats + index : NULL, input_q3, filter, NULL);
    return filter->history ? filter->history + index : scratch;
}

static void pack_spatial_nr(const void *context, uint32_t first, uint32_t end)
{
    const PREVIEW_ROWS *frame = context;
    const uint32_t width = frame->width;
    const AGC_WEIGHTED_TONE *tone = frame->tone;
    const unsigned level = frame->preview->spatial_nr_strength;
    uint16_t *output = frame->preview->pixels;
    uint16_t lines[3][SPATIAL_NR_MAX_WIDTH];
    const uint16_t *above = NULL, *center = NULL;
    uint32_t y = first;
    if (first) {
        /* The lower half starts with both boundary inputs already filtered. */
        above = frame->border[0];
        center = frame->border[1];
        ++y;
    }
    const uint32_t stop = end < frame->height ? end - 1U : end;
    for (; y < stop; ++y) {
        const uint16_t *below = spatial_input(frame, y, lines[y % 3U]);
        if (y)
            pack_spatial_nr_row(above, center, below, output + (size_t)(y - 1U) * width, width, level, tone);
        above = y ? center : below;
        center = below;
    }
    uint16_t *last = output + (size_t)(end - 1U) * width;
    if (end < frame->height) {
        /* Finish the upper half with real neighbours across the split. */
        pack_spatial_nr_row(above, center, frame->border[0], last - width, width, level, tone);
        pack_spatial_nr_row(center, frame->border[0], frame->border[1], last, width, level, tone);
    } else {
        pack_spatial_nr_row(above, center, center, last, width, level, tone);
    }
}

static inline __attribute__((always_inline)) void pack_linear(const PREVIEW_ROWS *frame,
    uint32_t first, uint32_t end, uint16_t *stats)
{
    const uint32_t width = frame->width;
    const AGC_WEIGHTED_TONE *tone = frame->tone;
    const TEMPORAL_NR_FRAME *filter = &frame->filter;
    const int input_q3 = frame->preview->input_q3;
    uint16_t *output = frame->preview->pixels;
    if (input_q3 && filter->history && filter->valid && frame->stride == width * sizeof(uint16_t)) {
        /* Preserve the contiguous Q3 fast path within each half. */
        const size_t index = (size_t)first * width;
        const size_t pixels = (size_t)(end - first) * width;
        if (tone)
            pack_input_row(frame->input + index, output + index, pixels, index,
                stats ? stats + index : NULL, 1, filter, tone);
        else
            pack_input_row(frame->input + index, output + index, pixels, index,
                stats ? stats + index : NULL, 1, filter, NULL);
    } else {
        for (uint32_t y = first; y < end; ++y) {
            const uint16_t *src = (const uint16_t *)((const uint8_t *)frame->input + y * frame->stride);
            const size_t index = (size_t)y * width;
            pack_input_row(src, output + index, width, index,
                stats ? stats + index : NULL, input_q3, filter, tone);
        }
    }
}

static void pack_linear_rows(const void *context, uint32_t first, uint32_t end)
{
    const PREVIEW_ROWS *frame = context;
    /* Specialize the common path without a statistics copy. */
    if (frame->stats) pack_linear(frame, first, end, frame->stats);
    else pack_linear(frame, first, end, NULL);
}

static int pack_pixels(const uint16_t *input,
    size_t stride, uint32_t width, uint32_t height, const AGC_WEIGHTED_TONE *tone,
    AGC_ISP_PREVIEW *preview, uint16_t *statistics)
{
    if (!preview) return -1;
    preview->ready = 0;
    if (!preview->pixels || (tone && (tone->input_offset_dn > 4095U || tone->input_gain_shift > 11U)) ||
        !weighted_frame_layout_valid(input, stride, width, height) ||
        (input == preview->pixels && stride != width * sizeof(*input)) ||
        preview->spatial_nr_strength > SPATIAL_NR_HIGH ||
        (preview->spatial_nr_strength && width > SPATIAL_NR_MAX_WIDTH))
        return -1;

    /* Q4 conversion bounds the samples to 0..65520. Both filters preserve
     * that range, so identity scaling needs no subtract, shift or clipping. */
    if (tone && !tone->input_offset_dn && !tone->input_gain_shift) tone = NULL;
    PREVIEW_ROWS frame = {
        .input = input, .stride = stride, .width = width, .height = height,
        .tone = tone, .preview = preview, .stats = statistics
    };
    if (temporal_nr_begin(preview->nr, width, height, preview->input_q3, &frame.filter)) return -1;
    const unsigned spatial = preview->spatial_nr_strength;
    NR_ROWS rows = spatial ? pack_spatial_nr : pack_linear_rows;
    uint32_t split = (spatial || frame.filter.history) ? nr_worker_split(preview->nr_worker, height) : 0;
    if (!split) {
        rows(&frame, 0, height);
    } else {
        uint16_t border[2][SPATIAL_NR_MAX_WIDTH];
        if (spatial) {
            /* Compute each shared row once, before either side writes output.
             * Both threads then read history (or these two Spatial-only rows). */
            frame.border[0] = spatial_input(&frame, split - 1U, border[0]);
            frame.border[1] = spatial_input(&frame, split, border[1]);
        }
        nr_worker_run(preview->nr_worker, rows, &frame);
    }
    preview->ready = 1;
    return 0;
}

int preview_pack_with_stats(const uint16_t *input, size_t stride, uint32_t width,
    uint32_t height, const AGC_WEIGHTED_TONE *tone, AGC_ISP_PREVIEW *preview,
    uint16_t *statistics)
{
    if (!statistics) return agc_pack_preview(input, stride, width, height, tone, preview);
    return pack_pixels(input, stride, width, height, tone, preview, statistics);
}

int agc_pack_preview(const uint16_t *input, size_t stride, uint32_t width, uint32_t height,
    const AGC_WEIGHTED_TONE *tone, AGC_ISP_PREVIEW *preview)
{
    return pack_pixels(input, stride, width, height, tone, preview, NULL);
}

int agc_weighted_prepare_tone_u12(const uint16_t *input, size_t input_stride,
    uint16_t *output, uint32_t width, uint32_t height, const AGC_WEIGHTED_TONE *tone)
{
    AGC_ISP_PREVIEW preview = {.pixels = output};
    if (!tone) return -1;
    return agc_pack_preview(input, input_stride, width, height, tone, &preview);
}
