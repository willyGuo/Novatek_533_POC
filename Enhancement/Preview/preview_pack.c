/* Ported from Tiffany_thermal/agc_weighted.c; specialized for NT533 RAW12.
 * Fixed: 4096 native RAW12 bins, populated-bin redistribution, global mapping,
 * output brightness stabilization.
 */
#include "../AGC/agc_frame.h"
#include "preview_pack.h"
#include "../Noise/temporal_nr_kernel.h"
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

static inline __attribute__((always_inline)) int pack_pixels(const uint16_t *input,
    size_t input_stride, uint16_t *output, uint32_t width, uint32_t height,
    const AGC_WEIGHTED_TONE *tone, uint16_t *job_input, TEMPORAL_NR *nr, int input_q3)
{
    if (!output || !tone || tone->input_offset_dn > 4095U || tone->input_gain_shift > 11U ||
        !weighted_frame_layout_valid(input, input_stride, width, height) ||
        (input == output && input_stride != width * sizeof(*output)))
        return -1;

    TEMPORAL_NR_FRAME filter = {0};
    if (nr && temporal_nr_begin(nr, width, height, input_q3, &filter)) return -1;
    const unsigned shift = tone->input_gain_shift;
    const uint16_t offset = tone->input_offset_dn << 4;
    const uint16_t packed_limit = 4095U << 4;
#ifdef AGC_WEIGHTED_TONE_NEON
    const uint16x8_t offsets = vdupq_n_u16(offset);
    const uint16x8_t packed_limits = vdupq_n_u16(packed_limit);
    const int16x8_t shifts = vdupq_n_s16((int16_t)shift);
#endif
    for (uint32_t y = 0; y < height; ++y) {
        const uint16_t *row = (const uint16_t *)((const uint8_t *)input + y * input_stride);
        size_t row_index = (size_t)y * width;
        uint16_t *dst = output + row_index;
        uint16_t *job_row = job_input ? job_input + row_index : NULL;
        uint32_t x = 0;
#ifdef AGC_WEIGHTED_TONE_NEON
        for (; width - x >= 8U; x += 8U) {
            uint16x8_t raw = vld1q_u16(row + x);
            uint16x8_t pixels = input_q3 ?
                vshlq_n_u16(vminq_u16(raw, vdupq_n_u16(4095U << 3)), 1) :
                vshlq_n_u16(vminq_u16(raw, vdupq_n_u16(4095)), 4);
            /* Statistics and exports stay independent of display NR. */
            if (job_row) vst1q_u16(job_row + x, input_q3 ? vrshrq_n_u16(pixels, 4) : raw);
            pixels = temporal_nr_apply_q4x8(&filter, row_index + x, pixels);
            pixels = vqsubq_u16(pixels, offsets);
            vst1q_u16(dst + x, vminq_u16(vqshlq_u16(pixels, shifts), packed_limits));
        }
#endif
        for (; x < width; ++x) {
            uint16_t raw = row[x];
            uint16_t pixel = input_q3 ?
                (uint16_t)((raw > 32760U ? 32760U : raw) << 1) :
                (uint16_t)((raw > 4095U ? 4095U : raw) << 4);
            if (job_row) job_row[x] = input_q3 ? (uint16_t)((pixel + 8U) >> 4) : raw;
            pixel = temporal_nr_apply_q4(&filter, row_index + x, pixel);
            uint32_t dn = pixel > offset ? pixel - offset : 0;
            uint32_t packed = dn << shift;
            dst[x] = (uint16_t)(packed > packed_limit ? packed_limit : packed);
        }
    }
    return 0;
}

int agc_weighted_prepare_tone_u12(const uint16_t *input, size_t input_stride,
    uint16_t *output, uint32_t width, uint32_t height, const AGC_WEIGHTED_TONE *tone)
{
    return pack_pixels(input, input_stride, output, width, height, tone, NULL, NULL, 0);
}

int agc_pack_preview(const uint16_t *input, size_t stride, uint32_t width, uint32_t height,
    const AGC_WEIGHTED_TONE *tone, AGC_ISP_PREVIEW *preview)
{
    static const AGC_WEIGHTED_TONE identity = {0};
    if (!preview) return -1;
    int status = pack_pixels(input, stride, preview->pixels, width, height,
        tone ? tone : &identity, NULL, preview->nr, preview->input_q3);
    preview->ready = status == 0;
    return status;
}

/* Copy the unfiltered statistics plane in the same traversal as Q4 preview packing. */
int preview_pack_with_stats(const uint16_t *input, size_t stride, uint16_t *output,
    uint32_t width, uint32_t height, const AGC_WEIGHTED_TONE *tone,
    uint16_t *statistics, TEMPORAL_NR *nr, int input_q3)
{
    return pack_pixels(input, stride, output, width, height, tone, statistics, nr, input_q3);
}
