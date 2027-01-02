/* Gray inserts black directly. Palette frames need the LCD0 mask after RGB conversion. */
#include "dsi_video.h"
#include "dsi_frame.h"
#include <unistd.h>
#ifdef __ARM_NEON
#include <arm_neon.h>
_Static_assert(MIPI_IMAGE_WIDTH % 16 == 0, "NEON requires complete 16-byte groups");
#endif

static struct {
    DSI_FRAME output;
    unsigned pattern;
    void *input;
    unsigned input_size;
} video;

static HD_RESULT unmap_input(void)
{
    if (!video.input) return HD_OK;
    HD_RESULT ret = hd_common_mem_munmap(video.input, video.input_size);
    if (ret == HD_OK) video.input = NULL;
    return ret;
}

HD_RESULT dsi_video_release(void)
{
    video.pattern = 0;
    HD_RESULT ret = unmap_input();
    return ret == HD_OK ? dsi_frame_release(&video.output) : ret;
}

static void expand_rows(uint8_t *dst, const uint8_t *src, unsigned stride, unsigned uv, int color)
{
    /* Gray: 0 Y0 0 Y1. Palette: Y0 Y0 Y1 Y1, with UV duplicated in pairs. */
    const unsigned rows = uv ? MIPI_HEIGHT / 2 : MIPI_HEIGHT;
    for (unsigned y = 0; y < rows; ++y) {
        const uint8_t *in = src + y * stride;
        uint8_t *out = dst + y * MIPI_WIDTH;
#ifdef __ARM_NEON
        for (unsigned x = 0; x < MIPI_IMAGE_WIDTH; x += 16) {
            uint8x16_t v = vld1q_u8(in + x);
            if (uv) {
                uint16x8_t pairs = vreinterpretq_u16_u8(v);
                uint16x8x2_t twice = vzipq_u16(pairs, pairs);
                vst1q_u8(out + 2*x, vreinterpretq_u8_u16(twice.val[0]));
                vst1q_u8(out + 2*x + 16, vreinterpretq_u8_u16(twice.val[1]));
            } else {
                uint8x16x2_t pair = {{color ? v : vdupq_n_u8(0), v}};
                vst2q_u8(out + 2*x, pair);
            }
        }
#else
        if (uv) {
            for (unsigned x = 0; x < MIPI_IMAGE_WIDTH; x += 2) {
                out[2*x] = out[2*x+2] = in[x];
                out[2*x+1] = out[2*x+3] = in[x+1];
            }
        } else {
            for (unsigned x = 0; x < MIPI_IMAGE_WIDTH; ++x) {
                out[2*x] = color ? in[x] : 0;
                out[2*x+1] = in[x];
            }
        }
#endif
    }
}

static HD_RESULT expand_nv12(const HD_VIDEO_FRAME *src, int color)
{
    long page = sysconf(_SC_PAGESIZE);
    if (page <= 0 || (page & (page - 1))) return HD_ERR_NG;
    const UINTPTR mask = (UINTPTR)page - 1;
    UINTPTR end[2];
    for (unsigned i = 0; i < 2; ++i) {
        unsigned rows = i ? MIPI_HEIGHT / 2 : MIPI_HEIGHT;
        uint64_t span = (uint64_t)(rows - 1) * src->loff[i] + MIPI_IMAGE_WIDTH;
        if (span > UINT32_MAX || src->phy_addr[i] > UINTPTR_MAX - span) return HD_ERR_NG;
        end[i] = src->phy_addr[i] + (UINTPTR)span;
    }
    if (src->phy_addr[0] < end[1] && src->phy_addr[1] < end[0]) return HD_ERR_NG;
    /* Only palette frames read UV. Even on contiguous gray input, map and
     * synchronize just the span through the last active Y sample. */
    const int together = color && (src->phy_addr[1] == end[0] ||
        (src->phy_addr[1] > end[0] && src->phy_addr[1] - end[0] == src->loff[0] - MIPI_IMAGE_WIDTH));
    const unsigned mappings = color && !together ? 2 : 1;
    for (unsigned i = 0; i < mappings; ++i) {
        UINTPTR base = src->phy_addr[i] & ~mask;
        UINTPTR size = end[together ? 1 : i] - base;
        if (size > UINT32_MAX) return HD_ERR_NG;
        void *map = hd_common_mem_mmap(HD_COMMON_MEM_MEM_TYPE_CACHE, base, (unsigned)size);
        if (!map || (UINTPTR)map == (UINTPTR)-1) return HD_ERR_NG;
        video.input = map;
        video.input_size = (unsigned)size;
        HD_RESULT ret = hd_common_mem_cache_sync(map, video.input_size, HD_COMMON_MEM_DMA_FROM_DEVICE);
        if (ret != HD_OK) {
            (void)unmap_input();
            return ret;
        }
        if (!i)
            expand_rows(video.output.pixels, (uint8_t *)map + (src->phy_addr[0] - base), src->loff[0], 0, color);
        if (i || together)
            expand_rows(video.output.pixels + MIPI_Y_BYTES,
                        (uint8_t *)map + (src->phy_addr[1] - base), src->loff[1], 1, color);
        ret = unmap_input();
        if (ret != HD_OK) return ret;
    }
    /* A freshly leased common block may contain arbitrary chroma. */
    if (!color) memset(video.output.pixels + MIPI_Y_BYTES, 128, MIPI_Y_BYTES / 2);
    return HD_OK;
}

HD_RESULT dsi_video_prepare(const HD_VIDEO_FRAME *source, unsigned pattern, int color,
                            HD_VIDEO_FRAME *frame)
{
    if (!pattern || pattern != video.pattern) {
        video.pattern = 0;
        HD_RESULT ret = unmap_input();
        if (ret != HD_OK) return ret;
        ret = dsi_frame_acquire(&video.output);
        if (ret != HD_OK) return ret;
        ret = expand_nv12(source, color);
        if (ret != HD_OK) return ret;
        ret = hd_common_mem_flush_cache(video.output.pixels, MIPI_NV12_BYTES);
        if (ret != HD_OK) return ret;
        video.pattern = pattern;
    }
    *frame = video.output.frame;
    frame->count = source->count;
    frame->timestamp = source->timestamp;
    return HD_OK;
}
