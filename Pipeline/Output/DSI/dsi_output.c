/* LCD0 converts 1280x480 NV12 to RGB888. Only palette frames use FB0. */
#include "dsi_output.h"
#include "dsi_video.h"
#include "mipi_format.h"
#include "../../../Device/CPLD/cpld.h"
#include "../../../ISP/Pseudo/pseudo.h"
#include "vendor_videoout.h"
#include <stdio.h>

#ifndef MIPI_FULL_RANGE_PATH
#define MIPI_FULL_RANGE_PATH "/sys/module/disp_ifdsi_lcd1_nt35510/parameters/full_range"
#endif

static HD_RESULT fail_setup(OUTPUT_ERROR *error, const char *code, HD_RESULT result)
{
    error->code = code;
    error->result = result;
    return result;
}

static HD_RESULT check_range(OUTPUT_ERROR *error)
{
    /* LCD0 must preserve both the black pixels and the complete RAW byte range. */
    FILE *file = fopen(MIPI_FULL_RANGE_PATH, "r");
    if (file) {
        int flag = fgetc(file);
        fclose(file);
        if (flag == 'Y' || flag == '1') return HD_OK;
    }
    return fail_setup(error, "MIPI_FULL_RANGE_REQUIRED", HD_ERR_NG);
}

static struct {
    HD_PATH_ID control, path;
    int initialized, control_open, path_open, started, raw;
} output;

/* Allocate FB0 on first palette use, then toggle visibility without disturbing
 * LCD0. Never detach the DMA allocation during a normal source change. */
static struct {
    UINTPTR pa;
    void *pixels;
    int registered, ready, enabled; /* -1 if the last write could not be verified */
} mask;

static HD_RESULT set_mask_enabled(BOOL enable)
{
    if (mask.enabled == (int)enable) return HD_OK;
    mask.enabled = -1;
    HD_FB_ENABLE fb = {.fb_id = HD_FB0, .enable = enable};
    HD_RESULT ret = hd_videoout_set(output.control, HD_VIDEOOUT_PARAM_FB_ENABLE, &fb);
    if (ret != HD_OK) return ret;
    fb.enable = !enable;
    ret = hd_videoout_get(output.control, HD_VIDEOOUT_PARAM_FB_ENABLE, &fb);
    if (ret != HD_OK) return ret;
    if (fb.enable != enable) return HD_ERR_NG;
    mask.enabled = enable;
    return HD_OK;
}

static HD_RESULT prepare_video_mask(OUTPUT_ERROR *error)
{
    HD_FB_FMT fmt = {.fb_id = HD_FB0, .fmt = HD_VIDEO_PXLFMT_ARGB4444};
    HD_FB_DIM dim = {.fb_id = HD_FB0, .input_dim = {MIPI_WIDTH, MIPI_HEIGHT},
                     .output_rect = {0, 0, MIPI_WIDTH, MIPI_HEIGHT}};
    HD_FB_ATTR attr = {.fb_id = HD_FB0, .alpha_blend = 255, .colorkey_en = 0};
    HD_RESULT ret = hd_videoout_set(output.control, HD_VIDEOOUT_PARAM_FB_FMT, &fmt);
    if (ret != HD_OK) return fail_setup(error, "MIPI_OSD_FORMAT_FAILED", ret);
    ret = hd_videoout_set(output.control, HD_VIDEOOUT_PARAM_FB_DIM, &dim);
    if (ret != HD_OK) return fail_setup(error, "MIPI_OSD_SIZE_FAILED", ret);
    ret = hd_videoout_set(output.control, HD_VIDEOOUT_PARAM_FB_ATTR, &attr);
    if (ret != HD_OK) return fail_setup(error, "MIPI_OSD_ALPHA_FAILED", ret);

    /* Even a one-pixel offset would swap black and image. Check the layout
     * before handing a tightly packed buffer to the driver. */
    HD_FB_FMT actual_fmt = {.fb_id = HD_FB0};
    HD_FB_DIM actual_dim = {.fb_id = HD_FB0};
    ret = hd_videoout_get(output.control, HD_VIDEOOUT_PARAM_FB_FMT, &actual_fmt);
    if (ret == HD_OK)
        ret = hd_videoout_get(output.control, HD_VIDEOOUT_PARAM_FB_DIM, &actual_dim);
    if (ret != HD_OK) return fail_setup(error, "MIPI_OSD_READ_FAILED", ret);
    if (actual_fmt.fmt != HD_VIDEO_PXLFMT_ARGB4444 ||
        actual_dim.input_dim.w != MIPI_WIDTH || actual_dim.input_dim.h != MIPI_HEIGHT ||
        actual_dim.output_rect.x || actual_dim.output_rect.y ||
        actual_dim.output_rect.w != MIPI_WIDTH || actual_dim.output_rect.h != MIPI_HEIGHT)
        return fail_setup(error, "MIPI_OSD_LAYOUT_MISMATCH", HD_ERR_NG);

    const unsigned bytes = MIPI_WIDTH * MIPI_HEIGHT * sizeof(uint16_t);
    void *memory = NULL;
    ret = hd_common_mem_alloc("mipi_osd", &mask.pa, &memory, bytes, DDR_ID0);
    if (ret != HD_OK) return fail_setup(error, "MIPI_OSD_ALLOC_FAILED", ret);
    mask.pixels = memory;
    /* display_obj_set_osd_addr requires a four-word-aligned DMA address. */
    if (!memory || !mask.pa || (mask.pa & 15U))
        return fail_setup(error, "MIPI_OSD_ALLOC_FAILED", HD_ERR_NG);
    VENDOR_FB_INIT fb = {.fb_id = HD_FB0, .pa_addr = mask.pa, .buf_len = bytes};
    ret = vendor_videoout_set(VENDOR_VIDEOOUT_ID0, VENDOR_VIDEOOUT_ITEM_FB_INIT, &fb);
    if (ret != HD_OK) return fail_setup(error, "MIPI_OSD_INIT_FAILED", ret);
    mask.registered = 1;

    /* Linux FB_INIT clears the buffer. Fill it afterwards, before enabling
     * scanout. The two Y samples share chroma, so black must cover all RGB
     * channels, even when the second pixel has saturated pseudo color. */
    uint16_t *pixels = mask.pixels;
    for (unsigned i = 0; i < MIPI_WIDTH * MIPI_HEIGHT; i += 2) {
        pixels[i] = 0xf000;     /* opaque black at positions 1, 3, ... */
        pixels[i+1] = 0x0000;   /* transparent at positions 2, 4, ... */
    }
    ret = hd_common_mem_flush_cache(mask.pixels, bytes);
    if (ret != HD_OK) return fail_setup(error, "MIPI_OSD_FLUSH_FAILED", ret);
    mask.ready = 1;
    return HD_OK;
}

static HD_RESULT release_video_mask(void)
{
    if (mask.enabled) {
        HD_RESULT ret = set_mask_enabled(0);
        if (ret != HD_OK) return ret;
    }
    if (mask.registered) {
        VENDOR_FB_UNINIT fb = {.fb_id = HD_FB0};
        HD_RESULT ret = vendor_videoout_set(VENDOR_VIDEOOUT_ID0, VENDOR_VIDEOOUT_ITEM_FB_UNINIT, &fb);
        if (ret != HD_OK) return ret;
        mask.registered = mask.ready = 0;
    }
    if (mask.pixels) {
        HD_RESULT ret = hd_common_mem_free(mask.pa, mask.pixels);
        if (ret != HD_OK) return ret;
        mask.pixels = NULL;
    }
    return HD_OK;
}

static HD_RESULT select_mask(int enable, OUTPUT_ERROR *error)
{
    if (enable && !mask.ready) {
        /* A previous failed first use may have left a partially attached FB. */
        HD_RESULT ret = release_video_mask();
        if (ret != HD_OK) return fail_setup(error, "MIPI_OSD_INIT_FAILED", ret);
        ret = prepare_video_mask(error);
        if (ret != HD_OK) {
            (void)release_video_mask();
            return ret;
        }
    }
    HD_RESULT ret = set_mask_enabled(enable);
    if (ret != HD_OK) {
        /* A failed readback may follow a successful write. Restore the old
         * visibility before allowing any frame from the old ticket through. */
        (void)set_mask_enabled(!enable);
        return fail_setup(error, enable ? "MIPI_OSD_ENABLE_FAILED" : "MIPI_OSD_DISABLE_FAILED", ret);
    }
    return HD_OK;
}

/* Use the applied palette, never a pending request. Patterns bypass pseudo color. */
static int needs_mask(int raw, unsigned pattern)
{
    return !raw && !pattern && pseudo_get_mode() != PSEUDO_TYPE_NORMAL;
}

HD_RESULT dsi_output_set_raw(int raw, int pattern, OUTPUT_ERROR *error)
{
    HD_RESULT ret = check_range(error);
    if (ret != HD_OK) return ret;
    if (raw) {
        /* Drop the application's cached video reference. VideoOut keeps
         * its own reference to any frame still queued for scanout. */
        ret = dsi_video_release();
        if (ret != HD_OK) return fail_setup(error, "MIPI_VIDEO_RELEASE_FAILED", ret);
    }
    ret = select_mask(needs_mask(raw, pattern), error);
    if (ret == HD_OK) output.raw = raw;
    return ret;
}

int dsi_output_started(void)
{
    return output.started;
}

/* Keep each handle until the corresponding release succeeds. A failed Stop
 * must not allow Liveview to free a pool still referenced by the display. */
HD_RESULT dsi_output_stop(void)
{
    /* Cancel a pending release before HDAL can block in Stop. */
    int reset_error = cpld_dsi_stop();
    HD_RESULT ret;
    if (output.started) {
        ret = hd_videoout_stop(output.path);
        if (ret != HD_OK) return ret;
        output.started = 0;
    }
    ret = release_video_mask();
    if (ret != HD_OK) return ret;
    ret = dsi_video_release();
    if (ret != HD_OK) return ret;
    if (output.path_open) {
        ret = hd_videoout_close(output.path);
        if (ret != HD_OK) return ret;
        output.path_open = 0;
    }
    if (output.control_open) {
        ret = hd_videoout_close(output.control);
        if (ret != HD_OK) return ret;
        output.control_open = 0;
    }
    if (output.initialized) {
        ret = hd_videoout_uninit();
        if (ret != HD_OK) return ret;
        output.initialized = 0;
    }
    return reset_error ? HD_ERR_NG : HD_OK;
}

HD_RESULT dsi_output_start(int raw, int pattern, OUTPUT_ERROR *error)
{
    HD_VIDEOOUT_MODE mode = {0};
    HD_VIDEOOUT_IN input = {0};
    if (cpld_dsi_start() != 0)
        return fail_setup(error, "CPLD_RESET_FAILED", HD_ERR_NG);
    HD_RESULT ret = hd_videoout_init();
    if (ret != HD_OK) return fail_setup(error, "DSI_INIT_FAILED", ret);
    output.initialized = 1;
    ret = hd_videoout_open(0, (HD_OUT_ID)HD_VIDEOOUT_0_CTRL, &output.control);
    if (ret != HD_OK) return fail_setup(error, "DSI_CONTROL_OPEN_FAILED", ret);
    output.control_open = 1;
    mode.output_type = HD_COMMON_VIDEO_OUT_LCD;
    mode.input_dim = HD_VIDEOOUT_IN_AUTO;
    mode.output_mode.lcd = HD_VIDEOOUT_LCD_0;
    ret = hd_videoout_set(output.control, HD_VIDEOOUT_PARAM_MODE, &mode);
    if (ret != HD_OK) return fail_setup(error, "DSI_MODE_FAILED", ret);
    ret = hd_videoout_open(HD_VIDEOOUT_0_IN_0, HD_VIDEOOUT_0_OUT_0, &output.path);
    if (ret != HD_OK) return fail_setup(error, "DSI_PATH_OPEN_FAILED", ret);
    output.path_open = 1;
    {
        /* KFlow populates the device size on data-path open. A control handle
         * alone is too early for SYSCAPS. Check before submitting a frame. */
        HD_VIDEOOUT_SYSCAPS caps = {0};
        ret = hd_videoout_get(output.control, HD_VIDEOOUT_PARAM_SYSCAPS, &caps);
        if (ret != HD_OK) return fail_setup(error, "MIPI_CAPS_FAILED", ret);
        if (caps.output_dim.w != MIPI_WIDTH || caps.output_dim.h != MIPI_HEIGHT) {
            error->width = caps.output_dim.w;
            error->height = caps.output_dim.h;
            return fail_setup(error, "MIPI_OUTPUT_SIZE_MISMATCH", HD_ERR_NG);
        }
    }
    input.dim.w = MIPI_WIDTH;
    input.dim.h = MIPI_HEIGHT;
    input.pxlfmt = HD_VIDEO_PXLFMT_YUV420;
    input.dir = HD_VIDEO_DIR_NONE;
    ret = hd_videoout_set(output.path, HD_VIDEOOUT_PARAM_IN, &input);
    if (ret != HD_OK) return fail_setup(error, "DSI_INPUT_SET_FAILED", ret);
    {
        /* Verify all rows are present and the byte order is unchanged. */
        HD_VIDEOOUT_IN actual = {0};
        ret = hd_videoout_get(output.path, HD_VIDEOOUT_PARAM_IN, &actual);
        if (ret != HD_OK) return fail_setup(error, "MIPI_INPUT_READ_FAILED", ret);
        if (actual.dim.w != MIPI_WIDTH || actual.dim.h != MIPI_HEIGHT) {
            error->width = actual.dim.w;
            error->height = actual.dim.h;
            return fail_setup(error, "MIPI_INPUT_SIZE_MISMATCH", HD_ERR_NG);
        }
        if (actual.pxlfmt != HD_VIDEO_PXLFMT_YUV420 || actual.dir != HD_VIDEO_DIR_NONE)
            return fail_setup(error, "MIPI_INPUT_FORMAT_MISMATCH", HD_ERR_NG);
    }
    ret = select_mask(needs_mask(raw, pattern), error);
    if (ret != HD_OK) return ret;
    /* Use LCD0's input path, not its control handle. Keep every push nonblocking. */
    VENDOR_VIDEOOUT_IN queue = { .queue_depth = MIPI_QUEUE_DEPTH };
    ret = vendor_videoout_set(output.path, VENDOR_VIDEOOUT_ITEM_PARAM_IN, &queue);
    if (ret != HD_OK) return fail_setup(error, "MIPI_QUEUE_SET_FAILED", ret);
    ret = hd_videoout_start(output.path);
    if (ret != HD_OK) return fail_setup(error, "DSI_START_FAILED", ret);
    output.raw = raw;
    output.started = 1;
    return check_range(error);
}

HD_RESULT dsi_output_push(const HD_VIDEO_FRAME *frame, unsigned pattern, int *queue_full)
{
    *queue_full = 0;
    if (cpld_reset_failed()) return HD_ERR_NG;
    const unsigned width = output.raw ? MIPI_WIDTH : MIPI_IMAGE_WIDTH;
    if (!output.started || !frame || frame->pxlfmt != HD_VIDEO_PXLFMT_YUV420 ||
        frame->dim.w != width || frame->dim.h != MIPI_HEIGHT ||
        !frame->blk || frame->blk == HD_COMMON_MEM_VB_INVALID_BLK ||
        !frame->phy_addr[0] || !frame->phy_addr[1] ||
        frame->loff[0] < width || frame->loff[1] < width)
        return HD_ERR_NG;

    const int color = needs_mask(output.raw, pattern);
    /* HDAL may modify the descriptor and takes a VB reference on success. */
    HD_VIDEO_FRAME display;
    if (output.raw) {
        display = *frame;
        display.p_next = NULL;
    } else {
        HD_RESULT ret = dsi_video_prepare(frame, pattern, color, &display);
        if (ret != HD_OK) return ret;
    }
    /* Palette and pattern changes do not reopen LCD0. Wait until the new
     * image is ready before changing the previous scanout's mask. */
    const int prior = mask.enabled;
    if (prior != color) {
        OUTPUT_ERROR error = {0};
        HD_RESULT ret = select_mask(color, &error);
        if (ret != HD_OK) {
            printf("DSI mask switch failed: %s (%d)\n", error.code, ret);
            return ret;
        }
    }
    HD_RESULT ret = hd_videoout_push_in_buf(output.path, &display, NULL, 0);
    if (ret == HD_OK) {
        cpld_frame_submitted();
    } else if (prior >= 0 && prior != color) {
        /* VideoOut may repeat the last frame after a rejected submission. */
        HD_RESULT restore = set_mask_enabled(prior);
        if (restore != HD_OK) return restore;
    }
    *queue_full = ret == HD_ERR_OVERRUN;
    return ret;
}
