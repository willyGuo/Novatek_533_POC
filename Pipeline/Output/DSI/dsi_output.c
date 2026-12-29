/* IDE1 / LCD0. All sources use 1280x480 NV12 with YCbCr-to-RGB conversion.
 * The RAW profile keeps display gamma and clamping off for the packed bytes. */
#include "dsi_output.h"
#include "dsi_video.h"
#include "mipi_format.h"
#include <errno.h>
#include <stdio.h>

#ifndef MIPI_PANEL_MODE_PATH
#define MIPI_PANEL_MODE_PATH "/sys/module/disp_ifdsi_lcd1_nt35510/parameters/raw_mode"
#endif

/* Read without changing LCD0. Only the dual-mode panel exposes raw_mode.
 * Linux bool parameters read back as Y/N. Also accept literal 1/0. */
int dsi_output_panel_mode(void)
{
    FILE *file = fopen(MIPI_PANEL_MODE_PATH, "r");
    if (!file) return errno == ENOENT ? DSI_PANEL_MISSING : DSI_PANEL_UNREADABLE;
    int mode = fgetc(file);
    fclose(file);
    if (mode == 'Y' || mode == '1') return 1;
    if (mode == 'N' || mode == '0') return 0;
    return DSI_PANEL_UNREADABLE;
}

static HD_RESULT fail_setup(OUTPUT_ERROR *error, const char *code, HD_RESULT result)
{
    error->code = code;
    error->result = result;
    return result;
}

static HD_RESULT check_raw_mode(int mode, OUTPUT_ERROR *error)
{
    if (mode >= 0) return HD_OK;
    return fail_setup(error, mode == DSI_PANEL_MISSING ? "MIPI_PANEL_MISSING" :
                      "MIPI_PANEL_UNREADABLE", HD_ERR_NG);
}

HD_RESULT dsi_output_check_panel(OUTPUT_ERROR *error)
{
    return check_raw_mode(dsi_output_panel_mode(), error);
}

/* Write only after VideoOut has closed. Do not trust a buffered write until
 * the module has reported the requested mode back. */
static HD_RESULT select_panel(int raw, OUTPUT_ERROR *error)
{
    int mode = dsi_output_panel_mode();
    if (mode == raw) return HD_OK;
    if (mode < 0) return check_raw_mode(mode, error);
    FILE *file = fopen(MIPI_PANEL_MODE_PATH, "r+");
    if (!file) return fail_setup(error, "MIPI_PANEL_WRITE_FAILED", HD_ERR_NG);
    int written = fputc(raw ? '1' : '0', file);
    if (fclose(file) != 0 || written == EOF)
        return fail_setup(error, "MIPI_PANEL_WRITE_FAILED", HD_ERR_NG);
    if (dsi_output_panel_mode() != raw)
        return fail_setup(error, "MIPI_PANEL_VERIFY_FAILED", HD_ERR_NG);
    return HD_OK;
}

static struct {
    HD_PATH_ID control, path;
    int initialized, control_open, path_open, started, raw;
} output;

int dsi_output_started(void)
{
    return output.started;
}

/* Keep each handle until the corresponding release succeeds. A failed Stop
 * must not allow Liveview to free a pool still referenced by the display. */
HD_RESULT dsi_output_stop(void)
{
    HD_RESULT ret;
    if (output.started) {
        ret = hd_videoout_stop(output.path);
        if (ret != HD_OK) return ret;
        output.started = 0;
    }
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
    return HD_OK;
}

HD_RESULT dsi_output_start(int raw, OUTPUT_ERROR *error)
{
    HD_RESULT ret = select_panel(raw, error);
    if (ret != HD_OK) return ret;
    HD_VIDEOOUT_MODE mode = {0};
    HD_VIDEOOUT_IN input = {0};
    ret = hd_videoout_init();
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
    ret = hd_videoout_start(output.path);
    if (ret != HD_OK) return fail_setup(error, "DSI_START_FAILED", ret);
    output.raw = raw;
    output.started = 1;
    return HD_OK;
}

HD_RESULT dsi_output_push(const HD_VIDEO_FRAME *frame, unsigned pattern)
{
    const unsigned width = output.raw ? MIPI_WIDTH : MIPI_IMAGE_WIDTH;
    if (!output.started || !frame || frame->pxlfmt != HD_VIDEO_PXLFMT_YUV420 ||
        frame->dim.w != width || frame->dim.h != MIPI_HEIGHT ||
        !frame->blk || frame->blk == HD_COMMON_MEM_VB_INVALID_BLK ||
        !frame->phy_addr[0] || !frame->phy_addr[1] ||
        frame->loff[0] < width || frame->loff[1] < width)
        return HD_ERR_NG;

    /* HDAL may modify the descriptor and takes a VB reference on success. */
    HD_VIDEO_FRAME display;
    if (output.raw) {
        display = *frame;
        display.p_next = NULL;
    } else {
        HD_RESULT ret = dsi_video_prepare(frame, pattern, &display);
        if (ret != HD_OK) return ret;
    }
    return hd_videoout_push_in_buf(output.path, &display, NULL, 0);
}
