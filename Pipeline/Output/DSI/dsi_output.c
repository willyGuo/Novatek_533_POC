/* IDE1 / LCD0, matching the NT533 640x480 MIPI DSI panel configuration.
 * HDAL consumes NV12. DSI transport format and timing belong to the panel driver. */
#include "dsi_output.h"
#include <stddef.h>

enum { DSI_WIDTH = 640, DSI_HEIGHT = 480 };

static struct {
    HD_PATH_ID control, path;
    int initialized, control_open, path_open, started;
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

HD_RESULT dsi_output_start(void)
{
    HD_VIDEOOUT_MODE mode = {0};
    HD_VIDEOOUT_IN input = {0};
    HD_RESULT ret = hd_videoout_init();
    if (ret != HD_OK) return ret;
    output.initialized = 1;
    ret = hd_videoout_open(0, (HD_OUT_ID)HD_VIDEOOUT_0_CTRL, &output.control);
    if (ret != HD_OK) return ret;
    output.control_open = 1;
    mode.output_type = HD_COMMON_VIDEO_OUT_LCD;
    mode.input_dim = HD_VIDEOOUT_IN_640x480;
    mode.output_mode.lcd = HD_VIDEOOUT_LCD_0;
    ret = hd_videoout_set(output.control, HD_VIDEOOUT_PARAM_MODE, &mode);
    if (ret != HD_OK) return ret;
    ret = hd_videoout_open(HD_VIDEOOUT_0_IN_0, HD_VIDEOOUT_0_OUT_0, &output.path);
    if (ret != HD_OK) return ret;
    output.path_open = 1;
    input.dim.w = DSI_WIDTH;
    input.dim.h = DSI_HEIGHT;
    input.pxlfmt = HD_VIDEO_PXLFMT_YUV420;
    input.dir = HD_VIDEO_DIR_NONE;
    ret = hd_videoout_set(output.path, HD_VIDEOOUT_PARAM_IN, &input);
    if (ret != HD_OK) return ret;
    ret = hd_videoout_start(output.path);
    if (ret == HD_OK) output.started = 1;
    return ret;
}

HD_RESULT dsi_output_push(const HD_VIDEO_FRAME *frame)
{
    HD_RESULT ret = HD_ERR_NG;
    if (output.started && frame && frame->pxlfmt == HD_VIDEO_PXLFMT_YUV420 &&
        frame->dim.w == DSI_WIDTH && frame->dim.h == DSI_HEIGHT &&
        frame->blk && frame->blk != HD_COMMON_MEM_VB_INVALID_BLK &&
        frame->phy_addr[0] && frame->phy_addr[1] &&
        frame->loff[0] >= DSI_WIDTH && frame->loff[1] >= DSI_WIDTH) {
        /* HDAL references the VB block on acceptance. Keep the producer's
         * original descriptor intact for JPEG and VideoProc release. */
        HD_VIDEO_FRAME display = *frame;
        display.p_next = NULL;
        ret = hd_videoout_push_in_buf(output.path, &display, NULL, 0);
    }
    return ret;
}
