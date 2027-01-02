"""Fault-inject the actual capture/VideoProc initialization functions on host."""
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]

PREFIX = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "Pipeline/liveview.h"
typedef unsigned UINT32;
typedef uint64_t UINT64;
typedef struct { int id; UINT64 timestamp; } HD_VIDEO_FRAME;
typedef int HD_RESULT;
typedef unsigned HD_PATH_ID;
typedef unsigned HD_OUT_ID;
typedef unsigned HD_VIDEO_PXLFMT;
typedef void VOID;
typedef struct { UINT32 w, h; } HD_DIM;
typedef struct {
    struct { struct {
        char driver_name[32]; unsigned if_type;
        struct { struct { unsigned sensor_pinmux; } pinmux; } pin_cfg;
    } sen_dev; } sen_cfg;
} HD_VIDEOCAP_DRV_CONFIG;
typedef struct { unsigned func; } HD_VIDEOCAP_CTRL;
typedef struct {
    unsigned sen_mode, frc; HD_DIM dim; unsigned pxlfmt, out_frame_num;
} HD_VIDEOCAP_IN;
typedef struct { unsigned mode; } HD_VIDEOCAP_CROP;
typedef struct { unsigned pxlfmt, dir, frc, depth; } HD_VIDEOCAP_OUT;
typedef struct { unsigned out_func, ddr_id; } HD_VIDEOCAP_FUNC_CONFIG;
typedef struct {
    unsigned pipe, isp_id;
    struct { unsigned func; } ctrl_max;
    struct { unsigned func; HD_DIM dim; unsigned pxlfmt, frc; } in_max;
} HD_VIDEOPROC_DEV_CONFIG;
typedef struct { unsigned func; HD_PATH_ID ref_path_3dnr; } HD_VIDEOPROC_CTRL;
typedef struct { unsigned delay_trig_lowlatency; } HD_VIDEOPROC_LL_CONFIG;
typedef struct { unsigned in_func, out_func; } HD_VIDEOPROC_FUNC_CONFIG;
typedef struct { unsigned enable; } VENDOR_VIDEOPROC_THERMAL_INFO;
typedef struct {
    unsigned func; HD_DIM dim; unsigned pxlfmt, dir, frc, depth;
} HD_VIDEOPROC_OUT;
typedef struct { unsigned mode; } HD_VIDEOPROC_CROP;
typedef struct { unsigned id, gain[3]; } ISPT_C_GAIN;
typedef struct { int snapshot_writer_started; } TEST_START_CONTEXT;
typedef struct { unsigned uvac_opened, fps; } UVC_OUTPUT;
typedef struct {
    HD_PATH_ID cap_ctrl, proc_ctrl, cap_path, proc_path;
    UVC_OUTPUT uvc_output;
    unsigned cap_snap;
    int agc_weighted_worker, temporal_nr;
    int stop_requested;
} VIDEO_LIVEVIEW;
typedef struct { VIDEO_LIVEVIEW stream[1]; int module_open_attempted; } LIVEVIEW_CONTEXT;
static unsigned startup_fps;
enum {
    HD_VIDEOCAP_PARAM_DRV_CONFIG = 1,
    HD_VIDEOCAP_PARAM_CTRL, HD_VIDEOCAP_PARAM_IN, HD_VIDEOCAP_PARAM_IN_CROP,
    HD_VIDEOCAP_PARAM_OUT, HD_VIDEOCAP_PARAM_FUNC_CONFIG,
    HD_VIDEOPROC_PARAM_DEV_CONFIG = 20, HD_VIDEOPROC_PARAM_FUNC_CONFIG,
    HD_VIDEOPROC_PARAM_CTRL, HD_VIDEOPROC_PARAM_LL_CONFIG,
    HD_VIDEOPROC_PARAM_OUT, HD_VIDEOPROC_PARAM_IN_CROP,
    VENDOR_VIDEOPROC_PARAM_THERMAL_INFO = 40,
    CALL_CAP_OPEN = 100, CALL_PROC_OPEN, CALL_OUTPUT_OPEN,
    CALL_CAP_INIT, CALL_PROC_INIT, CALL_OUTPUT_INIT, CALL_GFX_INIT,
    CALL_CAP_UNINIT, CALL_PROC_UNINIT, CALL_OUTPUT_UNINIT, CALL_GFX_UNINIT, CALL_CGAIN,
    CALL_SNAPSHOT_START
};
#define ISPT_ITEM_C_GAIN 1
#define HD_OK 0
#define HD_ERR_NG (-1)
#define TRUE 1
#define DDR_ID0 0
#define HD_VIDEOCAP_SEN_NAME_LEN 32
#define HD_COMMON_VIDEO_IN_P_RAW 1
#define HD_VIDEOCAP_CTRL(id) (100U + (id))
#define HD_VIDEOCAP_IN(id, path) (200U + (id) + (path))
#define HD_VIDEOCAP_OUT(id, path) (300U + (id) + (path))
#define HD_VIDEOCAP_SEN_FRAME_NUM_1 1
#define HD_CROP_OFF 0
#define HD_VIDEO_DIR_NONE 0
#define HD_VIDEOPROC_PIPE_RAWALL 1
#define HD_VIDEOPROC_PIPE_RAWCAP 2
#define HD_VIDEOPROC_FUNC_3DNR 0x00010000U
#define HD_VIDEOPROC_0_CTRL 400
#define HD_VIDEOPROC_0_IN_0 401
#define HD_VIDEOPROC_0_OUT_0 402
#define HD_VIDEO_FRC_RATIO(a, b) (((a) << 16) | (b))
#define CAP_OUT_FMT 17
#define VIDEOCAP_ALG_FUNC 0
#define RAW_ACTIVE_W 640
#define RAW_ACTIVE_H 480
static unsigned g_thermal_pipeline_id;
static unsigned g_fps = 30;
static unsigned fail_at, calls, keys[32];
static unsigned cleanup_calls, cleanup_keys[5], cgain_next_phase, fail_cleanup;
static unsigned snapshot_next_phase;
static HD_RESULT injected_error;
static HD_RESULT call(unsigned key)
{
    assert(calls < sizeof(keys) / sizeof(keys[0]));
    keys[calls++] = key;
    return calls == fail_at ? injected_error : HD_OK;
}
static void reset(unsigned fail)
{
    fail_at = fail; calls = 0;
    injected_error = -700 - (HD_RESULT)fail;
    memset(keys, 0, sizeof(keys));
    cleanup_calls = cgain_next_phase = 0;
    snapshot_next_phase = 0;
    memset(cleanup_keys, 0, sizeof(cleanup_keys));
}
static HD_RESULT hd_videocap_open(unsigned in, unsigned out, HD_PATH_ID *path)
{
    (void)in; (void)out; HD_RESULT ret = call(CALL_CAP_OPEN);
    if (ret == HD_OK) *path = 1000 + calls;
    return ret;
}
static HD_RESULT hd_videoproc_open(unsigned in, unsigned out, HD_PATH_ID *path)
{
    (void)in; (void)out; HD_RESULT ret = call(CALL_PROC_OPEN);
    if (ret == HD_OK) *path = 1000 + calls;
    return ret;
}
static HD_RESULT hd_videocap_set(HD_PATH_ID path, unsigned key, void *data)
{
    assert(path && data);
    if (key == HD_VIDEOCAP_PARAM_IN) {
        const HD_VIDEOCAP_IN *in = data;
        assert(in->frc == HD_VIDEO_FRC_RATIO(60, 1));
        assert(in->sen_mode == 1U);
        assert(in->out_frame_num == HD_VIDEOCAP_SEN_FRAME_NUM_1);
    }
    if (key == HD_VIDEOCAP_PARAM_OUT) {
        assert(((HD_VIDEOCAP_OUT *)data)->frc == 0);
        assert(((HD_VIDEOCAP_OUT *)data)->depth == VCAP_OUTPUT_DEPTH);
    }
    return call(key);
}
static HD_RESULT hd_videoproc_set(HD_PATH_ID path, unsigned key, void *data)
{
    assert(path && data);
    if (key == HD_VIDEOPROC_PARAM_DEV_CONFIG) {
        HD_VIDEOPROC_DEV_CONFIG *config = data;
        assert(config->pipe == HD_VIDEOPROC_PIPE_RAWCAP);
        assert(config->isp_id == g_thermal_pipeline_id);
        assert(config->ctrl_max.func == HD_VIDEOPROC_FUNC_3DNR);
    }
    if (key == HD_VIDEOPROC_PARAM_CTRL) {
        HD_VIDEOPROC_CTRL *control = data;
        assert(control->func == HD_VIDEOPROC_FUNC_3DNR);
        assert(control->ref_path_3dnr == HD_VIDEOPROC_0_OUT_0);
    }
    return call(key);
}
static HD_RESULT vendor_videoproc_set(HD_PATH_ID path, unsigned key, void *data)
{ assert(path && data); return call(key); }
static HD_RESULT hd_videocap_init(void) { return call(CALL_CAP_INIT); }
static HD_RESULT hd_videoproc_init(void) { return call(CALL_PROC_INIT); }
static HD_RESULT hd_videoenc_init(void) { return call(CALL_OUTPUT_INIT); }
static HD_RESULT hd_gfx_init(void) { return call(CALL_GFX_INIT); }
static HD_RESULT release_module(unsigned key)
{
    assert(cleanup_calls < 5);
    cleanup_keys[cleanup_calls++] = key;
    return cleanup_calls == fail_cleanup ? injected_error : HD_OK;
}
static HD_RESULT hd_videocap_uninit(void) { return release_module(CALL_CAP_UNINIT); }
static HD_RESULT hd_videoproc_uninit(void) { return release_module(CALL_PROC_UNINIT); }
static HD_RESULT hd_videoenc_uninit(void) { return release_module(CALL_OUTPUT_UNINIT); }
static HD_RESULT hd_gfx_uninit(void) { return release_module(CALL_GFX_UNINIT); }
static HD_RESULT vendor_isp_set_common(unsigned key, const ISPT_C_GAIN *cgain)
{
    assert(key == ISPT_ITEM_C_GAIN && cgain->id == g_thermal_pipeline_id);
    assert(cgain->gain[0] == 256 && cgain->gain[1] == 256 && cgain->gain[2] == 256);
    return call(CALL_CGAIN);
}
static int snapshot_writer_start(void) { return call(CALL_SNAPSHOT_START); }
static HD_RESULT uvc_output_open(UVC_OUTPUT *output,
    unsigned width, unsigned height, unsigned fps, unsigned isp_id)
{
    assert(width == 640 && height == 480 && isp_id == g_thermal_pipeline_id);
    assert(fps == (startup_fps ? startup_fps : g_fps));
    HD_RESULT ret = call(CALL_OUTPUT_OPEN);
    if (ret == HD_OK) *output = (UVC_OUTPUT){1, fps};
    return ret;
}
static int usb_closes, fail_usb_close;
static HD_RESULT uvc_output_close(UVC_OUTPUT *output)
{
    ++usb_closes;
    if (fail_usb_close) return injected_error;
    *output = (UVC_OUTPUT){0};
    return HD_OK;
}
static unsigned pulls, releases, faults, stop_at, fail_release, success_every;
static UINT64 clock_ms;
static HD_RESULT pull_error;
static UINT64 liveview_get_time_ms(void) { return clock_ms; }
static void usleep(unsigned duration) { assert(duration >= 1000); clock_ms += duration / 1000; }
static void liveview_request_fault_stop(VIDEO_LIVEVIEW *s, int shutter)
{ assert(!shutter && !s->stop_requested); ++faults; s->stop_requested = 1; }
static HD_RESULT liveview_cap_pull(VIDEO_LIVEVIEW *s, HD_VIDEO_FRAME *frame, int wait_ms)
{
    ++pulls;
    assert(!s->stop_requested && wait_ms == 100 && pulls < 500);
    if (pulls == stop_at) s->stop_requested = 1;
    if (success_every && pulls % success_every == 0) {
        frame->id = 1;
        return HD_OK;
    }
    if (pull_error == -2) clock_ms += wait_ms;
    return pull_error;
}
static HD_RESULT liveview_cap_release(VIDEO_LIVEVIEW *s)
{
    if (++releases != fail_release) return HD_OK;
    liveview_request_fault_stop(s, 0);
    return HD_ERR_NG;
}
'''

MAIN = r'''
static void test_preview_pacing(void)
{
    VIDEO_LIVEVIEW stream = {0};
    for (unsigned fps=30; fps<=60; fps+=30) {
        VCAP_RATE_LIMIT rate = liveview_vcap_rate_init(fps);
        unsigned kept = 0;
        for (unsigned i=0; i<120; ++i) {
            UINT64 timestamp = 1000000ULL + i * 1000000ULL / 60U;
            int result = preview_gate(&stream, &rate, timestamp);
            assert(result == ((fps == 60 || i % 2 == 0) ? KEEP : SKIP));
            kept += result == KEEP;
        }
        assert(kept == fps * 2 && releases == 60 && !faults);
    }
    VCAP_RATE_LIMIT rate = liveview_vcap_rate_init(30);
    for (unsigned i=0; i<120; ++i)
        assert(preview_gate(&stream, &rate, 1000000ULL + i * 50000ULL) == KEEP);
    /* After a gap, allow up to 1 ms jitter without moving later deadlines. */
    assert(preview_gate(&stream, &rate, 8000000) == KEEP);
    assert(preview_gate(&stream, &rate, 8032333) == KEEP);
    assert(rate.next_us == 8066666);
    assert(preview_gate(&stream, &rate, 8050000) == SKIP);
    assert(preview_gate(&stream, &rate, 1000000) == KEEP);
    clock_ms = 0;
    assert(preview_gate(&stream, &rate, 0) == KEEP && !rate.next_us);
    clock_ms = 2000;
    assert(preview_gate(&stream, &rate, 0) == KEEP);
    clock_ms = 2016;
    assert(preview_gate(&stream, &rate, 0) == SKIP);
    assert(preview_gate(&stream, &rate, 2020000) == KEEP);
    int *protected[] = {&g_raw_copy_pending, &g_manual_calibration_active, &bpr_capture};
    for (unsigned i=0; i<3; ++i) {
        *protected[i] = 1;
        assert(preview_gate(&stream, &rate, 2021000+i*2000) == KEEP && !rate.next_us);
        *protected[i] = 0;
        assert(preview_gate(&stream, &rate, 2022000+i*2000) == KEEP);
    }
    fail_release = releases + 1;
    assert(preview_gate(&stream, &rate, 2027000) == FAILED);
    assert(releases == fail_release && faults == 1 && stream.stop_requested);
    releases = faults = fail_release = 0;
    puts("PASS: APP pacing, slow input, timestamp jitter/reset, calibration bypass and skipped buffer release");
}

static void test_idle_preview(void)
{
    VIDEO_LIVEVIEW stream = {0};
    VCAP_RATE_LIMIT rate = liveview_vcap_rate_init(30);
    host_session = 0;
    for (unsigned i=0; i<8; ++i)
        assert(preview_gate(&stream, &rate, 1000000 + i*16666) == SKIP);
    assert(rate.idle && !rate.next_us && releases==8);
    assert(drains==1 && lut_resets==1 && nr_resets==1);
    host_session = 1;
    assert(preview_gate(&stream, &rate, 1133333) == KEEP && !rate.idle);
    host_session = 0;
    rate = liveview_vcap_rate_init(60);
    route = LIVEVIEW_OUTPUT_DSI;
    assert(preview_gate(&stream, &rate, 1150000) == KEEP);
    route = LIVEVIEW_OUTPUT_BOTH;
    assert(preview_gate(&stream, &rate, 1166666) == KEEP);
    route = LIVEVIEW_OUTPUT_UVC;
    stream.cap_snap = 4U;
    assert(preview_gate(&stream, &rate, 1183333) == KEEP);
    stream.cap_snap = 0;
    int *consumers[] = {&recording, &g_raw_copy_pending, &g_manual_calibration_active, &bpr_capture};
    for (unsigned i=0; i<4; ++i) {
        *consumers[i] = 1;
        assert(preview_gate(&stream, &rate, 1200000 + i*16666) == KEEP);
        *consumers[i] = 0;
    }
    assert(!rate.idle && drains==1);
    drain_status = HD_ERR_NG;
    assert(preview_gate(&stream, &rate, 1300000) == FAILED && drains==2 && releases==9);
    host_session = 1;
    releases = 0;
    puts("PASS: idle UVC drains once, clears history and resumes for host, DSI, exports or calibration");
}

static void test_raw_only_pacing(void)
{
    VIDEO_LIVEVIEW stream={0};
    VCAP_RATE_LIMIT rate=liveview_vcap_rate_init(60);
    drain_status=drains=nr_resets=lut_resets=raw_samples=0;
    route=LIVEVIEW_OUTPUT_DSI;
    host_session=1;
    raw_ticket=MIPI_GENERATION|LIVEVIEW_MIPI_NUC;
    for (unsigned i=0;i<60;i++)
        assert(preview_gate(&stream,&rate,1000000ULL+i*1000000ULL/60U)==SKIP);
    assert(raw_samples==60 && drains==1 && lut_resets==1 && nr_resets==1);
    assert(releases==60 && rate.idle);
    /* An attached host only needs preview when USB is an active route. */
    route=LIVEVIEW_OUTPUT_BOTH;
    for (unsigned i=0;i<60;i++)
        assert(preview_gate(&stream,&rate,2000000ULL+i*1000000ULL/60U)==KEEP);
    assert(raw_samples==120 && !rate.idle && releases==60);
    host_session=0;
    assert(preview_gate(&stream,&rate,3000000)==SKIP && drains==2);
    stream.cap_snap=1;
    assert(preview_gate(&stream,&rate,3016667)==KEEP && !rate.idle);
    stream.cap_snap=0;
    int *consumers[]={&recording,&g_manual_calibration_active,&g_raw_copy_pending,&bpr_capture};
    for (unsigned i=0;i<4;i++) {
        *consumers[i]=1;
        assert(preview_gate(&stream,&rate,3033333+i*16667)==KEEP);
        *consumers[i]=0;
    }
    /* Changing the source does not introduce a separate sample timer. */
    raw_ticket+=MIPI_GENERATION;
    unsigned before=raw_samples;
    assert(preview_gate(&stream,&rate,3100000)==SKIP && raw_samples==before+1);
    raw_ticket+=MIPI_GENERATION;
    assert(preview_gate(&stream,&rate,3116667)==SKIP && raw_samples==before+2);
    rate=liveview_vcap_rate_init(30);
    before=raw_samples;
    for (unsigned i=0;i<60;i++) assert(preview_gate(&stream,&rate,4000000ULL+i*1000000ULL/60U)==SKIP);
    assert(raw_samples==before+30);
    host_session=1;
    before=raw_samples;
    for (unsigned i=0;i<60;i++) {
        if (i==1) raw_ticket+=MIPI_GENERATION;
        int accepted=preview_gate(&stream,&rate,5000000ULL+i*1000000ULL/60U);
        assert(accepted==(i%2 ? SKIP:KEEP));
        assert(raw_samples==before+(i+2)/2);
    }
    /* A query reaches the end of correction even when nobody needs ISP output. */
    host_session=0;
    points_ticket=1;
    assert(preview_gate(&stream,&rate,6100000)==SKIP && measurements==1);
    raw_ticket=0;
    assert(preview_gate(&stream,&rate,6150000)==KEEP && measurements==2); /* DSI normal */
    route=LIVEVIEW_OUTPUT_UVC;
    assert(preview_gate(&stream,&rate,6200000)==SKIP && measurements==3);
    points_ticket=0;
    assert(preview_gate(&stream,&rate,6300000)==SKIP && measurements==3);
    raw_ticket=raw_samples=releases=0;
    route=LIVEVIEW_OUTPUT_UVC;
    host_session=1;
    puts("PASS: RAW only drains preview once, shared 60 or 30 FPS with dual output, capture overrides");
}

static void test_startup_skip(void)
{
    VIDEO_LIVEVIEW stream = {0};
    clock_ms = 1000;
    skip_vcap_frame(&stream, 0);
    assert(!pulls && !releases);

    /* Three separate stalls shorter than the limit, over 2s in total. */
    pull_error = -2;
    success_every = 12;
    skip_vcap_frame(&stream, 3);
    assert(pulls == 36 && releases == 3 && !faults && !stream.stop_requested);
    success_every = 0;
    for (pull_error = -2; pull_error <= -1; ++pull_error) {
        /* Both a pull timeout and an immediate SDK error must terminate. */
        pulls = releases = faults = stream.stop_requested = 0;
        clock_ms = 1000;
        skip_vcap_frame(&stream, 1);
        assert(pulls > 1 && !releases && faults == 1 && stream.stop_requested);
        assert(clock_ms >= 1000 + STARTUP_VCAP_STALL_MS && clock_ms < 1300 + STARTUP_VCAP_STALL_MS);
    }
    /* The monotonic clock helper returns zero on failure. */
    clock_ms = pulls = faults = stream.stop_requested = 0;
    pull_error = HD_ERR_NG;
    skip_vcap_frame(&stream, 1);
    assert(pulls == 1 && faults == 1 && !releases && stream.stop_requested);
    pulls = faults = stream.stop_requested = 0;
    clock_ms = 1000;
    pull_error = -2;
    stop_at = 3;
    skip_vcap_frame(&stream, 5);
    assert(pulls == 3 && !faults && !releases);
    pulls = stop_at = stream.stop_requested = 0;
    success_every = fail_release = 1;
    skip_vcap_frame(&stream, 5);
    assert(pulls == 1 && releases == 1 && faults == 1 && stream.stop_requested);
    puts("PASS: startup skip counts released frames and bounds continuous capture failures");
}

static HD_RESULT open_with_usb(VIDEO_LIVEVIEW *stream, HD_DIM *dim)
{
    HD_RESULT ret = open_module(stream, dim);
    return ret == HD_OK ? liveview_finalize_usb(stream) : ret;
}

static void expect_calls(const unsigned *expected, unsigned count)
{
    assert(calls == count);
    for (unsigned i = 0; i < count; ++i) assert(keys[i] == expected[i]);
}

int main(void)
{
    test_preview_pacing();
    test_idle_preview();
    test_raw_only_pacing();
    test_startup_skip();
    HD_DIM dim = {640, 480}; HD_PATH_ID path;
    const unsigned cap_cfg[] = {CALL_CAP_OPEN, HD_VIDEOCAP_PARAM_DRV_CONFIG,
        HD_VIDEOCAP_PARAM_CTRL};
    const unsigned cap_param[] = {HD_VIDEOCAP_PARAM_IN, HD_VIDEOCAP_PARAM_IN_CROP,
        HD_VIDEOCAP_PARAM_OUT, HD_VIDEOCAP_PARAM_FUNC_CONFIG};
    const unsigned proc_cfg[] = {CALL_PROC_OPEN, HD_VIDEOPROC_PARAM_DEV_CONFIG,
        HD_VIDEOPROC_PARAM_FUNC_CONFIG, VENDOR_VIDEOPROC_PARAM_THERMAL_INFO,
        HD_VIDEOPROC_PARAM_CTRL, HD_VIDEOPROC_PARAM_LL_CONFIG};
    const unsigned proc_param[] = {HD_VIDEOPROC_PARAM_OUT,
        HD_VIDEOPROC_PARAM_IN_CROP, HD_VIDEOPROC_PARAM_FUNC_CONFIG};
    const unsigned module_init[] = {CALL_CAP_INIT, CALL_PROC_INIT,
        CALL_OUTPUT_INIT, CALL_GFX_INIT};
    for (unsigned fail = 0; fail <= 3; ++fail) {
        reset(fail); path = 0;
        assert(set_cap_cfg(&path) == (fail ? injected_error : HD_OK));
        expect_calls(cap_cfg, fail ? fail : 3);
        assert(path == (fail == 1 ? 0U : 1001U));
    }
    for (unsigned fail = 0; fail <= 4; ++fail) {
        reset(fail);
        assert(set_cap_param(10) == (fail ? injected_error : HD_OK));
        expect_calls(cap_param, fail ? fail : 4);
    }
    assert(liveview_set_fps(60) == 0 && g_fps == 60);
    reset(0);
    assert(set_cap_param(10) == HD_OK);
    expect_calls(cap_param, 4);
    VIDEO_LIVEVIEW stream60 = {0};
    reset(0);
    assert(open_with_usb(&stream60, &dim) == HD_OK && stream60.uvc_output.uvac_opened);
    LIVEVIEW_CONTEXT ctx = {0};
    reset(0);
    assert(liveview_prepare_usb(&ctx,0,startup_fps)==HD_OK && !calls && !ctx.module_open_attempted);
    startup_fps=60;
    assert(liveview_prepare_usb(&ctx,0,startup_fps)==HD_OK && calls==1 && ctx.module_open_attempted);
    startup_fps=0;
    reset(0);
    assert(open_with_usb(ctx.stream, &dim)==HD_OK && calls==11 && !usb_closes);
    ctx=(LIVEVIEW_CONTEXT){0};
    startup_fps=30;
    reset(0);
    assert(liveview_prepare_usb(&ctx,0,startup_fps)==HD_OK && ctx.stream[0].uvc_output.fps==30);
    startup_fps=0;
    reset(0);
    assert(open_with_usb(ctx.stream, &dim)==HD_OK && calls==12 && usb_closes==1);
    assert(ctx.stream[0].uvc_output.uvac_opened && ctx.stream[0].uvc_output.fps==60);
    VIDEO_LIVEVIEW early = {.uvc_output={1,30}};
    fail_usb_close=1;
    reset(0);
    assert(open_with_usb(&early, &dim)==injected_error && calls==11 && usb_closes==2);
    assert(early.uvc_output.uvac_opened && early.uvc_output.fps==30);
    fail_usb_close=0;
    ctx=(LIVEVIEW_CONTEXT){0};
    startup_fps=60;
    reset(1);
    assert(liveview_prepare_usb(&ctx,0,startup_fps)==HD_OK && calls==1 && usb_closes==3);
    assert(!ctx.stream[0].uvc_output.uvac_opened);
    startup_fps=0;
    reset(0);
    assert(open_with_usb(ctx.stream, &dim)==HD_OK && calls==12);
    assert(ctx.stream[0].uvc_output.fps==60);
    puts("PASS: reuse early UVC only for matching FPS and retain failed close for Stop");
    for (unsigned fps = 0; fps <= 61; ++fps) {
        if (fps != 30 && fps != 60) assert(liveview_set_fps(fps) < 0 && g_fps == 60);
    }
    reset(0);
    assert(liveview_set_fps(30) == 0 && g_fps == 30);
    assert(set_cap_param(10) == HD_OK);
    expect_calls(cap_param, 4);
    puts("PASS: 30/60/30 keeps ATTO640 mode 2 at 60 FPS, UVC follows output FPS");
    for (unsigned fail = 0; fail <= 6; ++fail) {
        reset(fail); path = 0;
        assert(set_proc_cfg(&path, &dim, 11) == (fail ? injected_error : HD_OK));
        expect_calls(proc_cfg, fail ? fail : 6);
        assert(path == (fail == 1 ? 0U : 1001U));
    }
    for (unsigned fail = 0; fail <= 3; ++fail) {
        reset(fail);
        assert(set_proc_param(10, &dim, 22, 2) == (fail ? injected_error : HD_OK));
        expect_calls(proc_param, fail ? fail : 3);
    }
    reset(0); path = 0;
    assert(set_proc_cfg(&path, NULL, 11) == HD_OK && path);
    assert(calls == 5 && keys[1] == HD_VIDEOPROC_PARAM_FUNC_CONFIG);
    reset(0); assert(set_proc_param(10, NULL, 22, 2) == HD_OK);
    assert(calls == 2 && keys[0] == HD_VIDEOPROC_PARAM_IN_CROP);
    for (unsigned fail = 0; fail <= 12; ++fail) {
        VIDEO_LIVEVIEW stream = {0}; reset(fail);
        assert(open_with_usb(&stream, &dim) == (fail ? injected_error : HD_OK));
        assert(calls == (fail ? fail : 12));
        /* A successful open remains published even if its configuration fails. */
        assert(stream.cap_ctrl == (fail == 1 ? 0U : 1001U));
        assert(stream.proc_ctrl == (fail && fail <= 4 ? 0U : 1004U));
        assert(stream.cap_path == (fail && fail <= 10 ? 0U : 1010U));
        assert(stream.proc_path == (fail && fail <= 11 ? 0U : 1011U));
        assert(stream.uvc_output.uvac_opened == (fail ? 0U : 1U));
    }
    for (unsigned fail = 0; fail <= 4; ++fail) {
        reset(fail);
        unsigned count = 0;
        assert(init_module(&count) == (fail ? injected_error : HD_OK));
        assert(count == (fail ? fail-1U : 4U));
        if (fail) assert(exit_module(&count)==HD_OK && !count);
        expect_calls(module_init, fail ? fail : 4);
        assert(cleanup_calls == (fail ? fail - 1U : 0U));
        if (fail >= 2) assert(cleanup_keys[cleanup_calls - 1U] == CALL_CAP_UNINIT);
        if (fail >= 3) assert(cleanup_keys[cleanup_calls - 2U] == CALL_PROC_UNINIT);
        if (fail >= 4) assert(cleanup_keys[0] == CALL_OUTPUT_UNINIT);
    }
    const unsigned reverse[] = {CALL_GFX_UNINIT,CALL_OUTPUT_UNINIT,CALL_PROC_UNINIT,CALL_CAP_UNINIT};
    for (fail_cleanup=1; fail_cleanup<=4; ++fail_cleanup) {
        reset(0);
        unsigned count=0;
        assert(init_module(&count)==HD_OK && count==4);
        assert(exit_module(&count)==injected_error && count==5-fail_cleanup);
        assert(exit_module(&count)==HD_OK && !count);
        assert(exit_module(&count)==HD_OK && cleanup_calls==5);
        for (unsigned i=0; i<5; ++i)
            assert(cleanup_keys[i]==reverse[i-(i>=fail_cleanup)]);
    }
    fail_cleanup=0;
    reset(1);
    assert(startup_cgain() == injected_error && calls == 1 && !cgain_next_phase);
    reset(0);
    assert(startup_cgain() == HD_OK && calls == 1 && cgain_next_phase == 1);
    TEST_START_CONTEXT context = {0};
    reset(1);
    assert(startup_snapshot(&context) == injected_error && calls == 1);
    assert(!context.snapshot_writer_started && !snapshot_next_phase);
    reset(0);
    assert(startup_snapshot(&context) == HD_OK && calls == 1);
    assert(context.snapshot_writer_started && snapshot_next_phase == 1);
    puts("PASS: capture/VideoProc helpers and module open preserve each injected error and stop subsequent calls");
    puts("PASS: opened control/path handles remain published for cleanup after partial initialization");
    puts("PASS: module init rolls back completed stages in reverse order; C gain failure exits before the next startup phase");
    puts("PASS: snapshot writer startup preserves its error and marks ownership only after success");
    return 0;
}
'''


def extract_function(source, name, return_type="HD_RESULT", storage_class="static "):
    match = re.search(r"^" + re.escape(storage_class + return_type) + " " + re.escape(name)
                      + r"\(", source, re.M)
    assert match, name
    start = match.start()
    brace = source.index("{", match.end())
    depth = 1
    end = brace + 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[start:end] + "\n"


def main():
    import firmware as fw
    cc = shutil.which(os.environ.get("CC", "gcc"))
    assert cc
    env = dict(os.environ)
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env.get("PATH", "")
    source = fw.pipeline("liveview_internal.h") + fw.pipeline("liveview.c")
    capture = fw.pipeline("Input/video_capture.c")
    display = fw.pipeline("Processing/display_pipeline.c")
    raw = fw.pipeline("Processing/raw_pipeline.c")
    startup = extract_function(source, "liveview_start_pipeline", "int")
    order = ("cfg_read_startup(", "liveview_prepare_usb(", "init_thermal_frame(", "nuc_bind_runtime(",
             "liveview_start_nuc(", "vendor_isp_set_iq(", "liveview_start_ffc(",
             "init_thermal_TDC_mem(", "open_module(", "liveview_start_capture(ctx, startup.sensor)",
             "skip_vcap_frame(", "liveview_capture_startup_ffc(", "liveview_wait_tables(",
             "app_config_load(", "memcmp(cfg.sensor", "liveview_finalize_usb(",
             "liveview_finish_startup_ffc(", "uvc_output_enable_control(", "uvc_output_start(")
    offsets = [startup.index(step) for step in order]
    assert offsets == sorted(offsets)
    assert not re.search(r"\b(?:sleep|usleep|nanosleep|liveview_sleep_ms)\s*\(", startup), \
        "Liveview startup must wait for captured frames rather than a fixed sleep"
    modes = re.findall(r"^#define ATTO640_MODE_\d+_FPS .+$", source, re.MULTILINE)
    assert len(modes) == 1
    selected = ("\n".join(modes) + "\n" + fw.definitions(capture, "set_cap_cfg", "set_cap_param") +
                fw.definitions(display, "set_proc_cfg", "set_proc_param") +
                fw.definitions(source, "liveview_prepare_usb", "open_module", "liveview_finalize_usb"))
    selected += re.search(r"^#define STARTUP_VCAP_STALL_MS .+$", source, re.M)[0] + "\n"
    selected += extract_function(source, "liveview_is_stopping", "inline int")
    selected += fw.definitions(capture, "skip_vcap_frame")
    selected += fw.declarations(raw, "VCAP_RATE_LIMIT")
    selected += fw.definitions(raw, "liveview_vcap_rate_init", "liveview_vcap_rate_skip")
    # Run the production gate. A skip returns directly after unlocking and releasing VCAP.
    gate = raw.index("const int bpr_bypassed =", raw.index("static int liveview_process_live_frame("))
    selected += """
enum { FAILED=0, SKIP=1, KEEP=2 };
static int g_raw_copy_pending, g_manual_calibration_active, bpr_capture, g_manual_calibration_lock;
static int route, recording, drains, drain_status, lut_resets, nr_resets;
static UINT32 host_session=1;
static unsigned raw_ticket, raw_samples, points_ticket, measurements;
int liveview_get_output_route(void) { return route; }
static int uvc_output_is_idle(const UVC_OUTPUT *output)
{
    assert(output && !g_manual_calibration_lock);
    return !host_session;
}
static int raw_recording_is_busy(void) { assert(!g_manual_calibration_lock); return recording; }
static void agc_lut_worker_clear(int worker) { (void)worker; ++lut_resets; }
static void temporal_nr_reset(int nr) { (void)nr; ++nr_resets; }
static HD_RESULT raw_input_drain(VIDEO_LIVEVIEW *stream)
{
    assert(stream && !g_manual_calibration_lock);
    ++drains;
    return drain_status;
}
""" + fw.definitions(raw, "liveview_output_idle", "liveview_idle_preview") + """
static int liveview_bpr_capture_active(void) { return bpr_capture; }
static int liveview_raw_copy_pending(void) { return g_raw_copy_pending; }
static void pthread_mutex_unlock(int *lock) { assert(*lock == 1); *lock=0; }
static int preview_gate(VIDEO_LIVEVIEW *p_stream0, VCAP_RATE_LIMIT *rate, UINT64 timestamp)
{
    HD_VIDEO_FRAME vcap_video_frame = {.timestamp=timestamp};
    const int output_idle = liveview_output_idle(p_stream0, raw_ticket);
    assert(!g_manual_calibration_lock);
    g_manual_calibration_lock=1;
""" + raw[gate:raw.index("const int bpr_active =", gate)] + """
    raw_samples += ticket != 0;
    if (raw_only) goto raw_delivered;
    if (points_ticket && !calibration) ++measurements;
    if (skip_preview) goto raw_delivered;
    pthread_mutex_unlock(&g_manual_calibration_lock);
    return KEEP;
""" + raw[raw.index("raw_delivered:", gate):raw.index("release_vcap_frame:", gate)] + """
}
"""
    selected += source[source.index("/* Start acquires a prefix"):source.index("static HD_RESULT open_module(")]
    selected += extract_function(source, "liveview_set_fps", "int", "")
    start = source.index("\tcgain.id = g_thermal_pipeline_id;")
    end = source.index("\tgamma_reset();", start)
    selected += "static HD_RESULT startup_cgain(void)\n{\n"
    selected += "    HD_RESULT ret; ISPT_C_GAIN cgain = {0};\n" + source[start:end]
    selected += "    ++cgain_next_phase; return HD_OK;\nexit:\n    return ret;\n}\n"
    start = source.index("\tret = snapshot_writer_start();")
    marker = "\tctx->snapshot_writer_started = 1;"
    end = source.index(marker, start) + len(marker)
    selected += "static HD_RESULT startup_snapshot(TEST_START_CONTEXT *ctx)\n{\n"
    selected += "    HD_RESULT ret;\n" + source[start:end] + "\n"
    selected += "    ++snapshot_next_phase; return HD_OK;\nexit:\n    return ret;\n}\n"
    with tempfile.TemporaryDirectory(prefix="pipeline_init_") as name:
        tmp = Path(name)
        unit = tmp / "initialization.c"
        depth = re.search(r"^#define VCAP_OUTPUT_DEPTH .+$", source, re.M)[0]
        unit.write_text(depth + "\n" + PREFIX + selected + MAIN, encoding="utf-8")
        exe = tmp / "initialization.exe"
        subprocess.run([cc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-I", str(ROOT), str(unit), "-o", str(exe)], env=env, check=True)
        subprocess.run([str(exe)], env=env, check=True)


if __name__ == "__main__":
    main()
