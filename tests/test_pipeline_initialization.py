"""Fault-inject the actual capture/VideoProc initialization functions on host."""
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]

PREFIX = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "Pipeline/liveview.h"
typedef unsigned UINT32;
typedef uint64_t UINT64;
typedef struct { UINT64 timestamp; } HD_VIDEO_FRAME;
typedef int HD_RESULT;
typedef unsigned HD_PATH_ID;
typedef unsigned HD_OUT_ID;
typedef unsigned HD_VIDEO_PXLFMT;
typedef void VOID;
typedef struct { UINT32 w, h; } HD_DIM;
typedef struct { int marker; } HD_VIDEOCAP_SYSCAPS;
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
typedef struct { unsigned func; } HD_VIDEOPROC_CTRL;
typedef struct { unsigned delay_trig_lowlatency; } HD_VIDEOPROC_LL_CONFIG;
typedef struct { unsigned in_func, out_func; } HD_VIDEOPROC_FUNC_CONFIG;
typedef struct { unsigned enable; } VENDOR_VIDEOPROC_THERMAL_INFO;
typedef struct {
    unsigned func; HD_DIM dim; unsigned pxlfmt, dir, frc, depth;
} HD_VIDEOPROC_OUT;
typedef struct { unsigned mode; } HD_VIDEOPROC_CROP;
typedef struct { unsigned id, gain[3]; } ISPT_C_GAIN;
typedef struct { int snapshot_writer_started; } TEST_START_CONTEXT;
typedef struct { unsigned opened; } UVC_OUTPUT;
typedef struct {
    HD_PATH_ID cap_ctrl, proc_ctrl, cap_path, proc_path;
    UVC_OUTPUT uvc_output;
} VIDEO_LIVEVIEW;
enum {
    HD_VIDEOCAP_PARAM_SYSCAPS = 1, HD_VIDEOCAP_PARAM_DRV_CONFIG,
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
#define HD_VIDEOCAP_SEN_MODE_AUTO 1
#define HD_VIDEOCAP_SEN_FRAME_NUM_1 1
#define HD_CROP_OFF 0
#define HD_VIDEO_DIR_NONE 0
#define HD_VIDEOPROC_PIPE_RAWALL 1
#define HD_VIDEOPROC_PIPE_RAWCAP 2
#define HD_VIDEOPROC_0_CTRL 400
#define HD_VIDEOPROC_0_IN_0 401
#define HD_VIDEOPROC_0_OUT_0 402
#define HD_VIDEO_FRC_RATIO(a, b) (((a) << 16) | (b))
#define SEN_OUT_FMT 16
#define CAP_OUT_FMT 17
#define VCAP_OUTPUT_DEPTH 1
#define VIDEOCAP_ALG_FUNC 0
#define RAW_ACTIVE_W 640
#define RAW_ACTIVE_H 480
static unsigned g_thermal_pipeline_id;
static unsigned g_fps = 30, g_runtime_skip_frames;
static UINT64 host_time_ms;
static int manual_calibration, bpr_capture;
static UINT64 liveview_get_time_ms(void) { return host_time_ms; }
static int liveview_manual_calibration_busy(void) { return manual_calibration; }
static int liveview_bpr_capture_active(void) { return bpr_capture; }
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
static HD_RESULT hd_videocap_get(HD_PATH_ID path, unsigned key, void *data)
{
    (void)path; HD_RESULT ret = call(key);
    if (ret == HD_OK) ((HD_VIDEOCAP_SYSCAPS *)data)->marker = 77;
    return ret;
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
    if (key == HD_VIDEOCAP_PARAM_IN)
        assert(((HD_VIDEOCAP_IN *)data)->frc == HD_VIDEO_FRC_RATIO(60, 1));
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
    assert(width == 640 && height == 480 && fps == 30 && isp_id == g_thermal_pipeline_id);
    HD_RESULT ret = call(CALL_OUTPUT_OPEN);
    if (ret == HD_OK) output->opened = 1;
    return ret;
}
'''

MAIN = r'''
static void expect_calls(const unsigned *expected, unsigned count)
{
    assert(calls == count);
    for (unsigned i = 0; i < count; ++i) assert(keys[i] == expected[i]);
}
static int keep_frame(VCAP_RATE_LIMIT *limit, UINT64 timestamp, int raw_copy)
{
    HD_VIDEO_FRAME frame = {timestamp};
    UINT32 runtime_skip_frames = preview_runtime_skip_setting(limit);
    return !liveview_vcap_rate_skip(limit, &frame,
        preview_skip_bypassed(limit, raw_copy, runtime_skip_frames));
}

static void test_preview_pacing(void)
{
    assert(liveview_set_fps(1) == 0 && g_fps == 1);
    assert(liveview_set_fps(0) < 0 && g_fps == 1);
    assert(liveview_set_fps(60) == 0 && g_fps == LIVEVIEW_MAX_UVC_FPS);
    assert(liveview_set_fps(61) < 0 && g_fps == 60);
    VCAP_RATE_LIMIT rate = init_preview_rate();
    assert(rate.period_us == 0);
    for (unsigned i = 0; i < 120; ++i)
        assert(keep_frame(&rate, 1000000ULL + i * 1000000ULL / 60U, 0));

    g_fps = 30;
    rate = init_preview_rate();
    assert(rate.period_us == 33333);
    unsigned kept = 0;
    for (unsigned i = 0; i < 120; ++i)
        kept += keep_frame(&rate, 1000000ULL + i * 1000000ULL / 60U, 0);
    assert(kept == 60);

    rate = init_preview_rate();
    for (unsigned i = 0; i < 120; ++i)
        assert(keep_frame(&rate, 1000000ULL + i * 50000ULL, 0));

    rate = init_preview_rate();
    assert(keep_frame(&rate, 1000000, 0));
    assert(!keep_frame(&rate, 1016666, 0));
    host_time_ms = 0;
    assert(keep_frame(&rate, 0, 0));
    assert(rate.next_us == 0);
    host_time_ms = 2000;
    assert(keep_frame(&rate, 0, 0));
    host_time_ms = 2016;
    assert(!keep_frame(&rate, 0, 0));
    assert(keep_frame(&rate, 3000000, 0));
    assert(keep_frame(&rate, 1000000, 0)); /* Reset on a backward capture clock. */

    assert(keep_frame(&rate, 1001000, 1)); /* RAW copy clears the pending cadence. */
    assert(keep_frame(&rate, 1002000, 0));
    manual_calibration = 1;
    assert(keep_frame(&rate, 1003000, 0));
    manual_calibration = 0;
    assert(keep_frame(&rate, 1004000, 0));
    bpr_capture = 1;
    assert(keep_frame(&rate, 1005000, 0));
    bpr_capture = 0;
    assert(keep_frame(&rate, 1006000, 0));
    puts("PASS: FPS selects all 60 or 30 of 60, preserves slower input and bypasses calibration");
}

enum { PACE_SKIPPED, RUNTIME_SKIPPED, PUSH_FAILED, SUBMITTED };

static int test_preview_frame(VCAP_RATE_LIMIT *limit, unsigned frame_index,
    int raw_copy, int push_ok)
{
    HD_VIDEO_FRAME frame = {1000000ULL + frame_index * 1000000ULL / 60U};
    UINT32 runtime_skip_frames = preview_runtime_skip_setting(limit);
    int bypass_skip = preview_skip_bypassed(limit, raw_copy, runtime_skip_frames);
    if (liveview_vcap_rate_skip(limit, &frame, bypass_skip)) return PACE_SKIPPED;
    if (liveview_runtime_skip(limit, bypass_skip)) return RUNTIME_SKIPPED;
    if (!push_ok) return PUSH_FAILED;
    frame_submitted(limit, bypass_skip, runtime_skip_frames);
    return SUBMITTED;
}

static void test_runtime_skip(void)
{
    const unsigned skips[] = {0, 1, 3};
    g_fps = 30;
    for (unsigned i = 0; i < sizeof(skips) / sizeof(skips[0]); ++i) {
        VCAP_RATE_LIMIT rate = init_preview_rate();
        unsigned submitted = 0, paced = 0, runtime_skipped = 0;
        liveview_set_runtime_skip_frames(skips[i]);
        for (unsigned index = 0; index < 120; ++index) {
            int result = test_preview_frame(&rate, index, 0, 1);
            submitted += result == SUBMITTED;
            paced += result == PACE_SKIPPED;
            runtime_skipped += result == RUNTIME_SKIPPED;
            assert((result == SUBMITTED) == (index % (2 * (skips[i] + 1)) == 0));
        }
        assert(paced == 60);
        assert(submitted == 60 / (skips[i] + 1));
        assert(runtime_skipped == 60 - submitted);
    }

    g_fps = 60;
    liveview_set_runtime_skip_frames(1);
    VCAP_RATE_LIMIT unpaced = init_preview_rate();
    assert(unpaced.period_us == 0);
    for (unsigned i = 0; i < 60; ++i)
        assert(test_preview_frame(&unpaced, i, 0, 1) == (i % 2 ? RUNTIME_SKIPPED : SUBMITTED));

    g_fps = 30;
    VCAP_RATE_LIMIT rate = init_preview_rate();
    assert(test_preview_frame(&rate, 0, 0, 0) == PUSH_FAILED);
    assert(rate.runtime_skip_remaining == 0);
    assert(test_preview_frame(&rate, 1, 0, 1) == PACE_SKIPPED);
    assert(test_preview_frame(&rate, 2, 0, 1) == SUBMITTED);
    assert(rate.runtime_skip_remaining == 1);
    assert(test_preview_frame(&rate, 3, 0, 1) == PACE_SKIPPED);
    assert(rate.runtime_skip_remaining == 1);

    manual_calibration = 1;
    assert(test_preview_frame(&rate, 4, 0, 1) == SUBMITTED);
    manual_calibration = 0;
    bpr_capture = 1;
    assert(test_preview_frame(&rate, 5, 0, 1) == SUBMITTED);
    bpr_capture = 0;
    assert(test_preview_frame(&rate, 6, 1, 1) == SUBMITTED);
    assert(rate.runtime_skip_remaining == 1);
    assert(test_preview_frame(&rate, 7, 0, 1) == RUNTIME_SKIPPED);
    assert(rate.runtime_skip_remaining == 0);
    assert(test_preview_frame(&rate, 8, 0, 1) == PACE_SKIPPED);
    assert(test_preview_frame(&rate, 9, 0, 1) == SUBMITTED);
    liveview_set_runtime_skip_frames(0);
    puts("PASS: runtime skip applies after pacing, works without pacing, preserves protected frames, and arms only after submission");
}

static void test_runtime_skip_live_updates(void)
{
    g_fps = 30;
    VCAP_RATE_LIMIT rate = init_preview_rate();
    liveview_set_runtime_skip_frames(0);
    assert(test_preview_frame(&rate, 0, 0, 1) == SUBMITTED);

    liveview_set_runtime_skip_frames(1);
    UINT64 next_us = rate.next_us;
    assert(test_preview_frame(&rate, 1, 0, 1) == PACE_SKIPPED);
    assert(rate.next_us == next_us);
    assert(test_preview_frame(&rate, 2, 0, 1) == SUBMITTED);
    assert(rate.runtime_skip_remaining == 1);
    assert(test_preview_frame(&rate, 3, 0, 1) == PACE_SKIPPED);
    assert(test_preview_frame(&rate, 4, 0, 1) == RUNTIME_SKIPPED);
    assert(test_preview_frame(&rate, 5, 0, 1) == PACE_SKIPPED);
    assert(test_preview_frame(&rate, 6, 0, 1) == SUBMITTED);

    liveview_set_runtime_skip_frames(0);
    assert(test_preview_frame(&rate, 7, 0, 1) == PACE_SKIPPED);
    assert(rate.runtime_skip_remaining == 0);
    assert(test_preview_frame(&rate, 8, 0, 1) == SUBMITTED);
    assert(test_preview_frame(&rate, 9, 0, 1) == PACE_SKIPPED);

    liveview_set_runtime_skip_frames(3);
    assert(test_preview_frame(&rate, 10, 0, 1) == SUBMITTED);
    assert(test_preview_frame(&rate, 11, 0, 1) == PACE_SKIPPED);
    assert(rate.runtime_skip_remaining == 3);
    liveview_set_runtime_skip_frames(1);
    assert(test_preview_frame(&rate, 12, 0, 1) == SUBMITTED);
    assert(rate.runtime_skip_remaining == 1);
    assert(test_preview_frame(&rate, 13, 0, 1) == PACE_SKIPPED);
    assert(test_preview_frame(&rate, 14, 0, 1) == RUNTIME_SKIPPED);
    assert(test_preview_frame(&rate, 15, 0, 1) == PACE_SKIPPED);

    liveview_set_runtime_skip_frames(2147483647U);
    assert(test_preview_frame(&rate, 16, 0, 1) == SUBMITTED);
    assert(rate.runtime_skip_remaining == 2147483647U);
    liveview_set_runtime_skip_frames(0);
    assert(test_preview_frame(&rate, 17, 0, 1) == PACE_SKIPPED);
    assert(rate.runtime_skip_remaining == 0);
    assert(test_preview_frame(&rate, 18, 0, 1) == SUBMITTED);

    UINT32 in_flight_setting = preview_runtime_skip_setting(&rate);
    liveview_set_runtime_skip_frames(1);
    frame_submitted(&rate, 0, in_flight_setting);
    assert(rate.runtime_skip_remaining == 0);
    assert(test_preview_frame(&rate, 19, 0, 1) == PACE_SKIPPED);
    assert(test_preview_frame(&rate, 20, 0, 1) == SUBMITTED);
    assert(rate.runtime_skip_remaining == 1);
    liveview_set_runtime_skip_frames(0);
    puts("PASS: runtime skip changes on the next frame, cancels the prior countdown and preserves pacing");
}

int main(void)
{
    HD_DIM dim = {640, 480}; HD_PATH_ID path;
    HD_VIDEOCAP_SYSCAPS caps = {0};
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
    reset(1); assert(get_cap_caps(10, &caps) == injected_error && calls == 1);
    assert(!caps.marker);
    reset(0); assert(get_cap_caps(10, &caps) == HD_OK && caps.marker == 77);
    for (unsigned fail = 0; fail <= 3; ++fail) {
        reset(fail); path = 0;
        assert(set_cap_cfg(&path) == (fail ? injected_error : HD_OK));
        expect_calls(cap_cfg, fail ? fail : 3);
        assert(path == (fail == 1 ? 0U : 1001U));
    }
    for (unsigned fail = 0; fail <= 4; ++fail) {
        reset(fail);
        assert(set_cap_param(10, &dim) == (fail ? injected_error : HD_OK));
        expect_calls(cap_param, fail ? fail : 4);
    }
    g_fps = 60;
    reset(0);
    assert(set_cap_param(10, &dim) == HD_OK);
    expect_calls(cap_param, 4);
    puts("PASS: VCAP input requests 60 FPS at both 30 and 60 output settings");
    test_preview_pacing();
    test_runtime_skip();
    test_runtime_skip_live_updates();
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
        assert(open_module(&stream, &dim) == (fail ? injected_error : HD_OK));
        assert(calls == (fail ? fail : 12));
        /* A successful open remains published even if its configuration fails. */
        assert(stream.cap_ctrl == (fail == 1 ? 0U : 1001U));
        assert(stream.proc_ctrl == (fail && fail <= 4 ? 0U : 1004U));
        assert(stream.cap_path == (fail && fail <= 10 ? 0U : 1010U));
        assert(stream.proc_path == (fail && fail <= 11 ? 0U : 1011U));
        assert(stream.uvc_output.opened == (fail ? 0U : 1U));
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
    cc = shutil.which(os.environ.get("CC", "gcc"))
    assert cc
    env = dict(os.environ)
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env.get("PATH", "")
    source = (ROOT / "Pipeline/liveview.c").read_text(encoding="utf-8")
    names = ("get_cap_caps", "set_cap_cfg", "set_cap_param", "set_proc_cfg",
             "set_proc_param", "open_module")
    source_fps = re.search(r"^#define VCAP_SOURCE_FPS .+$", source, re.MULTILINE)
    assert source_fps
    selected = source_fps.group(0) + "\n" + "".join(extract_function(source, name) for name in names)
    selected += source[source.index("/* Start acquires a prefix"):source.index("static HD_RESULT open_module(")]
    limiter_type = re.search(r"typedef struct \{[^{}]*\} VCAP_RATE_LIMIT;", source)
    assert limiter_type
    selected += limiter_type.group(0) + "\n"
    selected += extract_function(source, "liveview_vcap_rate_skip", "int")
    selected += extract_function(source, "liveview_runtime_skip", "int")
    selected += extract_function(source, "liveview_set_fps", "int", "")
    selected += extract_function(source, "liveview_set_runtime_skip_frames", "void", "")
    selected += extract_function(source, "liveview_get_runtime_skip_frames", "unsigned int", "")
    start = source.index("\tconst UINT32 runtime_skip_frames = liveview_get_runtime_skip_frames();")
    end = source.index("\n\tconst int bypass_skip =", start)
    selected += ("static UINT32 preview_runtime_skip_setting(VCAP_RATE_LIMIT *rate_limit)\n{\n"
                 + source[start:end] + "\n    return runtime_skip_frames;\n}\n")
    bypass = re.search(r"\bint bypass_skip = [^;]+;", source)
    assert bypass
    selected += ("static int preview_skip_bypassed(VCAP_RATE_LIMIT *rate_limit, int raw_copy_handled,\n"
                 "    UINT32 runtime_skip_frames)\n{\n"
                 + bypass.group(0) + "\n    return bypass_skip;\n}\n")
    pushed = source.index("push_ret = hd_videoproc_push_in_buf(")
    start = source.index("\tif (!bypass_skip) {", pushed)
    end = source.index("\n\treturn 1;", start)
    selected += ("static void frame_submitted(VCAP_RATE_LIMIT *rate_limit, int bypass_skip,\n"
                 "    UINT32 runtime_skip_frames)\n{\n"
                 + source[start:end] + "\n}\n")
    pacing = source.index("if (liveview_vcap_rate_skip(")
    runtime_skip = source.index("if (liveview_runtime_skip(")
    pre_agc = source.index("/* Corrections: VCAP", runtime_skip)
    assert pacing < runtime_skip < pre_agc
    start = source.index("\tVCAP_RATE_LIMIT rate_limit =")
    end = source.index("\n\t// Skip unstable frames", start)
    selected += ("static VCAP_RATE_LIMIT init_preview_rate(void)\n{\n"
                 + source[start:end] + "\n    return rate_limit;\n}\n")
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
        unit.write_text(PREFIX + selected + MAIN, encoding="utf-8")
        exe = tmp / "initialization.exe"
        subprocess.run([cc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-I", str(ROOT), str(unit), "-o", str(exe)], env=env, check=True)
        subprocess.run([str(exe)], env=env, check=True)


if __name__ == "__main__":
    main()
