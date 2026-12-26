"""Exercise the real LCD0 lifecycle, frame handoff and fallback with mock HDAL."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]

HDAL = r"""
#ifndef TEST_HDAL_H
#define TEST_HDAL_H
#include <stdint.h>
typedef int HD_RESULT, HD_PATH_ID, HD_OUT_ID;
enum {HD_OK=0, HD_ERR_NG=-1, HD_VIDEOOUT_0_CTRL=10, HD_VIDEOOUT_0_IN_0,
      HD_VIDEOOUT_0_OUT_0, HD_VIDEOOUT_PARAM_MODE, HD_VIDEOOUT_PARAM_IN,
      HD_VIDEOOUT_IN_640x480, HD_VIDEOOUT_LCD_0, HD_COMMON_VIDEO_OUT_LCD,
      HD_VIDEO_PXLFMT_YUV420, HD_VIDEO_DIR_NONE};
#define HD_COMMON_MEM_VB_INVALID_BLK UINT32_MAX
typedef struct { unsigned w,h; } DIM;
typedef struct { int output_type, input_dim; struct { int lcd; } output_mode; } HD_VIDEOOUT_MODE;
typedef struct { DIM dim; int pxlfmt,dir; } HD_VIDEOOUT_IN;
typedef struct {
    int pxlfmt;
    DIM dim;
    unsigned blk, loff[2], phy_addr[2], timestamp;
    void *p_next;
} HD_VIDEO_FRAME;
#endif
"""

CASES = r"""
#include <assert.h>
#include <pthread.h>
#include <stdio.h>
#include "hdal.h"

static int state,fail_at,stop_error,close_error,uninit_error,push_error;
static unsigned init_calls,push_calls;

static int next(int expected) {
    assert(state==expected);
    if (fail_at==expected+1) return -11;
    ++state;
    return HD_OK;
}
static int hd_videoout_init(void) { ++init_calls;return next(0); }
static int hd_videoout_open(int in, int out, int *handle) {
    if (out==HD_VIDEOOUT_0_CTRL) {
        assert(!in);
        *handle=101;
        return next(1);
    }
    assert(in==HD_VIDEOOUT_0_IN_0 && out==HD_VIDEOOUT_0_OUT_0);
    *handle=102;
    return next(3);
}
static int hd_videoout_set(int handle, int param, void *data) {
    if (handle==101) {
        HD_VIDEOOUT_MODE *m=data;
        assert(param==HD_VIDEOOUT_PARAM_MODE && m->output_type==HD_COMMON_VIDEO_OUT_LCD);
        assert(m->input_dim==HD_VIDEOOUT_IN_640x480 && m->output_mode.lcd==HD_VIDEOOUT_LCD_0);
        return next(2);
    }
    HD_VIDEOOUT_IN *input=data;
    assert(handle==102 && param==HD_VIDEOOUT_PARAM_IN && input->dim.w==640 && input->dim.h==480);
    assert(input->pxlfmt==HD_VIDEO_PXLFMT_YUV420 && input->dir==HD_VIDEO_DIR_NONE);
    return next(4);
}
static int hd_videoout_start(int handle) { assert(handle==102); return next(5); }
static int hd_videoout_stop(int handle) {
    assert(handle==102 && state==6);
    if (stop_error) return stop_error;
    state=5; return 0;
}
static int hd_videoout_close(int handle) {
    if (handle==102) assert(state==4 || state==5);
    else assert(handle==101 && (state==2 || state==3));
    if (close_error==handle) return -8;
    state=handle==102 ? 3:1;
    return 0;
}
static int hd_videoout_uninit(void) {
    assert(state==1);
    if (uninit_error) return uninit_error;
    state=0;return 0;
}
static int hd_videoout_push_in_buf(int handle,HD_VIDEO_FRAME *frame,void *dst,int wait) {
    assert(state==6 && handle==102 && !dst && !wait && !frame->p_next);
    assert(frame->blk==17 && frame->timestamp==731 && frame->loff[0]==672 && frame->loff[1]==672);
    assert(frame->phy_addr[1]==400000 && frame->phy_addr[0]==4096);
    ++push_calls;
    frame->blk=0; /* simulate a driver which writes the input descriptor */
    return push_error;
}
#include "Pipeline/Output/DSI/dsi_output.c"
#include "Pipeline/Output/output_route.h"

int main(void) {
    HD_VIDEO_FRAME frame={.pxlfmt=HD_VIDEO_PXLFMT_YUV420,.dim={640,480},.blk=17,
        .loff={672,672},.phy_addr={4096,400000},.timestamp=731,.p_next=&frame};
    assert(!output_route_set(0) && !output_route_push_dsi(&frame) && !init_calls);
    assert(output_route_set(-1)<0 && output_route_set(3)<0 && !init_calls);
    for (fail_at=1; fail_at<=6; ++fail_at) {
        assert(output_route_set(1)==-11 && state==0);
        assert(!output_route_get() && !output_route_push_dsi(&frame) && output_route_status().error==-11);
    }
    fail_at=0;
    assert(!output_route_set(2) && state==6 && init_calls==7);
    assert(!output_route_set(1) && output_route_get()==1 && init_calls==7);
    assert(!output_route_set(2) && output_route_get()==2 && init_calls==7);
    assert(output_route_push_dsi(&frame) && frame.blk==17 && frame.p_next==&frame);
    assert(output_route_status().submitted==1 && !output_route_status().dropped);
    frame.loff[1]=639;
    assert(!output_route_push_dsi(&frame) && push_calls==1);
    frame.loff[1]=672;
    assert(output_route_push_dsi(&frame) && output_route_status().dropped==1);
    stop_error=-7;
    assert(output_route_set(0)==-7 && output_route_get()==2 && state==6);
    stop_error=0;
    close_error=102;
    assert(output_route_stop()==-8 && state==5 && !output_route_get());
    close_error=101;
    assert(output_route_stop()==-8 && state==3);
    close_error=0;
    uninit_error=-9;
    assert(output_route_stop()==-9 && state==1);
    uninit_error=0;
    assert(!output_route_stop() && !state && !output_route_status().submitted);
    assert(!output_route_set(1) && state==6);
    push_error=-55;
    for (int i=0; i<29; ++i) assert(!output_route_push_dsi(&frame) && output_route_get()==1);
    push_error=0;
    assert(output_route_push_dsi(&frame) && output_route_get()==1 && !output_route_status().error);
    push_error=-55;
    for (int i=0; i<30; ++i) assert(!output_route_push_dsi(&frame));
    assert(!output_route_get() && !state && output_route_status().error==-55);
    assert(output_route_status().submitted==1 && output_route_status().dropped==59);
    push_error=0;
    assert(!output_route_set(2) && output_route_push_dsi(&frame));
    assert(!output_route_set(0) && !state && !output_route_push_dsi(&frame));
    assert(!output_route_stop() && !output_route_stop());
    puts("PASS: LCD0 setup, nonblocking NV12, route switches, failed start/stop recovery and UVC fallback");
    return 0;
}
"""


def main():
    compiler = shutil.which(os.environ.get("CC", "gcc"))
    assert compiler, "gcc is required"
    env = dict(os.environ)
    env["PATH"] = str(Path(compiler).parent) + os.pathsep + env.get("PATH", "")
    with tempfile.TemporaryDirectory(prefix="dsi_output_") as directory:
        tmp = Path(directory)
        (tmp / "hdal.h").write_text(HDAL, encoding="utf-8")
        unit, exe = tmp / "dsi.c", tmp / "dsi.exe"
        unit.write_text(CASES, encoding="utf-8")
        subprocess.run([compiler, "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-I", str(tmp), "-I", str(ROOT), str(unit),
                        str(ROOT / "Pipeline/Output/output_route.c"), "-pthread", "-o", str(exe)],
                       env=env, check=True)
        subprocess.run([str(exe)], env=env, check=True, timeout=10)


if __name__ == "__main__":
    main()
