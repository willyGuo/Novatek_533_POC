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
typedef uintptr_t UINTPTR, HD_COMMON_MEM_VB_BLK;
#define MAKEFOURCC(a,b,c,d) 0x4d
enum { HD_VIDEOOUT_IN_AUTO=99, HD_VIDEOOUT_PARAM_SYSCAPS,
       HD_COMMON_MEM_COMMON_POOL, DDR_ID0, HD_COMMON_MEM_MEM_TYPE_CACHE, HD_COMMON_MEM_DMA_FROM_DEVICE };
enum {HD_OK=0, HD_ERR_NG=-1, HD_VIDEOOUT_0_CTRL=10, HD_VIDEOOUT_0_IN_0,
      HD_VIDEOOUT_0_OUT_0, HD_VIDEOOUT_PARAM_MODE, HD_VIDEOOUT_PARAM_IN,
      HD_VIDEOOUT_LCD_0, HD_COMMON_VIDEO_OUT_LCD,
      HD_VIDEO_PXLFMT_YUV420, HD_VIDEO_DIR_NONE};
#define HD_COMMON_MEM_VB_INVALID_BLK UINT32_MAX
typedef struct { unsigned w,h; } DIM;
typedef struct { DIM output_dim; } HD_VIDEOOUT_SYSCAPS;
typedef struct { int output_type, input_dim; struct { int lcd; } output_mode; } HD_VIDEOOUT_MODE;
typedef struct { DIM dim; int pxlfmt,dir; } HD_VIDEOOUT_IN;
typedef struct {
    int pxlfmt;
    DIM dim;
    unsigned blk, loff[2], pw[2], ph[2], sign, ddr_id;
    UINTPTR phy_addr[2];
    uint64_t timestamp, count;
    void *p_next;
} HD_VIDEO_FRAME;
#endif
"""

CASES = r"""
#include <assert.h>
#include <pthread.h>
#include <stdio.h>
#include "hdal.h"
#include <string.h>
#include <unistd.h>
#include "Pipeline/Output/DSI/mipi_raw.h"
#define MIPI_PANEL_MODE_PATH "raw_mode"
static int raw, bad_caps, bad_input, allocated, mapped, pack_stall;
enum { FAIL_VB=1, FAIL_PA, FAIL_MAP, FAIL_FLUSH, FAIL_COPY, FAIL_PUSH };
static int fail_raw;
static unsigned char surface[MIPI_NV12_BYTES], image[600000];
static unsigned input_maps, input_mapped, input_syncs, video_flushes, unmap_fail;
static int sync_error;
static HD_VIDEO_FRAME *original;
static HD_COMMON_MEM_VB_BLK hd_common_mem_get_block(int pool, unsigned bytes, int ddr) {
    assert(pool==HD_COMMON_MEM_COMMON_POOL && bytes==MIPI_NV12_BYTES && ddr==DDR_ID0 && !allocated);
    if (fail_raw==FAIL_VB) return HD_COMMON_MEM_VB_INVALID_BLK;
    allocated=1;
    return 73;
}
static UINTPTR hd_common_mem_blk2pa(unsigned block) { assert(block==73); return fail_raw==FAIL_PA ? 0 : (UINTPTR)surface; }
static void *hd_common_mem_mmap(int kind,UINTPTR pa,unsigned size) {
    assert(kind==HD_COMMON_MEM_MEM_TYPE_CACHE);
    if (pa!=(UINTPTR)surface) {
        assert(mapped && !raw && !input_mapped && !(pa%4096) && pa>=4096 && pa-4096+size<=sizeof(image));
        ++input_maps;
        input_mapped=size;
        return image+(pa-4096);
    }
    assert(!mapped && size==MIPI_NV12_BYTES);
    if(fail_raw==FAIL_MAP) return NULL;
    mapped=1; return surface;
}
static int hd_common_mem_cache_sync(void *p,unsigned size,int dir) {
    assert(dir==HD_COMMON_MEM_DMA_FROM_DEVICE && input_mapped==size && p!=surface);
    ++input_syncs;
    return sync_error;
}
static int hd_common_mem_flush_cache(void *p,unsigned size) {
    assert(p==surface && mapped && size==MIPI_NV12_BYTES && !input_mapped);
    if (!raw) ++video_flushes;
    if(fail_raw==FAIL_FLUSH) return -41;
    if (__atomic_load_n(&pack_stall,__ATOMIC_ACQUIRE)) {
        __atomic_store_n(&pack_stall,2,__ATOMIC_RELEASE);
        while (__atomic_load_n(&pack_stall,__ATOMIC_ACQUIRE)==2) usleep(1000);
    }
    return 0;
}
static int hd_common_mem_munmap(void *p,unsigned size) {
    if (unmap_fail) { --unmap_fail; return -9; }
    if (p!=surface) {
        assert(input_mapped==size);
        input_mapped=0;
        return 0;
    }
    assert(size==MIPI_NV12_BYTES && mapped); mapped=0; return 0;
}
static int hd_common_mem_release_block(unsigned block) {
    assert(block==73 && allocated && !mapped); allocated=0; return 0;
}
#include "Pipeline/Output/DSI/dsi_frame.c"
#include "Pipeline/Output/DSI/mipi_raw.c"
#define sysconf(key) 4096L
#include "Pipeline/Output/DSI/dsi_video.c"

static int state,fail_at,stop_error,close_error,uninit_error,push_error;
static unsigned init_calls,push_calls,raw_push_calls;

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
        assert(m->input_dim==HD_VIDEOOUT_IN_AUTO && m->output_mode.lcd==HD_VIDEOOUT_LCD_0);
        FILE *mode=fopen(MIPI_PANEL_MODE_PATH,"r");
        assert(mode);
        int c=fgetc(mode);
        assert(c=='1' || c=='Y' || c=='0' || c=='N');
        raw=c=='1' || c=='Y';
        fclose(mode);
        return next(2);
    }
    HD_VIDEOOUT_IN *input=data;
    assert(handle==102 && param==HD_VIDEOOUT_PARAM_IN && input->dim.w==1280 && input->dim.h==480);
    assert(input->pxlfmt==HD_VIDEO_PXLFMT_YUV420 && input->dir==HD_VIDEO_DIR_NONE);
    return next(4);
}
static int hd_videoout_get(int handle,int param,void *data) {
    if (param==HD_VIDEOOUT_PARAM_IN) {
        assert(handle==102 && state==5);
        HD_VIDEOOUT_IN *in=data;
        in->dim=(DIM){1280,bad_input==(raw ? 1:2) ? 478:480};
        in->pxlfmt=HD_VIDEO_PXLFMT_YUV420;
        in->dir=HD_VIDEO_DIR_NONE;
        return HD_OK;
    }
    HD_VIDEOOUT_SYSCAPS *caps=data;
    assert(handle==101 && param==HD_VIDEOOUT_PARAM_SYSCAPS);
    /* A mode set on the control handle alone has not opened the KFlow unit. */
    if (state==3 || (raw && bad_caps==2)) return -24;
    assert(state==4);
    caps->output_dim = (bad_caps==(raw ? 1:3)) ? (DIM){640,480} : (DIM){1280,480};
    return HD_OK;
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
    if (raw) {
        assert(frame->blk==73 && frame->phy_addr[0]==(UINTPTR)surface);
        assert(frame->phy_addr[1]==(UINTPTR)(surface+MIPI_Y_BYTES));
        assert(frame->dim.w==1280 && frame->dim.h==480 && frame->loff[0]==1280);
        assert(frame->count==0x123456789ULL && frame->timestamp==25383333);
        assert(frame->ph[0]==480 && frame->ph[1]==240);
        for (unsigned i=0;i<640*480;i++) {
            unsigned value=(0x1234U + i*197U) & 0xffffU;
            assert(surface[2*i]==(value & 255) && surface[2*i+1]==(value>>8));
            assert(surface[1280*480+i]==128);
        }
        __atomic_fetch_add(&raw_push_calls,1,__ATOMIC_RELEASE);
        ++push_calls;
        return push_error;
    }
    assert(frame->blk==73 && frame->sign==0x4d && frame->pxlfmt==HD_VIDEO_PXLFMT_YUV420);
    assert(frame->timestamp==original->timestamp && frame->count==original->count);
    assert(frame->dim.w==1280 && frame->dim.h==480 && frame->loff[0]==1280 && frame->loff[1]==1280);
    assert(frame->pw[0]==1280 && frame->pw[1]==1280 && frame->ph[0]==480 && frame->ph[1]==240);
    assert(frame->phy_addr[0]==(UINTPTR)surface && frame->phy_addr[1]==(UINTPTR)(surface+1280*480));
    /* Independent reference for every Y, U and V byte, including both edges. */
    for (unsigned row=0;row<720;row++) {
        unsigned plane=row>=480;
        const uint8_t *src=image+(original->phy_addr[plane]-4096)+(row-plane*480)*original->loff[plane];
        for (unsigned x=0;x<1280;x++) {
            unsigned index=plane ? 2*(x/4)+(x&1) : x/2;
            assert(surface[row*1280+x]==src[index]);
        }
    }
    ++push_calls;
    frame->blk=0; /* simulate a driver which writes the input descriptor */
    return push_error;
}
#include "Pipeline/Output/DSI/dsi_output.c"
#include "Pipeline/Output/output_route.h"

static OUTPUT_ERROR switch_error;
static int set_route(int route, int source) {
    return output_route_set(route, source, &switch_error);
}
static int normal_route(int route) { return set_route(route,0); }

static int push_video(HD_VIDEO_FRAME *frame) {
    return output_route_push_dsi(frame,output_mipi_ticket(),0);
}
typedef uint8_t UINT8;
/* Insert the firmware's pattern generator. */
static void check_video(HD_VIDEO_FRAME *frame) {
    bad_caps=3;
    assert(normal_route(1)<0 && !state && !strcmp(switch_error.code,"MIPI_OUTPUT_SIZE_MISMATCH"));
    assert(switch_error.width==640 && switch_error.height==480);
    bad_caps=0;
    bad_input=2;
    assert(normal_route(1)<0 && !state && !strcmp(switch_error.code,"MIPI_INPUT_SIZE_MISMATCH"));
    bad_input=0;
    assert(!normal_route(2) && !raw && !queue.running);
    unsigned opens=init_calls, ticket=output_mipi_ticket();
    assert(!normal_route(2) && ticket==output_mipi_ticket());
    assert(!output_route_push_raw(frame,ticket));
    HD_VIDEO_FRAME saved=*frame;
    frame->loff[0]=frame->loff[1]=640;
    frame->phy_addr[0]=4096;
    frame->phy_addr[1]=4096+640*480;
    for (unsigned id=1;id<=10;id++) {
        unsigned flushes=video_flushes, maps=input_maps;
        static uint8_t expected[PATTERN_FRAME_BYTES];
        fill_pattern(image,id);
        memcpy(expected,image,sizeof(expected));
        output_route_video_changed();
        assert(!output_route_push_dsi(frame,ticket,id));
        ticket=output_mipi_ticket();
        assert(output_route_push_dsi(frame,ticket,id));
        ++frame->count;
        frame->timestamp+=16667;
        assert(output_route_push_dsi(frame,ticket,id));
        assert(video_flushes==flushes+1 && input_maps==maps+1 && input_maps==input_syncs);
        assert(!memcmp(image,expected,sizeof(expected))); /* JPEG input remains unchanged. */
        if (id==5) {
            for (unsigned x=0;x<1280;x++) {
                assert(surface[x]==(uint8_t)(x/2));
                assert(surface[479*1280+x]==surface[x]);
            }
        }
    }
    *frame=saved;
    output_route_video_changed();
    unsigned flushes=video_flushes, maps=input_maps;
    assert(push_video(frame));
    image[16]^=0xff;
    assert(push_video(frame));
    assert(video_flushes==flushes+2 && input_maps==maps+4 && init_calls==opens);
    for (int fail=FAIL_VB;fail<=FAIL_FLUSH;fail++) {
        fail_raw=fail;
        assert(!push_video(frame));
        fail_raw=0;
        assert(push_video(frame));
    }
    sync_error=-29;
    assert(!push_video(frame) && output_route_status().error==-29);
    sync_error=0;
    assert(push_video(frame));
    unmap_fail=1;
    assert(output_route_stop()==-9 && allocated && mapped);
    assert(!output_route_stop() && !input_mapped && !allocated && !mapped);
    puts("PASS: 1280x480 Y/UV pairs, padding, ten cached patterns, source changes, faults and Stop retry");
}

static void fill_raw(uint8_t *dst) {
    uint16_t *pixels=(uint16_t *)dst;
    for (unsigned i=0;i<640*480;i++)
        pixels[i]=(uint16_t)(0x1234U + i*197U);
}

static void check_raw(HD_VIDEO_FRAME *frame) {
    assert(!normal_route(2));
    unsigned opens=init_calls;
    assert(!remove(MIPI_PANEL_MODE_PATH) && dsi_output_panel_mode()==DSI_PANEL_MISSING);
    assert(set_route(2,5)<0 && state==6 && output_route_get()==2);
    assert(!strcmp(switch_error.code,"MIPI_PANEL_MISSING") && init_calls==opens);
    assert(push_video(frame) && !output_route_status().error);
    assert(!strcmp(switch_error.code,"MIPI_PANEL_MISSING") && !output_route_status().mipi_source);
    FILE *file=fopen(MIPI_PANEL_MODE_PATH,"w");
    assert(file && fputc('?',file)=='?' && !fclose(file));
    assert(set_route(2,1)<0 && !strcmp(switch_error.code,"MIPI_PANEL_UNREADABLE"));
    assert(init_calls==opens && push_video(frame));
    file=fopen(MIPI_PANEL_MODE_PATH,"w");
    assert(file && fputc('N',file)=='N' && !fclose(file) && dsi_output_panel_mode()==0);
    bad_caps=2;
    assert(set_route(2,5)==-24 && state==6 && output_route_get()==2);
    assert(!strcmp(switch_error.code,"MIPI_CAPS_FAILED") && switch_error.result==-24);
    assert(!output_route_status().mipi_source && push_video(frame));
    bad_caps=1;
    assert(set_route(2,3)<0 && state==6 && output_route_get()==2);
    assert(push_video(frame));
    assert(!strcmp(switch_error.code,"MIPI_OUTPUT_SIZE_MISMATCH"));
    assert(switch_error.width==640 && switch_error.height==480 && dsi_output_panel_mode()==0);
    bad_caps=0;
    bad_input=1;
    assert(set_route(2,3)<0 && state==6 && output_route_get()==2 && !raw);
    assert(!strcmp(switch_error.code,"MIPI_INPUT_SIZE_MISMATCH"));
    assert(switch_error.width==1280 && switch_error.height==478);
    bad_input=0;
    assert(!set_route(2,5) && output_route_status().mipi_source==5 && !switch_error.code);
    assert(dsi_output_panel_mode()==1);
    const unsigned raw_opens=init_calls;
    for (unsigned source=1;source<=5;source++) {
        assert(!set_route(2,source) && output_route_status().mipi_source==source);
        assert(init_calls==raw_opens && dsi_output_panel_mode()==1);
    }
    assert(!set_route(2,3) && raw && !push_video(frame));
    assert(output_route_status().mipi_source==3);
    const unsigned started=init_calls, before=output_route_status().submitted;
    unsigned ticket=output_mipi_ticket();
    HD_VIDEO_FRAME cap={.count=0x123456789ULL,.timestamp=25383333};
    __atomic_store_n(&pack_stall,1,__ATOMIC_RELEASE);
    uint8_t *dst=NULL;
    while (!dst) { dst=mipi_raw_reserve(ticket,&cap); if (!dst) usleep(1000); }
    fill_raw(dst);
    mipi_raw_finish(0);
    while (__atomic_load_n(&pack_stall,__ATOMIC_ACQUIRE)!=2) usleep(1000);
    assert(!set_route(2,3) && output_mipi_ticket()==ticket);
    cap.timestamp+=33333;
    assert(mipi_raw_reserve(ticket,&cap));
    mipi_raw_finish(0);
    cap.timestamp+=33333;
    assert(!mipi_raw_reserve(ticket,&cap) && mipi_raw_skipped());
    /* Change stages while one frame is being flushed and one is queued. */
    assert(!set_route(2,5) && init_calls==started);
    assert(!output_route_push_raw(frame,ticket));
    __atomic_store_n(&pack_stall,0,__ATOMIC_RELEASE);
    assert(!set_route(2,3) && init_calls==started);
    ticket=output_mipi_ticket();
    cap.timestamp=25383333;
    __atomic_store_n(&pack_stall,1,__ATOMIC_RELEASE);
    dst=NULL;
    while (!dst) { dst=mipi_raw_reserve(ticket,&cap); if (!dst) usleep(1000); }
    fill_raw(dst);
    mipi_raw_finish(0);
    /* A repeated Write while this frame is being flushed must not invalidate it. */
    while (__atomic_load_n(&pack_stall,__ATOMIC_ACQUIRE)!=2) usleep(1000);
    assert(!set_route(2,3) && output_mipi_ticket()==ticket);
    __atomic_store_n(&pack_stall,0,__ATOMIC_RELEASE);
    /* Poll the mock, not output_route_status(): the latter holds the route
     * lock and can cause the nonblocking worker to skip our only frame. */
    while (!__atomic_load_n(&raw_push_calls,__ATOMIC_ACQUIRE)) usleep(1000);
    assert(!normal_route(2) && !raw && !allocated && !mapped && output_mipi_ticket() && !(output_mipi_ticket() & MIPI_SOURCE_MASK));
    assert(output_route_status().submitted==before+1 && push_video(frame));
    assert(!output_route_stop() && !state);
    puts("PASS: mode rollback, stale RAW rejection, idempotent Write, bounded queue and VB release");
}

static void check_raw_failure(int mode)
{
    fail_raw=mode;
    push_error=mode==FAIL_PUSH ? -55 : 0;
    assert(!set_route(1,3));
    unsigned ticket=output_mipi_ticket();
    HD_VIDEO_FRAME cap={.count=0x123456789ULL,.timestamp=25383333};
    /* Bad or stale tickets do not count toward the active mode's failures. */
    output_route_raw_failed(ticket+MIPI_GENERATION,-33);
    assert(output_route_status().dropped==0);
    for (int i=0;i<30;i++) {
        uint8_t *dst=NULL;
        while (!dst) {
            dst=mipi_raw_reserve(ticket,&cap);
            if (!dst) usleep(1000);
        }
        unsigned prev=mipi_raw_skipped();
        fill_raw(dst);
        mipi_raw_finish(mode==FAIL_COPY ? -1 : 0);
        while (mipi_raw_skipped()==prev) usleep(1000);
        if (i==28) {
            assert(output_route_get()==1 && output_route_status().dropped==29);
            assert(!set_route(1,3) && output_mipi_ticket()==ticket);
        }
    }
    OUTPUT_ROUTE_STATUS out=output_route_status();
    assert(!out.route && !out.mipi_source && out.dropped==30 && !out.submitted);
    assert(out.error==(mode==FAIL_FLUSH ? -41 : mode==FAIL_PUSH ? -55 : HD_ERR_NG));
    /* Check cleanup before another Stop or Write can hide a retained worker. */
    pthread_mutex_lock(&queue.mutex);
    while (queue.running) pthread_cond_wait(&queue.ready,&queue.mutex);
    assert(!queue.jobs && !allocated && !mapped && !queue.pending);
    pthread_mutex_unlock(&queue.mutex);
    assert(!state && !output_mipi_ticket());
    fail_raw=push_error=0;
    assert(!set_route(2,3) && output_mipi_ticket()!=ticket);
    assert(!output_route_stop());
}

int main(void) {
    HD_VIDEO_FRAME frame={.pxlfmt=HD_VIDEO_PXLFMT_YUV420,.dim={640,480},.blk=17,
        .loff={672,688},.phy_addr={4112,400018},.timestamp=731,.count=65,.p_next=&frame};
    original=&frame;
    for (unsigned i=0;i<sizeof(image);i++) image[i]=(uint8_t)(i*53+i/127);
    assert(!normal_route(0) && !push_video(&frame) && !init_calls);
    assert(normal_route(-1)<0 && normal_route(3)<0 && !init_calls);
    assert(normal_route(1)<0 && !strcmp(switch_error.code,"MIPI_PANEL_MISSING") && !init_calls);
    FILE *mode_file=fopen(MIPI_PANEL_MODE_PATH,"w");
    assert(mode_file && fputc('Y',mode_file)=='Y' && !fclose(mode_file));
    for (fail_at=1; fail_at<=6; ++fail_at) {
        assert(normal_route(1)==-11 && state==0);
        assert(switch_error.result==-11 && switch_error.code);
        assert(!output_route_get() && !push_video(&frame) && output_route_status().error==-11);
    }
    fail_at=0;
    assert(!normal_route(2) && state==6 && init_calls==7);
    assert(!normal_route(1) && output_route_get()==1 && init_calls==7);
    assert(!normal_route(2) && output_route_get()==2 && init_calls==7);
    assert(push_video(&frame) && frame.blk==17 && frame.p_next==&frame);
    assert(output_route_status().submitted==1 && !output_route_status().dropped);
    frame.loff[1]=639;
    assert(!push_video(&frame) && push_calls==1);
    frame.loff[1]=672;
    assert(push_video(&frame) && output_route_status().dropped==1);
    stop_error=-7;
    assert(normal_route(0)==-7 && output_route_get()==2 && state==6);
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
    assert(!normal_route(1) && state==6);
    push_error=-55;
    for (int i=0; i<29; ++i) assert(!push_video(&frame) && output_route_get()==1);
    push_error=0;
    assert(push_video(&frame) && output_route_get()==1 && !output_route_status().error);
    push_error=-55;
    for (int i=0; i<30; ++i) assert(!push_video(&frame));
    assert(!output_route_get() && !state && output_route_status().error==-55);
    assert(output_route_status().submitted==1 && output_route_status().dropped==59);
    push_error=0;
    assert(!normal_route(2) && push_video(&frame));
    assert(!normal_route(0) && !state && !push_video(&frame));
    assert(!output_route_stop() && !output_route_stop());
    check_video(&frame);
    check_raw(&frame);
    for (int mode=FAIL_VB;mode<=FAIL_PUSH;mode++) check_raw_failure(mode);
    puts("PASS: copy, VB, address, mapping, cache and VideoOut errors recover to UVC and retire worker");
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
        pattern = (ROOT / "Pipeline/Processing/test_pattern.c").read_text(encoding="utf-8")
        dimensions = pattern[pattern.index("enum {"):pattern.index("typedef struct")]
        generator = pattern[pattern.index("static UINT8 pattern_luma"):pattern.index("static HD_RESULT prepare_buffer")]
        unit.write_text(CASES.replace("/* Insert the firmware's pattern generator. */", dimensions + generator),
                        encoding="utf-8")
        subprocess.run([compiler, "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-I", str(tmp), "-I", str(ROOT), str(unit),
                        str(ROOT / "Pipeline/Output/output_route.c"),
                        "-pthread", "-o", str(exe)],
                       env=env, check=True)
        subprocess.run([str(exe)], cwd=tmp, env=env, check=True, timeout=10)


if __name__ == "__main__":
    main()
