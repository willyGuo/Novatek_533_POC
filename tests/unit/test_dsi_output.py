"""Exercise the real LCD0 lifecycle, frame handoff and fallback with mock HDAL."""
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]

HDAL = r"""
#ifndef TEST_HDAL_H
#define TEST_HDAL_H
#include <stdint.h>
#include <time.h>
extern unsigned mock_ms;
static inline int mock_time(struct timespec *now) {
    now->tv_sec=mock_ms/1000;
    now->tv_nsec=(mock_ms%1000)*1000000L;
    return 0;
}
#define clock_gettime(id, now) mock_time(now)
typedef int HD_RESULT, HD_PATH_ID, HD_OUT_ID;
typedef unsigned BOOL;
typedef uintptr_t UINTPTR, HD_COMMON_MEM_VB_BLK;
#define MAKEFOURCC(a,b,c,d) 0x4d
enum { HD_VIDEOOUT_IN_AUTO=99, HD_VIDEOOUT_PARAM_SYSCAPS,
       HD_COMMON_MEM_COMMON_POOL, DDR_ID0, HD_COMMON_MEM_MEM_TYPE_CACHE, HD_COMMON_MEM_DMA_FROM_DEVICE };
enum {HD_OK=0, HD_ERR_NG=-1, HD_ERR_OVERRUN=-55, HD_VIDEOOUT_0_CTRL=10, HD_VIDEOOUT_0_IN_0,
      HD_VIDEOOUT_0_OUT_0, HD_VIDEOOUT_PARAM_MODE, HD_VIDEOOUT_PARAM_IN,
      HD_VIDEOOUT_LCD_0, HD_COMMON_VIDEO_OUT_LCD,
      HD_VIDEO_PXLFMT_YUV420, HD_VIDEO_DIR_NONE, HD_FB0=0, HD_VIDEO_PXLFMT_ARGB4444=42,
      HD_VIDEOOUT_PARAM_FB_FMT, HD_VIDEOOUT_PARAM_FB_DIM, HD_VIDEOOUT_PARAM_FB_ATTR,
      HD_VIDEOOUT_PARAM_FB_ENABLE};
#define HD_COMMON_MEM_VB_INVALID_BLK UINT32_MAX
typedef struct { unsigned w,h; } DIM;
typedef struct { int fb_id,fmt; } HD_FB_FMT;
typedef struct { int fb_id; DIM input_dim; struct { unsigned x,y,w,h; } output_rect; } HD_FB_DIM;
typedef struct { int fb_id; uint8_t alpha_blend, alpha_1555; BOOL colorkey_en; } HD_FB_ATTR;
typedef struct { int fb_id; BOOL enable; } HD_FB_ENABLE;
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

VENDOR = r"""
#ifndef TEST_VENDOR_VIDEOOUT_H
#define TEST_VENDOR_VIDEOOUT_H
enum { VENDOR_VIDEOOUT_ID0=0, VENDOR_VIDEOOUT_ITEM_FB_INIT, VENDOR_VIDEOOUT_ITEM_FB_UNINIT, VENDOR_VIDEOOUT_ITEM_PARAM_IN };
typedef struct { unsigned queue_depth; } VENDOR_VIDEOOUT_IN;
typedef struct { int fb_id; UINTPTR pa_addr; unsigned buf_len; } VENDOR_FB_INIT;
typedef struct { int fb_id; } VENDOR_FB_UNINIT;
#endif
"""

CASES = r"""
#include <assert.h>
#include <pthread.h>
#include <stdio.h>
#include "hdal.h"
#include "vendor_videoout.h"
#include <string.h>
#include <unistd.h>
#include "Pipeline/Output/DSI/mipi_raw.h"
#include "Pipeline/Output/output_route.h"
#include "Pipeline/Processing/test_pattern.h"
#include "ISP/Pseudo/pseudo.h"
#define MIPI_FULL_RANGE_PATH "full_range"
static int palette, pattern_active;
int pseudo_get_mode(void) { return palette; }
int display_test_pattern_active(void) { return pattern_active; }
static int bad_caps, bad_input, allocated, mapped, pack_stall;
static unsigned hold_until_switch;
enum { OSD_FMT=1, OSD_DIM, OSD_ALPHA, OSD_READ, OSD_OFFSET, OSD_ALLOC, OSD_ALIGN, OSD_INIT,
       OSD_FLUSH, OSD_ENABLE, OSD_VERIFY, OSD_DISABLE, OSD_DETACH, OSD_FREE };
static int osd_error, fb_allocated, attached, flushed;
static unsigned enabled, mask_flushes;
static HD_FB_FMT fb_fmt;
static HD_FB_DIM fb_dim;
static uint16_t overlay[1280*480];
static int hd_common_mem_alloc(char *name,UINTPTR *pa,void **va,unsigned bytes,int ddr) {
    assert(!fb_allocated && !attached && !enabled && name && ddr==DDR_ID0);
    assert(bytes==sizeof(overlay));
    if (osd_error==OSD_ALLOC) return -31;
    *pa=osd_error==OSD_ALIGN ? 0x400004 : 0x400000;
    *va=overlay;
    fb_allocated=1;
    return HD_OK;
}
#include "Pipeline/Output/DSI/mipi_format.h"
static int queue_configured, reject_queue;
static int vendor_videoout_set(int id,int item,void *data) {
    if (item==VENDOR_VIDEOOUT_ITEM_PARAM_IN) {
        assert(id==102 && !queue_configured && data);
        assert(((VENDOR_VIDEOOUT_IN *)data)->queue_depth==3 && MIPI_POOL_BLOCKS==5);
        if (reject_queue) return -72;
        queue_configured=1;
        return HD_OK;
    }
    assert(id==VENDOR_VIDEOOUT_ID0 && fb_allocated && !enabled);
    if (item==VENDOR_VIDEOOUT_ITEM_FB_INIT) {
        VENDOR_FB_INIT *fb=data;
        assert(!attached && fb->fb_id==HD_FB0 && fb->pa_addr==0x400000 && fb->buf_len==sizeof(overlay));
        if (osd_error==OSD_INIT) return -32;
        memset(overlay,0,sizeof(overlay)); /* The Linux driver clears memory on FB_INIT. */
        attached=1;
        flushed=0;
    } else {
        assert(item==VENDOR_VIDEOOUT_ITEM_FB_UNINIT && attached && ((VENDOR_FB_UNINIT *)data)->fb_id==HD_FB0);
        if (osd_error==OSD_DETACH) return -33;
        attached=0;
    }
    return HD_OK;
}
static int hd_common_mem_free(UINTPTR pa,void *va) {
    assert(!attached && !enabled && fb_allocated && va==overlay);
    assert(pa==(osd_error==OSD_ALIGN ? 0x400004U : 0x400000U));
    if (osd_error==OSD_FREE) return -34;
    fb_allocated=0;
    return HD_OK;
}
enum { FAIL_VB=1, FAIL_PA, FAIL_MAP, FAIL_FLUSH, FAIL_COPY, FAIL_PUSH };
static int fail_raw;
static unsigned char surface[MIPI_NV12_BYTES], image[600000];
static unsigned input_maps, input_mapped, input_syncs, video_flushes, unmap_fail;
static int sync_error;
static HD_VIDEO_FRAME *original;
static HD_COMMON_MEM_VB_BLK hd_common_mem_get_block(int pool, unsigned bytes, int ddr) {
    assert(pool==HD_COMMON_MEM_COMMON_POOL && bytes==MIPI_NV12_BYTES && ddr==DDR_ID0 && !allocated);
    if (fail_raw==FAIL_VB) return HD_COMMON_MEM_VB_INVALID_BLK;
    memset(surface,0xa5,sizeof(surface)); /* Common blocks need fresh chroma on every lease. */
    allocated=1;
    return 73;
}
static UINTPTR hd_common_mem_blk2pa(unsigned block) { assert(block==73); return fail_raw==FAIL_PA ? 0 : (UINTPTR)surface; }
static void *hd_common_mem_mmap(int kind,UINTPTR pa,unsigned size) {
    assert(kind==HD_COMMON_MEM_MEM_TYPE_CACHE);
    if (pa!=(UINTPTR)surface) {
        assert(mapped && !input_mapped && !(pa%4096) && pa>=4096 && pa-4096+size<=sizeof(image));
        if (!palette || pattern_active)
            assert(pa+size==original->phy_addr[0]+479*original->loff[0]+640);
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
    if (p==overlay) {
        assert(fb_allocated && attached && !enabled && !flushed && size==sizeof(overlay));
        for (unsigned row=0;row<480;row++)
            for (unsigned x=0;x<1280;x++)
                assert(overlay[row*1280+x]==((x&1) ? 0x0000 : 0xf000));
        if (osd_error==OSD_FLUSH) return -35;
        flushed=1;
        ++mask_flushes;
        return HD_OK;
    }
    assert(p==surface && mapped && size==MIPI_NV12_BYTES && !input_mapped);
    if (!(output_mipi_ticket() & MIPI_SOURCE_MASK)) ++video_flushes;
    if(fail_raw==FAIL_FLUSH) return -41;
    if (hold_until_switch) {
        /* Force RAW to finish packing after publication of the video source. */
        __atomic_store_n(&pack_stall,2,__ATOMIC_RELEASE);
        while (output_mipi_ticket()==hold_until_switch) usleep(1000);
    } else if (__atomic_load_n(&pack_stall,__ATOMIC_ACQUIRE)) {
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
static int hold_stop;
unsigned mock_ms=100;
static unsigned init_calls,stop_calls,push_calls,raw_push_calls;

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
    if (handle==101 && param!=HD_VIDEOOUT_PARAM_MODE) {
        assert(state==5 || state==6);
        if (param==HD_VIDEOOUT_PARAM_FB_FMT) {
            fb_fmt=*(HD_FB_FMT *)data;
            assert(fb_fmt.fb_id==HD_FB0 && fb_fmt.fmt==HD_VIDEO_PXLFMT_ARGB4444);
            return osd_error==OSD_FMT ? -36 : HD_OK;
        }
        if (param==HD_VIDEOOUT_PARAM_FB_DIM) {
            fb_dim=*(HD_FB_DIM *)data;
            assert(fb_dim.fb_id==HD_FB0 && fb_dim.input_dim.w==1280 && fb_dim.input_dim.h==480);
            assert(fb_dim.output_rect.w==1280 && fb_dim.output_rect.h==480);
            assert(!fb_dim.output_rect.x && !fb_dim.output_rect.y);
            return osd_error==OSD_DIM ? -37 : HD_OK;
        }
        if (param==HD_VIDEOOUT_PARAM_FB_ATTR) {
            HD_FB_ATTR *attr=data;
            assert(attr->fb_id==HD_FB0 && attr->alpha_blend==255 && !attr->colorkey_en);
            return osd_error==OSD_ALPHA ? -38 : HD_OK;
        }
        HD_FB_ENABLE *fb=data;
        assert(param==HD_VIDEOOUT_PARAM_FB_ENABLE && attached && fb->fb_id==HD_FB0);
        if (fb->enable) {
            assert(flushed);
            if (osd_error==OSD_ENABLE) return -39;
        } else if (osd_error==OSD_DISABLE) return -40;
        enabled=fb->enable;
        return HD_OK;
    }
    if (handle==101) {
        HD_VIDEOOUT_MODE *m=data;
        assert(param==HD_VIDEOOUT_PARAM_MODE && m->output_type==HD_COMMON_VIDEO_OUT_LCD);
        assert(m->input_dim==HD_VIDEOOUT_IN_AUTO && m->output_mode.lcd==HD_VIDEOOUT_LCD_0);
        return next(2);
    }
    HD_VIDEOOUT_IN *input=data;
    assert(handle==102 && param==HD_VIDEOOUT_PARAM_IN && input->dim.w==1280 && input->dim.h==480);
    assert(input->pxlfmt==HD_VIDEO_PXLFMT_YUV420 && input->dir==HD_VIDEO_DIR_NONE);
    return next(4);
}
static int hd_videoout_get(int handle,int param,void *data) {
    if (handle==101 && param!=HD_VIDEOOUT_PARAM_SYSCAPS) {
        assert(state==5 || state==6);
        if (param==HD_VIDEOOUT_PARAM_FB_ENABLE) {
            HD_FB_ENABLE *fb=data;
            assert(fb->fb_id==HD_FB0 && attached);
            fb->enable=osd_error==OSD_VERIFY ? 0 : enabled;
        } else if (param==HD_VIDEOOUT_PARAM_FB_FMT) {
            assert(((HD_FB_FMT *)data)->fb_id==HD_FB0);
            if (osd_error==OSD_READ) return -42;
            *(HD_FB_FMT *)data=fb_fmt;
        } else {
            HD_FB_DIM *dim=data;
            assert(param==HD_VIDEOOUT_PARAM_FB_DIM && dim->fb_id==HD_FB0);
            *dim=fb_dim;
            if (osd_error==OSD_OFFSET) dim->output_rect.x=1;
        }
        return HD_OK;
    }
    if (param==HD_VIDEOOUT_PARAM_IN) {
        assert(handle==102 && state==5);
        HD_VIDEOOUT_IN *in=data;
        in->dim=(DIM){1280,bad_input ? 478:480};
        bad_input=0;
        in->pxlfmt=HD_VIDEO_PXLFMT_YUV420;
        in->dir=HD_VIDEO_DIR_NONE;
        return HD_OK;
    }
    HD_VIDEOOUT_SYSCAPS *caps=data;
    assert(handle==101 && param==HD_VIDEOOUT_PARAM_SYSCAPS);
    /* A mode set on the control handle alone has not opened the KFlow unit. */
    /* Fail one open only. */
    int fault=bad_caps;
    bad_caps=0;
    if (state==3 || fault==2) return -24;
    assert(state==4);
    caps->output_dim = fault ? (DIM){640,480} : (DIM){1280,480};
    return HD_OK;
}
static int hd_videoout_start(int handle) {
    assert(queue_configured);
    assert(handle==102 && enabled==(unsigned)attached && attached==fb_allocated);
    return next(5);
}
static int hd_videoout_stop(int handle) {
    assert(handle==102 && state==6);
    ++stop_calls;
    if (__atomic_load_n(&hold_stop,__ATOMIC_ACQUIRE)) {
        __atomic_store_n(&hold_stop,2,__ATOMIC_RELEASE);
        while (__atomic_load_n(&hold_stop,__ATOMIC_ACQUIRE)) usleep(1000);
    }
    if (stop_error) return stop_error;
    state=5; return 0;
}
static int hd_videoout_close(int handle) {
    assert(!attached && !enabled && !fb_allocated);
    if (handle==102) assert(state==4 || state==5);
    else assert(handle==101 && (state==2 || state==3));
    if (close_error==handle) return -8;
    if (handle==102) queue_configured=0;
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
    unsigned source=output_mipi_ticket() & MIPI_SOURCE_MASK;
    assert(enabled==(!source && palette && !pattern_active) && (!enabled || attached));
    if (source) {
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
            uint8_t expected = enabled ? src[index] : plane ? 128 : (x&1) ? src[index] : 0;
            assert(surface[row*1280+x]==expected);
        }
    }
    ++push_calls;
    frame->blk=0; /* simulate a driver which writes the input descriptor */
    return push_error;
}
#include "Pipeline/Output/DSI/dsi_output.c"

/* The route-stall clock is simulated in output_route.c. The independent
 * CPLD timer uses a real pthread and must fire even if frames stop arriving. */
#undef clock_gettime
static int reset_fd, fail_open;
static _Atomic int reset_level, high_count, fail_high;
static uint64_t high_at;

static uint64_t monotonic_us(void) {
    struct timespec now;
    assert(!clock_gettime(CLOCK_MONOTONIC,&now));
    return (uint64_t)now.tv_sec*1000000 + now.tv_nsec/1000;
}
int gpio_open_output(unsigned line,int initial) {
    assert(line==163 && initial==0 && !reset_fd);
    if (fail_open) return -1;
    reset_level=0;
    return reset_fd=71;
}
int gpio_set_value(int fd,int value) {
    assert(fd==71 && reset_fd==fd);
    if (value) {
        assert(!reset_level);
        if (fail_high) return -1;
        high_at=monotonic_us();
        ++high_count;
    }
    reset_level=value;
    return 0;
}
void gpio_close(int fd) {
    assert(fd==71 && fd==reset_fd && !reset_level);
    reset_fd=0;
}

static OUTPUT_ERROR switch_error;
static int set_route(int route, int source) {
    return output_route_set(route, source, &switch_error);
}
static int normal_route(int route) { return set_route(route,0); }

static int push_video(HD_VIDEO_FRAME *frame) {
    return output_route_push_dsi(frame,output_mipi_ticket(),0);
}
static void set_range(int flag) {
    FILE *file=fopen(MIPI_FULL_RANGE_PATH,"w");
    assert(file && fputc(flag,file)==flag && !fclose(file));
}
static void check_video_mask(HD_VIDEO_FRAME *frame) {
    palette=PSEUDO_TYPE_RAINBOW;
    /* Both video and RAW require a confirmed full-range output. */
    assert(!remove(MIPI_FULL_RANGE_PATH));
    assert(normal_route(2)<0 && !strcmp(switch_error.code,"MIPI_FULL_RANGE_REQUIRED"));
    assert(!state && !enabled && !fb_allocated && !output_mipi_ticket());
    set_range('N');
    assert(set_route(2,5)<0 && !strcmp(switch_error.code,"MIPI_FULL_RANGE_REQUIRED"));
    assert(!state && !queue.running && !output_mipi_ticket() && !fb_allocated);
    set_range('1');
    assert(!set_route(2,5) && output_route_status().mipi_source==5 && !enabled);
    unsigned opens=init_calls, stops=stop_calls, ticket=output_mipi_ticket();
    osd_error=OSD_INIT;
    assert(normal_route(1)==-32 && !strcmp(switch_error.code,"MIPI_OSD_INIT_FAILED"));
    assert(output_route_get()==2 && output_route_status().mipi_source==5 && !attached);
    osd_error=OSD_VERIFY;
    assert(normal_route(1)<0 && !enabled && attached && output_mipi_ticket()==ticket);
    osd_error=0;
    assert(!normal_route(1) && enabled && !queue.running && push_video(frame));
    assert(opens==init_calls && stops==stop_calls);
    assert(!output_route_stop());
    static const char *errors[]={NULL, "MIPI_OSD_FORMAT_FAILED", "MIPI_OSD_SIZE_FAILED",
        "MIPI_OSD_ALPHA_FAILED", "MIPI_OSD_READ_FAILED", "MIPI_OSD_LAYOUT_MISMATCH",
        "MIPI_OSD_ALLOC_FAILED", "MIPI_OSD_ALLOC_FAILED", "MIPI_OSD_INIT_FAILED", "MIPI_OSD_FLUSH_FAILED",
        "MIPI_OSD_ENABLE_FAILED", "MIPI_OSD_ENABLE_FAILED"};
    for (osd_error=OSD_FMT;osd_error<=OSD_VERIFY;osd_error++) {
        assert(normal_route(2)<0 && !strcmp(switch_error.code,errors[osd_error]));
        assert(!state && !output_mipi_ticket() && !push_video(frame));
        assert(!fb_allocated && !attached && !enabled);
    }
    for (int fail=OSD_DISABLE;fail<=OSD_FREE;fail++) {
        osd_error=0;
        assert(!normal_route(2) && enabled);
        osd_error=fail;
        assert(normal_route(0)<0 && !strcmp(switch_error.code,"DSI_STOP_RESTORE_FAILED"));
        assert(!output_mipi_ticket() && fb_allocated && !push_video(frame));
        assert(attached==(fail!=OSD_FREE) && enabled==(fail==OSD_DISABLE));
        osd_error=0;
        assert(!set_route(2,1) && output_route_status().mipi_source==1 && !enabled && !fb_allocated);
        assert(!output_route_stop());
    }
    palette=PSEUDO_TYPE_NORMAL;
    puts("PASS: 614400 ARGB4444 entries, setup faults, old panel rejection, RAW rollback and safe detach retry");
}
typedef uint8_t UINT8;
/* Insert the firmware's pattern generator. */
static void check_video(HD_VIDEO_FRAME *frame) {
    bad_caps=2;
    assert(normal_route(1)==-24 && !state && !strcmp(switch_error.code,"MIPI_CAPS_FAILED"));
    bad_caps=1;
    assert(normal_route(1)<0 && !state && !strcmp(switch_error.code,"MIPI_OUTPUT_SIZE_MISMATCH"));
    assert(switch_error.width==640 && switch_error.height==480);
    bad_input=1;
    assert(normal_route(1)<0 && !state && !strcmp(switch_error.code,"MIPI_INPUT_SIZE_MISMATCH"));
    reject_queue=1;
    assert(normal_route(2)==-72 && !state && !strcmp(switch_error.code,"MIPI_QUEUE_SET_FAILED"));
    reject_queue=0;
    assert(!normal_route(2) && !enabled && !fb_allocated && !queue.running);
    unsigned opens=init_calls, ticket=output_mipi_ticket(), masks=mask_flushes;
    assert(!normal_route(2) && ticket==output_mipi_ticket());
    assert(!output_route_push_raw(frame,ticket));
    HD_VIDEO_FRAME saved=*frame;
    frame->loff[0]=frame->loff[1]=640;
    frame->phy_addr[0]=4096;
    frame->phy_addr[1]=4096+640*480;
    pattern_active=1;
    palette=PSEUDO_TYPE_HOT_IRON; /* Patterns always bypass the camera palette. */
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
            /* No overlay is used to synthesize black in the receiver fixture. */
            assert(!enabled && !fb_allocated);
            FILE *rgb=fopen("pattern5.rgb","wb");
            assert(rgb);
            for (unsigned y=0;y<480;y++) {
                uint8_t line[1280*3];
                for (unsigned x=0;x<1280;x++) {
                    unsigned i=y*1280+x;
                    assert(surface[i]==((x&1) ? (uint8_t)(x/2) : 0));
                    memset(line+x*3,surface[i],3);
                }
                assert(fwrite(line,1,sizeof(line),rgb)==sizeof(line));
            }
            assert(!fclose(rgb));
        }
    }
    *frame=saved;
    palette=PSEUDO_TYPE_NORMAL;
    pattern_active=0;
    output_route_video_changed();
    unsigned flushes=video_flushes, maps=input_maps;
    assert(push_video(frame));
    image[16]^=0xff;
    assert(push_video(frame));
    assert(video_flushes==flushes+2 && input_maps==maps+2 && init_calls==opens && mask_flushes==masks);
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

static void check_palette_switches(HD_VIDEO_FRAME *frame) {
    HD_VIDEO_FRAME saved=*frame;
    frame->loff[0]=frame->loff[1]=640;
    frame->phy_addr[0]=4096;
    frame->phy_addr[1]=4096+640*480;
    HD_VIDEO_FRAME input;
    memcpy(&input,frame,sizeof(input));
    static uint8_t source[sizeof(image)];
    for (unsigned i=0;i<sizeof(image);++i) image[i]=(uint8_t)(i*71U+i/137U);
    memcpy(source,image,sizeof(image));
    osd_error=OSD_INIT;
    assert(!normal_route(2) && push_video(frame) && !enabled && !fb_allocated);
    unsigned opens=init_calls, masks=mask_flushes, ticket=output_mipi_ticket();
    palette=PSEUDO_TYPE_REVERSE;
    assert(!push_video(frame) && !enabled && !fb_allocated);
    osd_error=0;
    push_error=HD_ERR_OVERRUN;
    assert(!push_video(frame) && attached && !enabled); /* Keep the old gray scanout. */
    push_error=0;
    for (int mode=1;mode<=3;mode++) {
        palette=mode;
        assert(push_video(frame) && enabled);
    }
    assert(mask_flushes==masks+1);
    palette=PSEUDO_TYPE_NORMAL;
    sync_error=-29;
    assert(!push_video(frame) && enabled);
    sync_error=0;
    osd_error=OSD_DISABLE;
    assert(!push_video(frame) && enabled);
    osd_error=0;
    push_error=HD_ERR_OVERRUN;
    assert(!push_video(frame) && enabled); /* Keep the old palette scanout. */
    push_error=0;
    assert(push_video(frame) && !enabled && attached);
    assert(!memcmp(image,source,sizeof(image)) && !memcmp(frame,&input,sizeof(input)));
    assert(output_mipi_ticket()==ticket && init_calls==opens && mask_flushes==masks+1);
    assert(!output_route_stop() && !attached && !fb_allocated);

    /* A pattern selected before enabling MIPI must not require FB0 even
     * when the last live camera frame used a palette. */
    palette=PSEUDO_TYPE_HOT_IRON;
    pattern_active=1;
    osd_error=OSD_INIT;
    assert(!normal_route(1) && !fb_allocated);
    assert(output_route_push_dsi(frame,output_mipi_ticket(),5) && !enabled && !fb_allocated);
    osd_error=0;
    pattern_active=0;
    output_route_video_changed();
    assert(push_video(frame) && enabled && mask_flushes==masks+2);
    assert(!output_route_stop() && !fb_allocated);
    palette=PSEUDO_TYPE_NORMAL;
    *frame=saved;
    puts("PASS: gray without FB0, palette hot switches, failed push rollback and pattern-only startup");
}

static void fill_raw(uint8_t *dst) {
    uint16_t *pixels=(uint16_t *)dst;
    for (unsigned i=0;i<640*480;i++)
        pixels[i]=(uint16_t)(0x1234U + i*197U);
}

static void expect_release(uint64_t first, int count) {
    while (!reset_level && monotonic_us()-first<1000000) usleep(1000);
    assert(reset_level==1 && high_count==count);
    /* Allow for host clock granularity. */
    assert(high_at>=first+98000 && high_at<first+1000000);
    printf("CPLD host release %llu us after frame submission started\n",
           (unsigned long long)(high_at-first));
}

static void reset_command(const char *request, const char *mode, int high, int pending) {
    CPLD_STATUS s;
    assert(!cpld_control(request,&s));
    assert(!strcmp(s.mode,mode) && !strcmp(s.level,high ? "HIGH" : "LOW"));
    assert(s.delay_ms==100 && s.pending==pending && reset_level==high);
}

static void check_manual_reset(HD_VIDEO_FRAME *frame) {
    int count=high_count;
    /* Hold reset during the first submission, including across RAW changes. */
    reset_command("LOW","LOW",0,0);
    assert(!normal_route(2) && push_video(frame) && !set_route(1,3));
    usleep(130000);
    reset_command(NULL,"LOW",0,0);
    assert(high_count==count);
    reset_command("AUTO","AUTO",1,0); /* Deadline already passed. */
    assert(high_count==++count);
    reset_command("HIGH","HIGH",1,0);
    output_route_request_stop();
    assert(!output_route_stop() && !normal_route(0));
    reset_command(NULL,"HIGH",1,0);
    assert(!normal_route(1) && push_video(frame));
    usleep(130000);
    reset_command(NULL,"HIGH",1,0);
    reset_command("AUTO","AUTO",1,0);
    assert(high_count==count); /* No low pulse or redundant High. */
    assert(!output_route_stop() && !reset_level);

    /* Manual commands cancel a pending Auto edge, even at the same level. */
    assert(!normal_route(2) && push_video(frame));
    reset_command(NULL,"AUTO",0,1);
    reset_command("LOW","LOW",0,0);
    assert(push_video(frame) && !normal_route(1));
    usleep(130000);
    assert(!reset_level && high_count==count);
    assert(!normal_route(0) && !normal_route(2) && push_video(frame));
    reset_command(NULL,"LOW",0,0);
    reset_command("AUTO","AUTO",0,1);
    reset_command("HIGH","HIGH",1,0);
    assert(high_count==++count);
    usleep(130000);
    assert(!output_route_stop() && reset_level && high_count==count);
    reset_command("AUTO","AUTO",0,0); /* No active session. */

    /* A rejected manual write must leave the original timer running. */
    assert(!normal_route(2));
    uint64_t first=monotonic_us();
    assert(push_video(frame));
    CPLD_STATUS status;
    fail_high=1;
    assert(!strcmp(cpld_control("HIGH",&status),"CPLD_GPIO_FAILED"));
    fail_high=0;
    assert(status.pending && !strcmp(status.mode,"AUTO"));
    expect_release(first,++count);
    assert(!output_route_stop());
    puts("PASS: manual GPIO overrides persist across DSI sessions and AUTO uses the original deadline");
}

static void check_cpld(HD_VIDEO_FRAME *frame) {
    int count=high_count;
    assert(!reset_level && !normal_route(2));
    push_error=HD_ERR_OVERRUN;
    assert(!push_video(frame));
    push_error=-11;
    assert(!push_video(frame));
    push_error=0;
    usleep(130000);
    assert(!reset_level && high_count==count);

    uint64_t first=monotonic_us();
    assert(push_video(frame) && !reset_level);
    assert(push_video(frame) && !reset_level);
    assert(!normal_route(1) && !set_route(2,3));
    /* Switching to RAW before the timeout must not cancel the video timer. */
    expect_release(first,++count);
    assert(!set_route(1,5) && !normal_route(2));
    output_route_video_changed();
    assert(push_video(frame) && reset_level==1 && high_count==count);
    assert(!normal_route(0) && !reset_level && reset_fd==71);

    /* Stop during the delay. A stale timer must not release a new session. */
    assert(!normal_route(1) && push_video(frame) && !reset_level);
    assert(!normal_route(0) && !set_route(2,3));
    usleep(130000);
    assert(!reset_level && high_count==count);
    HD_VIDEO_FRAME cap={.count=0x123456789ULL,.timestamp=25383333};
    uint8_t *dst;
    while (!(dst=mipi_raw_reserve(output_mipi_ticket(),&cap))) usleep(1000);
    fill_raw(dst);
    first=monotonic_us();
    mipi_raw_finish(0);
    expect_release(first,++count);
    assert(!output_route_stop() && !reset_level);

    /* A Liveview Stop may spend longer than the delay draining USB. */
    assert(!normal_route(2) && push_video(frame));
    unsigned stale=output_mipi_ticket();
    output_route_request_stop();
    assert(!output_mipi_ticket() && !output_route_push_dsi(frame,stale,0));
    usleep(130000);
    assert(!reset_level && high_count==count);
    assert(!output_route_stop());

    /* An asynchronous GPIO failure uses the normal DSI hard-error fallback. */
    fail_high=1;
    assert(!normal_route(2) && push_video(frame));
    first=monotonic_us();
    while (!cpld_reset_failed() && monotonic_us()-first<1000000) usleep(1000);
    assert(cpld_reset_failed());
    for (int i=0;i<30;i++) assert(!push_video(frame));
    assert(!output_route_get() && !reset_level && !state && high_count==count);
    fail_high=0;
    assert(!normal_route(2) && push_video(frame) && !output_route_stop());
    cpld_deinit();
    usleep(120000);
    assert(!reset_fd && high_count==count);
    puts("PASS: L_GPIO(3) first accepted video/RAW + 100 ms, hot switching, cancellation and faults");
}

static void check_raw(HD_VIDEO_FRAME *frame) {
    palette=PSEUDO_TYPE_RAINBOW;
    assert(!normal_route(2));
    unsigned opens=init_calls;
    assert(!remove(MIPI_FULL_RANGE_PATH));
    assert(set_route(2,5)<0 && state==6 && output_route_get()==2);
    assert(!strcmp(switch_error.code,"MIPI_FULL_RANGE_REQUIRED") && init_calls==opens);
    assert(push_video(frame) && !output_route_status().error);
    assert(!strcmp(switch_error.code,"MIPI_FULL_RANGE_REQUIRED") && !output_route_status().mipi_source);
    set_range('?');
    assert(set_route(2,1)<0 && !strcmp(switch_error.code,"MIPI_FULL_RANGE_REQUIRED"));
    assert(init_calls==opens && push_video(frame));
    set_range('Y');
    unsigned stops=stop_calls, masks=mask_flushes, old_ticket=output_mipi_ticket();
    osd_error=OSD_DISABLE;
    assert(set_route(2,5)==-40 && !strcmp(switch_error.code,"MIPI_OSD_DISABLE_FAILED"));
    assert(enabled && attached && !queue.running && output_mipi_ticket()==old_ticket);
    osd_error=0;
    assert(push_video(frame));
    unmap_fail=1;
    assert(set_route(2,5)==-9 && !strcmp(switch_error.code,"MIPI_VIDEO_RELEASE_FAILED"));
    assert(enabled && output_mipi_ticket()==old_ticket && !queue.running && push_video(frame));
    assert(!set_route(2,5) && output_route_status().mipi_source==5 && !switch_error.code);
    assert(!enabled && attached && queue.running && !allocated && !mapped);
    assert(!output_route_push_dsi(frame,old_ticket,0));
    osd_error=OSD_ENABLE;
    assert(normal_route(2)==-39 && !strcmp(switch_error.code,"MIPI_OSD_ENABLE_FAILED"));
    assert(!enabled && queue.running && output_route_status().mipi_source==5);
    osd_error=0;
    const unsigned raw_opens=init_calls;
    for (unsigned source=1;source<=5;source++) {
        assert(!set_route(2,source) && output_route_status().mipi_source==source);
        assert(init_calls==raw_opens && !enabled && attached);
    }
    assert(!set_route(2,3) && !enabled && !push_video(frame));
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
    assert(!normal_route(2) && enabled && !allocated && !mapped && output_mipi_ticket() && !(output_mipi_ticket() & MIPI_SOURCE_MASK));
    assert(output_route_status().submitted==before+1 && push_video(frame));
    for (unsigned id=1;id<=10;id++) {
        unsigned stage=(id-1)%5+1;
        assert(!set_route(id%2 ? 2 : 1,stage) && !enabled && attached && !allocated);
        hold_until_switch=output_mipi_ticket();
        while (!(dst=mipi_raw_reserve(hold_until_switch,&cap))) usleep(1000);
        fill_raw(dst);
        mipi_raw_finish(0);
        while (__atomic_load_n(&pack_stall,__ATOMIC_ACQUIRE)!=2) usleep(1000);
        unsigned submitted=output_route_status().submitted;
        pattern_active=1; /* Leaving RAW directly for a pattern must not enable FB0. */
        assert(!normal_route(2) && !enabled && !queue.running && !allocated);
        hold_until_switch=0;
        __atomic_store_n(&pack_stall,0,__ATOMIC_RELEASE);
        assert(output_route_status().submitted==submitted);
        output_route_video_changed();
        assert(output_route_push_dsi(frame,output_mipi_ticket(),id));
        pattern_active=0;
        output_route_video_changed();
        assert(push_video(frame));
    }
    assert(init_calls==opens && stop_calls==stops && mask_flushes==masks);
    assert(!output_route_stop() && !state);
    palette=PSEUDO_TYPE_NORMAL;
    puts("PASS: hot video/RAW switching without stopping LCD0 or reallocating FB0, rollback and stale frame rejection");
}

static void check_recovery(HD_VIDEO_FRAME *frame)
{
    assert(!normal_route(2) && push_video(frame));
    unmap_fail=1;
    assert(normal_route(0)==-9 && !strcmp(switch_error.code,"DSI_STOP_FAILED"));
    int count=high_count;
    uint64_t first=monotonic_us();
    assert(output_route_get()==2 && push_video(frame));
    expect_release(first,++count);
    unsigned opens=init_calls;
    unsigned ticket=output_mipi_ticket();
    push_error=HD_ERR_OVERRUN;
    assert(!push_video(frame));
    mock_ms+=3000; /* Capture was paused. Do not restart on the next drop. */
    for (int i=0;i<4;++i) {
        assert(!push_video(frame));
        mock_ms+=500;
        assert(output_mipi_ticket()==ticket && !output_route_status().restarts);
    }
    __atomic_store_n(&hold_stop,1,__ATOMIC_RELEASE);
    assert(!push_video(frame));
    while (__atomic_load_n(&hold_stop,__ATOMIC_ACQUIRE)!=2) usleep(1000);
    /* A slow HDAL stop cannot block the normal UVC producer. */
    assert(!reset_level);
    assert(output_route_targets(output_route_get(),1).uvc && !push_video(frame));
    __atomic_store_n(&hold_stop,0,__ATOMIC_RELEASE);
    while (!output_route_status().restarts) usleep(1000);
    assert(init_calls==opens+1 && output_route_get()==2 && output_mipi_ticket()!=ticket);
    push_error=0;
    assert(!output_route_push_dsi(frame,ticket,0) && !reset_level);
    first=monotonic_us();
    assert(push_video(frame) && !output_route_status().error);
    expect_release(first,++count);
    assert(!output_route_stop() && !output_route_status().restarts);
    /* A failure before the HDAL push is a hard failure even for -55. */
    assert(!set_route(2,3));
    output_route_raw_failed(output_mipi_ticket(),HD_ERR_OVERRUN);
    assert(output_route_status().dropped==1 && !output_route_status().overruns);
    assert(!output_route_stop());
    assert(!normal_route(2));
    push_error=HD_ERR_OVERRUN;
    fail_at=1;
    for (int i=0;i<5;++i) {
        mock_ms+=500;
        assert(!push_video(frame));
    }
    while (output_route_get()) usleep(1000);
    assert(output_route_status().error==-11 && !state);
    fail_at=push_error=0;
    assert(!normal_route(2) && push_video(frame));
    assert(!output_route_stop());
    puts("PASS: transient release rollback, sustained LCD0 stalls and failed recovery");
}

static void check_raw_recovery(int stop_fails)
{
    assert(!set_route(2,3));
    unsigned ticket=output_mipi_ticket();
    HD_VIDEO_FRAME cap={.count=0x123456789ULL,.timestamp=25383333};
    push_error=HD_ERR_OVERRUN;
    stop_error=stop_fails ? -7 : 0;
    for (unsigned i=0; i<5; ++i) {
        mock_ms+=500;
        unsigned previous=__atomic_load_n(&raw_push_calls,__ATOMIC_ACQUIRE);
        uint8_t *dst;
        while (!(dst=mipi_raw_reserve(ticket,&cap))) usleep(1000);
        fill_raw(dst);
        mipi_raw_finish(0);
        while (__atomic_load_n(&raw_push_calls,__ATOMIC_ACQUIRE)==previous) usleep(1000);
        assert(output_route_status().dropped==i+1);
    }
    while (ticket==output_mipi_ticket()) usleep(1000);
    OUTPUT_ROUTE_STATUS status=output_route_status();
    assert(status.overruns==5);
    push_error=stop_error=0;
    if (stop_fails) {
        assert(!status.route && status.error==-7 && !queue.running && !queue.jobs);
        assert(!set_route(2,3));
    } else {
        assert(status.route==2 && status.mipi_source==3 && status.restarts==1);
    }
    unsigned previous=__atomic_load_n(&raw_push_calls,__ATOMIC_ACQUIRE);
    uint8_t *dst;
    while (!(dst=mipi_raw_reserve(output_mipi_ticket(),&cap))) usleep(1000);
    fill_raw(dst);
    mipi_raw_finish(0);
    while (__atomic_load_n(&raw_push_calls,__ATOMIC_ACQUIRE)==previous) usleep(1000);
    assert(output_route_status().submitted==1 && !output_route_status().error && !output_route_stop());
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
    if (mode==FAIL_PUSH) {
        assert(out.route==1 && out.mipi_source==3 && out.error==HD_ERR_OVERRUN);
        assert(out.overruns==30 && out.dropped==30 && !out.submitted && output_mipi_ticket()==ticket);
        fail_raw=push_error=0;
        unsigned previous=__atomic_load_n(&raw_push_calls,__ATOMIC_ACQUIRE);
        uint8_t *dst;
        while (!(dst=mipi_raw_reserve(ticket,&cap))) usleep(1000);
        fill_raw(dst);
        mipi_raw_finish(0);
        while (__atomic_load_n(&raw_push_calls,__ATOMIC_ACQUIRE)==previous) usleep(1000);
        out=output_route_status();
        assert(out.route==1 && out.submitted==1 && !out.error && out.overruns==30);
        assert(!output_route_stop() && !output_route_status().overruns);
        return;
    }
    assert(!out.route && !out.mipi_source && out.dropped==30 && !out.submitted);
    assert(out.error==(mode==FAIL_FLUSH ? -41 : HD_ERR_NG));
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
    fail_open=1;
    assert(cpld_init()<0 && normal_route(2)<0 && !strcmp(switch_error.code,"CPLD_RESET_FAILED"));
    assert(!init_calls && !output_route_get());
    fail_open=0;
    assert(!cpld_init() && reset_fd==71 && !reset_level);
    assert(!normal_route(0) && !push_video(&frame) && !init_calls);
    assert(normal_route(-1)<0 && normal_route(3)<0 && !init_calls);
    set_range('Y');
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
    push_error=HD_ERR_OVERRUN;
    for (int i=0; i<60; ++i) {
        if(i==29) output_route_video_changed();
        assert(!output_route_push_dsi(&frame,output_mipi_ticket(),4) && output_route_get()==1);
    }
    assert(output_route_status().overruns==89 && output_route_status().error==HD_ERR_OVERRUN);
    push_error=0;
    assert(push_video(&frame) && !output_route_status().error);
    push_error=-11;
    for (int i=0; i<30; ++i) assert(!push_video(&frame));
    assert(!output_route_get() && !state && output_route_status().error==-11);
    assert(output_route_status().submitted==2 && output_route_status().dropped==119);
    push_error=0;
    assert(!normal_route(2) && push_video(&frame));
    assert(!normal_route(0) && !state && !push_video(&frame));
    assert(!output_route_stop() && !output_route_stop());
    check_video_mask(&frame);
    check_video(&frame);
    check_palette_switches(&frame);
    check_raw(&frame);
    check_recovery(&frame);
    check_raw_recovery(0);
    check_raw_recovery(1);
    for (int mode=FAIL_VB;mode<=FAIL_PUSH;mode++) check_raw_failure(mode);
    check_manual_reset(&frame);
    check_cpld(&frame);
    puts("PASS: video and RAW recover on next push after queue overruns, hard failures retire the worker");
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
        (tmp / "vendor_videoout.h").write_text(VENDOR, encoding="utf-8")
        unit, exe = tmp / "dsi.c", tmp / "dsi.exe"
        pattern = (ROOT / "Pipeline/Processing/test_pattern.c").read_text(encoding="utf-8")
        dimensions = pattern[pattern.index("enum {"):pattern.index("typedef struct")]
        generator = pattern[pattern.index("static UINT8 pattern_luma"):pattern.index("static HD_RESULT prepare_buffer")]
        unit.write_text(CASES.replace("/* Insert the firmware's pattern generator. */", dimensions + generator),
                        encoding="utf-8")
        subprocess.run([compiler, "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-I", str(tmp), "-I", str(ROOT), str(unit),
                        str(ROOT / "Device/CPLD/cpld.c"),
                        str(ROOT / "Pipeline/Output/output_route.c"),
                        "-pthread", "-o", str(exe)],
                       env=env, check=True)
        subprocess.run([str(exe)], cwd=tmp, env=env, check=True, timeout=10)
        checker = ROOT / "tests/integration/check_mipi_video.py"
        capture = tmp / "pattern5.rgb"
        command = [sys.executable, "-B", str(checker), str(capture)]
        subprocess.run([*command, "--pattern5"], check=True, timeout=10)
        with capture.open("r+b") as stream:
            stream.seek(-5, os.SEEK_END)
            stream.write(b"\x01")
        result = subprocess.run(command, capture_output=True, text=True, timeout=10)
        assert result.returncode == 1 and "row 480, pixel 1279" in result.stderr


if __name__ == "__main__":
    main()
