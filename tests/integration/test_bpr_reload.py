"""Run CPU repair on VCAP and the final live correction plane with simulated ISP and DMA."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

from test_raw_capture_pipeline import PREFIX, ROOT, section

# Exercise lane ordering and edge handling in the NEON branch on non-ARM hosts.
NEON_HEADER = r"""
typedef struct { uint32_t lane[4]; } uint32x4_t;
static uint32x4_t vld1q_u32(const uint32_t *p) {
    uint32x4_t v;
    memcpy(v.lane,p,sizeof(v.lane));
    return v;
}
static void vst1q_u32(uint32_t *p, uint32x4_t v) { memcpy(p,v.lane,sizeof(v.lane)); }
#define LANES(fn,op) static uint32x4_t fn(uint32x4_t a, uint32x4_t b) { \
    for (unsigned i=0;i<4;++i) { \
        uint32_t x=a.lane[i], y=b.lane[i]; \
        a.lane[i]=(op); \
    } \
    return a; \
}
LANES(vminq_u32,x<y ? x : y)
LANES(vmaxq_u32,x>y ? x : y)
LANES(vaddq_u32,x+y)
LANES(vabdq_u32,x>y ? x-y : y-x)
#undef LANES
"""

NEON_CHECK = r"""
#include <assert.h>
#include "Correction/BPR/bpr_cpu.c"
#ifndef BPR_NEON
#error Expected the NEON residual loop
#endif
int main(void)
{
    uint32_t rows[3][BPR_RAW_WIDTH], result[BPR_RAW_WIDTH+2], seed=1;
    for (unsigned frames=4;frames<=32;frames*=8) {
        const uint32_t max_sum=frames*65535U;
        for (unsigned k=0;k<64;++k) {
            for (unsigned y=0;y<3;++y)
                for (unsigned x=0;x<BPR_RAW_WIDTH;++x) {
                    seed=1664525U*seed+1013904223U;
                    rows[y][x]=k%2 ? (seed>>31)*max_sum : seed%(max_sum+1);
                }
            const uint32_t *prev=rows[k%3==0 ? 2 : 0];
            const uint32_t *next=rows[k%3==1 ? 0 : 2];
            memset(result,0xff,sizeof(result));
            shutter_residual_row(prev,rows[1],next,result+1);
            assert(result[0]==UINT32_MAX && result[BPR_RAW_WIDTH+1]==UINT32_MAX);
            for (unsigned x=0;x<BPR_RAW_WIDTH;++x)
                assert(result[x+1]==shutter_residual(prev,rows[1],next,x));
        }
    }
    puts("PASS: emulated NEON matches scalar BPR for 4/32 frames, ties, edges and tail");
    return 0;
}
"""

ISP = r"""
#include "Correction/BPR/bpr_table.h"
#include "Control/Menu/menu.h"
static int locked, capture_busy, upload_busy;
static struct { int running; } g_liveview;
static unsigned g_correction_calibration_generation, g_weighted_history_generation;
static pthread_mutex_t g_shutter_calibration_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t g_manual_calibration_lock = PTHREAD_MUTEX_INITIALIZER;

static struct { pthread_mutex_t lock; } g_snapshot_writer = {PTHREAD_MUTEX_INITIALIZER};
static struct { int bpr_capture; } g_raw_recording;
static void liveview_control_lock(void) { assert(!locked); locked=1; }
static void liveview_control_unlock(void) { assert(locked); locked=0; }
static int liveview_remote_capture_busy(void) { assert(locked); return capture_busy; }
int virtual_com_upload_busy(void) { assert(locked); return upload_busy; }
static int nuc_reload_table(void) { assert(0); return -1; }
#define IQT_ITEM_DPC_PARAM 37
typedef struct {
    unsigned id;
    struct { int enable; unsigned table[4096]; } dpc;
} IQT_DPC_PARAM;
static const unsigned g_thermal_pipeline_id = 2;
static int isp, writes, fail_get, fail_set, ignore_set;
static int vendor_isp_get_iq(int item, IQT_DPC_PARAM *p)
{
    assert(item == IQT_ITEM_DPC_PARAM && p->id == 2);
    p->dpc.enable = isp;
    return fail_get ? -1 : 0;
}
static int vendor_isp_set_iq(int item, IQT_DPC_PARAM *p)
{
    assert(item == IQT_ITEM_DPC_PARAM && p->id == 2 && !p->dpc.enable);
    ++writes;
    if (!ignore_set) isp = 0;
    return fail_set ? -1 : 0;
}
"""

MAIN = r"""
static void save(const void *table, size_t size)
{
    FILE *fp = fopen(BPR_DPC_PATH, "wb");
    assert(fp && fwrite(table,1,size,fp)==size && !fclose(fp));
}

static uint16_t table[BPR_DPC_TABLE_BYTES/2+1] = {
    0x8000,0,1, 0x8001,0,1, 0x8005,5,6, 0x8073,180, 0x81df,639, 0xffff
};
static uint16_t image[480][644];
static uint16_t packed[480][640];
static uint16_t planes[4][480][640]; /* VCAP, TDC, NUC (Q3), FFC */
#include "Pipeline/Output/output_types.h"
static unsigned tap, taps, tapped_pixel;
static uintptr_t tapped_pa;
static int raw_only, simulated, skip_preview, measured;
static unsigned points_ticket;
static void raw_points_service(unsigned ticket, VIDEO_LIVEVIEW *stream, const HD_VIDEO_FRAME *frame, int patched)
{
    assert(ticket && patched && stream->corrected_q3);
    assert(frame->phy_addr[0]==(UINTPTR)planes[3]);
    assert(((const uint16_t *)frame->phy_addr[0])[115*640+180]!=0);
    ++measured;
}
static void mipi_copy_stage(VIDEO_LIVEVIEW *stream, unsigned ticket, const HD_VIDEO_FRAME *cap,
                            const HD_VIDEO_FRAME *frame) {
    assert(stream && cap->phy_addr[0]==(UINTPTR)planes[0] && ticket==tap);
    ++taps; tapped_pa=frame->phy_addr[0];
    tapped_pixel=((const uint16_t *)tapped_pa)[115*640+180];
}
static int stages, forwarded, ready, fault_stops, expected_repair;
enum { TDC = 1, NUC = 2, FFC = 4 };
typedef struct { int table_ready, has_b_plus; } FFC_FRAME_STATE;
#define tdc_is_active() !!(stages & TDC)
#define nuc_is_enabled() !!(stages & NUC)
#define ffc_is_enabled() !!(stages & FFC)
#define nuc_correction_generation() 1U
#define tdc_correction_generation() 1U
#define ffc_set_shading_input_mode(...) ((FFC_FRAME_STATE){0})
#define ffc_prepare_live_frame(n,t,ng,tg,epoch) ((FFC_FRAME_STATE){ready && (ng) && (tg),0})
#define nuc_has_negative_offset() 0
#define tdc_apply(in,out,...) simulate_stage(in,out,TDC,1)
#define nuc_apply(in,out,...) simulate_stage(in,out,NUC,2)
#define ffc_apply(in,out,...) simulate_stage(in,out,FFC,3)
#define nuc_set_enabled(enable) ((void)(enable))
/* Live BPR switches */
static HD_RESULT simulate_stage(HD_VIDEO_FRAME *in, HD_VIDEO_FRAME *out, int bit, int index)
{
    ++simulated;
    *out=*in;
    /* The uncorrected defect must reach every enabled stage. */
    assert(((uint16_t *)in->phy_addr[0])[115*640+180]==0);
    if (!(bit & forwarded)) out->blk=out->phy_addr[0]=(UINTPTR)planes[index];
    return HD_OK;
}
static void liveview_request_fault_stop(VIDEO_LIVEVIEW *stream, int shutter)
{
    assert(stream && !shutter);
    ++fault_stops;
}
static void liveview_service_raw_copy(VIDEO_LIVEVIEW *stream, HD_VIDEO_FRAME *frame, int repair)
{
    assert(stream && frame->phy_addr[0]==(UINTPTR)planes[0] && repair==expected_repair);
}
static int run_live(VIDEO_LIVEVIEW *p_stream0, int bpr_bypassed, int manual_calibration)
{
    HD_VIDEO_FRAME vcap_video_frame={.dim={640,480},.loff={1280},
        .blk=(UINTPTR)planes[0],.phy_addr={(UINTPTR)planes[0]}};
    HD_VIDEO_FRAME tdc_video_frame, nuc_video_frame, ffc_video_frame;
    HD_VIDEO_FRAME *current_frame=&vcap_video_frame, *snapshot_final_frame;
    HD_RESULT ret;
    const unsigned ticket = (manual_calibration || bpr_bypassed) ? 0 : tap;
    const int calibration = manual_calibration || bpr_bypassed;
    /* Live correction code */
    (void)deferred_minus_pa;
    assert(repair_original==(expected_repair && snapshot_final_frame!=&vcap_video_frame));
    assert(p_stream0->corrected_q3==(!manual_calibration && !!(stages&NUC)));
    for (int i=0;i<4;++i)
        if (snapshot_final_frame->phy_addr[0]==(UINTPTR)planes[i]) return i;
    assert(!"unexpected preview plane");
raw_delivered:
    assert((raw_only || (points_ticket && skip_preview)) && tap && taps == 1);
    return 4;
release_vcap_frame:
    return -1;
}

static void check_live(VIDEO_LIVEVIEW *stream, int enabled, int pass, int table_ready,
                       int bypass, int manual, int expected)
{
    stages=enabled; forwarded=pass; ready=table_ready;
    expected_repair=!bypass && bpr_cpu_active();
    for (int i=0;i<4;++i) {
        uint16_t *row=planes[i][115];
        row[179]=1000+i*18000; row[180]=0; row[181]=row[179]+3;
    }
    int before_map=maps, before_from=from_device, before_to=to_device;
    tap = enabled % 5 + 1;
    taps = 0;
    assert(run_live(stream,bypass,manual)==expected);
    assert(taps == (unsigned)(!bypass && !manual));
    if (taps) {
        unsigned selected=0;
        if (tap>=2 && (enabled&TDC) && !(pass&TDC)) selected=1;
        if (tap>=3 && (enabled&NUC)) selected=2;
        if (tap>=4 && (enabled&FFC) && table_ready && !(pass&FFC)) selected=3;
        assert(tapped_pa==(uintptr_t)planes[selected]);
        assert(tapped_pixel==(tap==5 && expected_repair ? 1002+selected*18000 : 0));
    }
    tap=0;
    for (int i=0;i<4;++i) {
        unsigned target=i==expected && expected_repair ? 1002+i*18000 : 0;
        assert(planes[i][115][180]==target);
    }
    int fixed=expected_repair && expected!=0;
    assert(maps==before_map+(expected_repair && !expected));
    int spans=fixed && bpr_is_enabled() ? 3 : fixed;
    assert(from_device==before_from+fixed && to_device==before_to+spans);
    if (fixed) {
        /* The static fixture edits 0..5, 115 and 479. Runtime-only edits 115. */
        assert(to_device_buffer==planes[expected][bpr_is_enabled() ? 479 : 115]);
        assert(to_device_size==1280U);
        if (spans==3) {
            assert(clean_va[before_to%4]==planes[expected][0] && clean_bytes[before_to%4]==6*1280U);
            assert(clean_va[(before_to+1)%4]==planes[expected][115] && clean_bytes[(before_to+1)%4]==1280U);
        }
        RAW_CPU_READ read;
        HD_VIDEO_FRAME frame={.dim={640,480},.loff={1280},
            .blk=(UINTPTR)planes[expected],.phy_addr={(UINTPTR)planes[expected]}};
        assert(raw_cpu_open(stream,&frame,&read,RAW_CPU_AFTER_BPR)==HD_OK);
        assert(from_device==before_from+1 && read.data==planes[expected][0]);
        assert(raw_cpu_read_close(stream,&read)==HD_OK);
    }
    assert(!stream->raw_read_map_va && !fault_stops);
}

static void test_live_bpr(VIDEO_LIVEVIEW *s)
{
    RAW_INPUT_SLOT *out[]={&s->thermal_tdc_out,&s->thermal_nuc_out,&s->thermal_ffc_out};
    for (int i=0;i<3;++i) out[i]->blk=out[i]->pa=out[i]->va=(UINTPTR)planes[i+1];
    check_live(s,TDC|NUC|FFC,0,1,0,0,3);
    /* A dedicated MIPI capture stops precisely at its selected stage. */
    raw_only=1;
    for (tap=1;tap<=5;tap++) {
        taps=simulated=0;
        for (int i=0;i<4;i++) planes[i][115][180]=0;
        const int prior=to_device;
        assert(run_live(s,0,0)==4);
        assert(simulated==(tap<5?(int)tap-1:3));
        assert(taps==1 && tapped_pa==(uintptr_t)planes[simulated]);
        assert((tapped_pixel!=0)==(tap==5));
        assert((to_device>prior)==(tap==5));
    }
    raw_only=0;
    points_ticket=skip_preview=1;
    tap=LIVEVIEW_MIPI_SENSOR;
    taps=simulated=0;
    for (int i=0;i<4;++i) planes[i][115][180]=0;
    int prior_measurements=measured;
    assert(run_live(s,0,0)==4 && simulated==3 && measured==prior_measurements+1);
    assert(tapped_pa==(uintptr_t)planes[0] && !tapped_pixel);
    tap=points_ticket=skip_preview=0;
    check_live(s,TDC|NUC|FFC,0,0,0,0,2); /* FFC table not ready */
    check_live(s,TDC|NUC|FFC,FFC,1,0,0,2);
    check_live(s,NUC,0,1,0,0,2);
    check_live(s,FFC,0,1,0,0,3);
    check_live(s,TDC,0,1,0,0,1);
    check_live(s,TDC|FFC,TDC|FFC,1,0,0,0);
    check_live(s,0,0,0,0,0,0);
    check_live(s,TDC|NUC|FFC,0,1,0,1,0);
    check_live(s,TDC|NUC|FFC,0,1,1,0,3); /* BPR calibration bypass */
    static uint32_t sums[480][640];
    sums[115][180]=4000; /* Static coordinate independently found by the shutter. */
    bpr_publish_runtime(bpr_prepare_runtime(&sums[0][0],4));
    unsigned previous=g_weighted_history_generation;
    g_raw_recording.bpr_capture=1;
    assert(liveview_set_bpr_enabled(0)<0 && bpr_is_enabled());
    g_raw_recording.bpr_capture=0;
    assert(!liveview_set_bpr_enabled(0) && bpr_cpu_active());
    assert(g_weighted_history_generation==previous+1);
    check_live(s,TDC|NUC|FFC,0,1,0,0,3);
    check_live(s,NUC,0,1,0,0,2);
    check_live(s,0,0,0,0,0,0);
    check_live(s,NUC|FFC,0,1,1,0,3); /* Calibration bypass, even in dynamic-only mode. */
    sums[170][80]=4000;
    bpr_publish_runtime(bpr_prepare_runtime(&sums[0][0],4));
    HD_VIDEO_FRAME frame={.dim={640,480},.loff={1280},
        .blk=(UINTPTR)planes[3],.phy_addr={(UINTPTR)planes[3]}};
    int writes_before=to_device;
    assert(liveview_apply_bpr(s,&frame)==HD_OK);
    assert(to_device==writes_before+1 && to_device_buffer==planes[3][115]);
    assert(to_device_size==(170-115+1)*1280U);
    liveview_set_runtime_bpr_enabled(0);
    assert(!bpr_cpu_active());
    assert(liveview_apply_bpr(s,&frame)==HD_OK && to_device==writes_before+1);
    check_live(s,TDC|NUC|FFC,0,1,0,0,3);
    liveview_set_runtime_bpr_enabled(1);
    assert(!bpr_cpu_active() && !liveview_set_bpr_enabled(1));
    expected_repair=1;
    int before_map=maps, before_to=to_device;
    fail_cache_direction=HD_COMMON_MEM_DMA_FROM_DEVICE;
    assert(run_live(s,0,0)<0 && fault_stops==1 && to_device==before_to && !planes[3][115][180]);
    fail_cache_direction=HD_COMMON_MEM_DMA_TO_DEVICE;
    assert(run_live(s,0,0)<0 && fault_stops==2 && to_device==before_to+1);
    fail_cache_direction=0;
    fail_write=to_device+2;
    assert(run_live(s,0,0)<0 && fault_stops==3 && to_device==fail_write);
    fail_write=0;
    s->thermal_ffc_out.pa+=2;
    assert(run_live(s,0,0)<0 && fault_stops==4 && maps==before_map);
    s->thermal_ffc_out.pa-=2;
    s->thermal_lut_source=s->thermal_ffc_out;
    s->thermal_ffc_out=(RAW_INPUT_SLOT){0};
    assert(run_live(s,0,0)<0 && fault_stops==5 && maps==before_map);
    puts("PASS: live CPU BPR uses only the last plane, preserves Q3, handles bypass and stops on cache errors");
}

static void check_sources(int use_static, int use_runtime)
{
    assert(!!bpr_cpu_active()==(use_static || use_runtime));
    memset(image,0,sizeof(image));
    image[10][20]=10; image[10][21]=999; image[10][22]=20;
    image[10][39]=80; image[10][40]=100; image[10][41]=800; image[10][42]=200;
    image[9][40]=30; image[11][40]=50;
    image[9][41]=50; image[11][41]=70;
    BPR_DIRTY_ROWS rows=bpr_apply(&image[0][0],644);
    assert(rows.count==(unsigned)(use_static || use_runtime));
    if (rows.count) assert(rows.spans[0].first==10 && rows.spans[0].count==1);
    /* x=21 overlaps. x=40 and x=41 are neighbours in different tables.
     * Only the union needs to switch both source pairs to the vertical axis. */
    assert(image[10][21]==(use_static || use_runtime ? 15 : 999));
    assert(image[10][40]==(use_static ? (use_runtime ? 40 : 440) : 100));
    assert(image[10][41]==(use_runtime ? (use_static ? 60 : 150) : 800));
    /* Alternate between padded VCAP and a packed RAW copy, then change back. */
    packed[10][20]=65534; packed[10][21]=0; packed[10][22]=65535;
    assert(!bpr_apply(&packed[0][0],639).count && !bpr_apply(NULL,640).count);
    assert(!bpr_apply(&packed[0][0],UINT32_MAX).count);
    assert(bpr_apply(&packed[0][0],640).count==rows.count);
    assert(packed[10][21]==(rows.count ? 65535 : 0));
    image[10][21]=123;
    assert(bpr_apply(&image[0][0],644).count==rows.count);
    assert(image[10][21]==(rows.count ? 15 : 123));
}

static void test_independent_sources(void)
{
    static uint32_t sums[480][640];
    static const uint16_t table2[BPR_DPC_TABLE_BYTES/2] = {0x800a,21,40,0xffff,0};
    BPR_PLAN *base=bpr_prepare_table((const unsigned char *)table2);
    assert(base);
    bpr_publish_table(base);
    sums[10][21]=sums[10][41]=4000;
    for (int dynamic=0;dynamic<=1;++dynamic) {
        bpr_set_runtime_enabled(dynamic);
        for (int fixed=0;fixed<=1;++fixed) {
            assert(!bpr_set_enabled(fixed));
            BPR_PLAN *next=bpr_prepare_runtime(&sums[0][0],4);
            assert(next);
            const unsigned char *bits=bpr_plan_mask(next);
            assert(!!bits==(fixed || dynamic));
            if (bits) {
                assert(bits[10*80+2]==(1U<<5));
                assert(bits[10*80+5]==(fixed | (dynamic<<1)));
            }
            bpr_publish_runtime(next);
            check_sources(fixed,dynamic);
            assert(!bpr_set_enabled(!fixed));
            check_sources(!fixed,dynamic); /* No new shutter. */
        }
    }
    /* Detect only the overlapping point. 'added=0' must not erase it. */
    sums[10][41]=0;
    bpr_publish_runtime(bpr_prepare_runtime(&sums[0][0],32));
    assert(!bpr_is_enabled() && bpr_cpu_active());
    image[10][21]=999; image[10][40]=100; image[10][41]=800;
    bpr_apply(&image[0][0],644);
    assert(image[10][21]==15 && image[10][40]==100 && image[10][41]==800);
    bpr_set_runtime_enabled(0);
    check_sources(0,0);
    bpr_set_runtime_enabled(1);
    check_sources(0,0); /* No reuse until a new FFC. */
    assert(!bpr_set_enabled(1));
    check_sources(1,0);
    bpr_clear_table();
    puts("PASS: independent Static/Runtime BPR, overlapping points, exclusions and immediate source changes");
}

static void test_runtime_mask(void)
{
    static uint32_t sums[480][640];
    static uint16_t one[BPR_DPC_TABLE_BYTES/2] = {0x800a,21,0xffff,0};
    BPR_PLAN *base=bpr_prepare_table((const unsigned char *)one);
    assert(base);
    bpr_publish_table(base);
    /* Alternating columns give a median residual of one DN. The threshold
     * is 7.11648 DN. Preserve the quarter-DN difference between 7 and 7.25. */
    for (unsigned y=0;y<480;++y)
        for (unsigned x=0;x<640;++x) sums[y][x]=4000 + (x%2)*4;
    sums[10][21]=6000; /* Also in the static table. */
    sums[10][22]=6000; /* Must never be used to patch the static point. */
    sums[40][20]=4004+28;
    sums[40][40]=4004+29;
    sums[0][0]=0;
    sums[479][639]=4*65535;
    BPR_PLAN *candidate=bpr_prepare_runtime(&sums[0][0],4);
    const unsigned char *bits=bpr_plan_mask(candidate);
    assert(bits);
    for (unsigned i=0; i<480*640; ++i) {
        unsigned x=i%640,y=i/640;
        int expected=(y==10 && (x==21 || x==22)) || (y==40 && x==40) ||
                     (y==0 && !x) || (y==479 && x==639);
        assert(!!(bits[i/8] & (1U << (i%8))) == expected);
    }
    bpr_publish_runtime(candidate);
    memset(image,0,sizeof(image));
    image[10][20]=99;
    image[10][21]=image[10][22]=65535;
    image[9][21]=10; image[11][21]=20;
    image[9][22]=30; image[11][22]=41;
    bpr_apply(&image[0][0],644);
    assert(image[10][21]==15 && image[10][22]==36);
    /* Disabling must restore both the static coordinates and their original
     * neighbours immediately, without waiting for another shutter. */
    BPR_PLAN *pending=bpr_prepare_runtime(&sums[0][0],4);
    assert(pending && bpr_runtime_is_enabled());
    bpr_set_runtime_enabled(0);
    assert(!bpr_runtime_is_enabled() && bpr_cpu_active());
    memset(image,0,sizeof(image));
    image[10][21]=65535; image[10][22]=60;
    bpr_apply(&image[0][0],644);
    assert(image[10][21]==30 && image[10][22]==60);
    candidate=bpr_prepare_runtime(&sums[0][0],4);
    bits=bpr_plan_mask(candidate);
    assert(bits && bits[10*80+2]==(1U<<5) && bits[0]==0);
    bpr_publish_runtime(candidate);
    bpr_set_runtime_enabled(1);
    bpr_publish_runtime(pending); /* Even an off/on cycle invalidates the old plan. */
    image[10][21]=65535;
    bpr_apply(&image[0][0],644);
    assert(image[10][21]==30 && image[10][22]==60);
    bpr_publish_runtime(bpr_prepare_runtime(&sums[0][0],4));
    bpr_set_runtime_enabled(1); /* Repeating On preserves the live mask. */
    bpr_apply(&image[0][0],644);
    assert(!image[10][21] && !image[10][22]);
    /* Flat field clears the entire dynamic set. Static remains even when
     * the shutter no longer shows any DC difference at its coordinates. */
    memset(sums,0,sizeof(sums));
    candidate=bpr_prepare_runtime(&sums[0][0],4);
    assert(candidate);
    bpr_publish_runtime(candidate);
    memset(image,0,sizeof(image));
    image[10][21]=65535; image[10][22]=60;
    bpr_apply(&image[0][0],644);
    assert(image[10][21]==30 && image[10][22]==60);
    sums[1][1]=32U*65535;
    candidate=bpr_prepare_runtime(&sums[0][0],32);
    assert(candidate);
    bpr_clear_table();
    bpr_publish_runtime(candidate);
    assert(!bpr_cpu_active()); /* New static plan takes priority over stale detection. */
    bpr_publish_runtime(bpr_prepare_runtime(&sums[0][0],32));
    assert(bpr_cpu_active());
    assert(!bpr_set_enabled(0) && bpr_cpu_active()); /* Dynamic only, no static file. */
    assert(!bpr_set_enabled(1) && bpr_cpu_active());
    bpr_set_runtime_enabled(0);
    assert(bpr_is_enabled() && !bpr_cpu_active());
    bpr_set_runtime_enabled(1);
    assert(!bpr_cpu_active());
    /* Unreasonable detection: reject the entire transient set. */
    memset(sums,0,sizeof(sums));
    for (int y=0;y<320;y+=4) for (int x=0;x<320;x+=4) sums[y][x]=500;
    candidate=bpr_prepare_runtime(&sums[0][0],4);
    assert(candidate && !bpr_plan_mask(candidate));
    bpr_publish_runtime(candidate);
    assert(!bpr_cpu_active());
    assert(!bpr_prepare_runtime(NULL,4) && !bpr_prepare_runtime(&sums[0][0],0));
    assert(!bpr_load_table() && !bpr_cpu_active()); /* Empty DPC file left untouched. */
    bpr_clear_table();
    puts("PASS: runtime median, reflect, fractional threshold, static union, expiration and stale plan rejection");
}

int main(void)
{
    assert(!bpr_disable_isp() && !writes);
    isp=1; fail_get=1; assert(bpr_disable_isp()<0 && !writes);
    fail_get=0; ignore_set=1; assert(bpr_disable_isp()<0);
    ignore_set=0; fail_set=1; assert(bpr_disable_isp()<0);
    fail_set=0; isp=1; assert(!bpr_disable_isp() && !isp);
    int initial_writes=writes;
    assert(bpr_load_table()<0 && !bpr_cpu_active());
    save(table,sizeof(table)); assert(bpr_load_table()<0);
    save(table,12); assert(bpr_load_table()<0);
    save(table,BPR_DPC_TABLE_BYTES);
    /* UART reload must not compete with capture or table upload. */
    assert(bpr_menu_run()<0 && !locked && !bpr_cpu_active());
    g_liveview.running=1; capture_busy=1;
    assert(bpr_menu_run()<0 && !locked && !bpr_cpu_active());
    capture_busy=0; upload_busy=1;
    assert(bpr_menu_run()<0 && !locked && !bpr_cpu_active());
    upload_busy=0;
    assert(!bpr_menu_run() && !locked && bpr_cpu_active());
    assert(g_correction_calibration_generation==1 && g_weighted_history_generation==1);
    save(table,12);
    assert(bpr_menu_run()<0 && !locked && bpr_cpu_active());
    assert(g_correction_calibration_generation==1 && g_weighted_history_generation==1);
    assert(!bpr_set_enabled(0) && !bpr_cpu_active());
    assert(!bpr_set_enabled(1) && bpr_cpu_active());
    for (unsigned i=0;i<3;i++) {
        uint16_t invalid[BPR_DPC_TABLE_BYTES/2] = {0x8000,1,1,0xffff};
        if (i==1) { invalid[0]=0x81e0; invalid[2]=0xffff; }
        if (i==2) { invalid[1]=640; invalid[2]=0xffff; }
        save(invalid,sizeof(invalid));
        assert(bpr_load_table()<0 && bpr_cpu_active()); /* old plan still valid */
    }
    for (unsigned y=0;y<480;y++)
        for (unsigned x=0;x<644;x++) image[y][x]=x<640?1200:0xaaaa;
    image[115][179]=1000; image[115][181]=1003;
    image[115][180]=image[479][639]=4095;
    image[0][0]=image[0][1]=image[1][0]=image[1][1]=4095;
    image[5][5]=image[5][6]=4095;
    image[4][5]=1100;
    VIDEO_LIVEVIEW stream={0};
    HD_VIDEO_FRAME frame={0};
    frame.dim.w=640; frame.dim.h=480; frame.loff[0]=sizeof(image[0]);
    frame.phy_addr[0]=(UINTPTR)image; frame.blk=frame.phy_addr[0];
    expected_map_type=HD_COMMON_MEM_MEM_TYPE_NONCACHE;
    fail_map=1;
    assert(liveview_apply_bpr(&stream,&frame)!=HD_OK && image[115][180]==4095);
    fail_map=0;
    assert(liveview_apply_bpr(&stream,&frame)==HD_OK);
    assert(!stream.raw_read_map_va && unmaps==1 && !from_device && !to_device);
    assert(image[115][180]==1002 && image[479][639]==1200);
    assert(image[0][0]==1200 && image[0][1]==1200 && image[1][0]==1200 && image[1][1]==1200);
    assert(image[5][5]==1150 && image[5][6]==1200);
    for (unsigned y=0;y<480;y++)
        for (unsigned x=640;x<644;x++) assert(image[y][x]==0xaaaa);
    expected_map_type=HD_COMMON_MEM_MEM_TYPE_CACHE;
    RAW_CPU_READ read;
    /* The noncached VCAP patch does not replace the cached AGC synchronization. */
    assert(raw_cpu_open(&stream,&frame,&read,RAW_CPU_AFTER_BPR)==HD_OK);
    assert(from_device==1 && read.temporary && read.data[115*644+180]==1002);
    assert(raw_cpu_read_close(&stream,&read)==HD_OK);
    assert(!copy_active_raw_frame(&stream,&frame,(unsigned char*)packed,sizeof(packed),0));
    expected_map_type=HD_COMMON_MEM_MEM_TYPE_NONCACHE;
    assert(packed[115][180]==1002 && from_device==2);
    frame.loff[0]=100;
    assert(liveview_apply_bpr(&stream,&frame)!=HD_OK);
    frame.loff[0]=644;
    fail_unmap=1;
    assert(liveview_apply_bpr(&stream,&frame)!=HD_OK && stream.raw_read_map_va);
    fail_unmap=0;
    assert(!raw_cpu_unmap(&stream));
    image[115][180]=0;
    expected_map_type=HD_COMMON_MEM_MEM_TYPE_CACHE;
    assert(!copy_active_raw_frame(&stream,&frame,(unsigned char*)packed,sizeof(packed),1));
    expected_map_type=HD_COMMON_MEM_MEM_TYPE_NONCACHE;
    assert(!image[115][180] && packed[115][180]==1002);
    test_live_bpr(&stream);
    /* The fourth span absorbs later gaps. Exactly 64 clean rows split,
     * 63 clean rows stay together. Re-basing offsets preserves the ranges. */
    uint16_t sparse[BPR_DPC_TABLE_BYTES/2] = {0x8000,3, 0x8040,4, 0x8081,5,
        0x80c2,6, 0x8103,7, 0x81df,8, 0xffff};
    save(sparse,sizeof(sparse));
    assert(!bpr_load_table());
    for (unsigned pitch=640;pitch<=644;pitch+=4) {
        BPR_DIRTY_ROWS rows=bpr_apply(pitch==640 ? &packed[0][0] : &image[0][0],pitch);
        assert(rows.count==4);
        assert(rows.spans[0].first==0 && rows.spans[0].count==65);
        assert(rows.spans[1].first==129 && rows.spans[1].count==1);
        assert(rows.spans[2].first==194 && rows.spans[2].count==1);
        assert(rows.spans[3].first==259 && rows.spans[3].count==221);
    }
    /* Maximum supported cluster. All sources must be outside the mask. */
    unsigned n=0;
    for (unsigned y=0;y<7;y++) {
        table[n++]=0x8000|y;
        for (unsigned x=0;x<585;x++) {
            table[n++]=x;
            image[y][x]=4095;
        }
    }
    table[n++]=0xffff; table[n]=0;
    save(table,BPR_DPC_TABLE_BYTES);
    assert(!bpr_load_table() && !liveview_apply_bpr(&stream,&frame));
    for (unsigned y=0;y<7;y++)
        for (unsigned x=0;x<585;x++) assert(image[y][x]==1200);
    table[0]=0xffff; table[1]=0;
    save(table,BPR_DPC_TABLE_BYTES);
    assert(!bpr_load_table() && !bpr_cpu_active());
    bpr_clear_table();
    assert(!isp && writes==initial_writes);
    test_independent_sources();
    test_runtime_mask();
    puts("PASS: CPU DPC, ISP bypass, bounds, reload, padded RAW, isolated and clustered points");
    return 0;
}
"""


def main():
    import firmware as fw
    cc = shutil.which(os.environ.get("CC", "gcc"))
    assert cc
    env = dict(os.environ)
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env.get("PATH", "")
    source = (ROOT / "Correction/BPR/bpr.c").read_text(encoding="utf-8")
    live = (ROOT / "Pipeline/liveview.c").read_text(encoding="utf-8")
    startup = section(live, "static int liveview_start_pipeline(LIVEVIEW_CONTEXT *ctx)\n{",
                      "static HD_RESULT liveview_stop_pipeline(")
    assert (startup.index("IQT_ITEM_RLD_CONFIG") < startup.index("bpr_disable_isp()")
            < startup.index("bpr_load_table()") < startup.index("liveview_start_capture(")
            < startup.index("if (bpr_disable_isp()", startup.index("liveview_start_capture("))
            < startup.index("liveview_capture_startup_ffc(") < startup.index("app_config_load(")
            < startup.index("hd_videoproc_start(")
            < startup.rindex("bpr_disable_isp()") < startup.index("uvc_output_start("))
    preview = fw.definitions(fw.pipeline("Processing/raw_pipeline.c"), "liveview_process_live_frame")
    assert (preview.index("liveview_service_raw_copy(") < preview.index("tdc_apply(")
            < preview.index("nuc_apply(") < preview.index("ffc_apply(")
            < preview.index("liveview_apply_bpr(") < preview.index("snapshot_final_frame = current_frame;")
            < preview.index("liveview_prepare_agc_lut("))
    assert "liveview_prepare_agc_lut(p_stream0, current_frame, bpr_active," in preview
    corrections = section(preview, "const int bpr_active =", "AGC_MODE agc_mode = agc_mode_get();")
    calibration = fw.pipeline("Calibration/calibration_control.c")
    switches = fw.definitions(fw.pipeline("Export/recording.c"), "raw_recording_begin_bpr_update",
                              "raw_recording_end_bpr_update")
    switches += fw.definitions(calibration, "liveview_set_correction_enabled",
                              "liveview_set_bpr_enabled", "liveview_set_runtime_bpr_enabled")
    ffc = fw.definitions(fw.pipeline("Calibration/ffc_sequence.c"), "liveview_collect_ffc_sum")
    assert "liveview_apply_bpr(" not in ffc
    assert ffc.index("tdc_apply(") < ffc.index("nuc_apply(") < ffc.index("raw_cpu_read_open(")
    prefix = PREFIX[:PREFIX.index("static int to_device, fault_stops;")]
    prefix += "static int to_device, expected_map_type; static void *to_device_buffer;\n"
    prefix += "static void *clean_va[4]; static UINT32 clean_bytes[4]; static int fail_write;\n"
    prefix += section(PREFIX,"static UINTPTR hd_common_mem_blk2pa(", "static void liveview_request_fault_stop(")
    prefix = prefix.replace("++to_device;", "clean_va[to_device%4]=va; clean_bytes[to_device%4]=size; "
                            "if (++to_device==fail_write) return -7;")
    prefix += section(PREFIX,"static int hd_common_mem_munmap(", "static UINT64 liveview_get_time_ms(")
    prefix = prefix.replace("RAW_SIZE_W 7U", "RAW_SIZE_W 640U").replace("RAW_SIZE_H 5U", "RAW_SIZE_H 480U")
    prefix = prefix.replace("(void)type;", "assert(type==expected_map_type);")
    driver = source[source.index("_Static_assert("):]
    driver += fw.definitions(live, "liveview_is_running")
    driver += fw.definitions(calibration, "liveview_reload_uploaded_table")
    driver += fw.definitions(fw.source("Control/Menu/menu.c"), "bpr_menu_run")
    mapping = fw.raw_mapping()
    with tempfile.TemporaryDirectory(prefix="bpr_reload_") as directory:
        tmp = Path(directory)
        unit = tmp / "reload.c"
        unit.write_text(prefix + ISP + driver + mapping +
                        MAIN.replace("/* Live correction code */", corrections)
                            .replace("/* Live BPR switches */", switches), encoding="utf-8")
        exe = tmp / ("reload.exe" if os.name == "nt" else "reload")
        subprocess.run([cc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-pthread",
                        '-DBPR_DPC_PATH="table.bin"', "-I", str(ROOT), str(unit), str(ROOT/"Correction/BPR/bpr_cpu.c"),
                        str(ROOT/"Control/Menu/menu_input.c"), "-o", str(exe)], env=env, check=True)
        subprocess.run([str(exe)], input=b"1\n0\n" * 5, cwd=tmp, env=env, check=True, timeout=10)
        (tmp / "arm_neon.h").write_text(NEON_HEADER, encoding="utf-8")
        neon = tmp / "neon.c"
        neon_exe = tmp / ("neon.exe" if os.name == "nt" else "neon")
        neon.write_text(NEON_CHECK, encoding="utf-8")
        subprocess.run([cc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-pthread",
                        "-D__ARM_NEON=1", "-I", str(tmp), "-I", str(ROOT), str(neon),
                        "-o", str(neon_exe)], env=env, check=True)
        subprocess.run([str(neon_exe)], cwd=tmp, env=env, check=True, timeout=10)


if __name__ == "__main__":
    main()
