"""Exercise RAW mapping, AGC, snapshots and recording with host HDAL mocks."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]


def section(source, start, end):
    a = source.index(start)
    return source[a:source.index(end, a)]


PREFIX = r'''
#include <assert.h>
#include <limits.h>
#include <inttypes.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include <time.h>
#include "Control/VirtualCOM/virtual_com.h"
#include "Enhancement/AGC/agc_histogram_p1_p99.h"
#include "Enhancement/AGC/agc_weighted.h"
#include "Enhancement/Noise/Temporal_NR/temporal_nr.h"
#include "Enhancement/Noise/Spatial_NR/spatial_nr.h"
typedef uintptr_t UINTPTR;
typedef uintptr_t HD_COMMON_MEM_VB_BLK;
typedef uint32_t UINT32;
typedef uint64_t UINT64;
typedef int HD_RESULT;
#define HD_OK 0
#define HD_ERR_NG (-1)
#define HD_COMMON_MEM_MEM_TYPE_CACHE 1
#define HD_COMMON_MEM_MEM_TYPE_NONCACHE 0
#define HD_COMMON_MEM_DMA_FROM_DEVICE 2
#define HD_COMMON_MEM_DMA_TO_DEVICE 3
#define RAW_SIZE_W 7U
#define RAW_SIZE_H 5U
#define RAW_ACTIVE_W RAW_SIZE_W
#define RAW_ACTIVE_H RAW_SIZE_H
#define RAW_ACTIVE_X 0
#define RAW_ACTIVE_Y 0
#define SNAPSHOT_FRAME_BYTES (RAW_SIZE_W * RAW_SIZE_H * 2U)
#define RAW_SNAPSHOT_DIR "test_snapshots"
typedef struct {
    struct { UINT32 w, h; } dim;
    UINTPTR blk, phy_addr[1];
    UINT32 loff[1], ph[1];
    UINT64 timestamp,count;
} HD_VIDEO_FRAME;
typedef struct {
    HD_COMMON_MEM_VB_BLK blk;
    UINTPTR pa, va;
} RAW_INPUT_SLOT;
typedef struct {
    UINTPTR thermal_agc_histogram_p1_p99_out_blk, thermal_agc_histogram_p1_p99_out_pa,
        thermal_agc_histogram_p1_p99_out_va;
    RAW_INPUT_SLOT thermal_ffc_out, thermal_nuc_out, thermal_tdc_out, thermal_lut_source;
    UINTPTR thermal_b_minus_pa;
    struct { int held; } cap_lease;
    UINTPTR raw_read_map_va;
    UINT32 raw_read_map_size;
    int corrected_q3;
    AGC_WEIGHTED_WORKER *agc_weighted_worker;
    struct NR_WORKER *nr_worker;
    TEMPORAL_NR *temporal_nr;
    unsigned spatial_nr_strength;
} VIDEO_LIVEVIEW;
static int maps, unmaps, from_device, fail_map, fail_unmap, fail_cache_direction;
static UINT32 to_device_size;
static int to_device, fault_stops;
static void *to_device_buffer;
static int saves;
static char saved_paths[3][180];
static const unsigned char *saved_buffers[3];
static UINTPTR hd_common_mem_blk2pa(UINTPTR blk) { return blk; }
static void *hd_common_mem_mmap(int type, UINTPTR pa, UINT32 size) {
    (void)type; assert(size); maps++; return fail_map ? NULL : (void *)pa;
}
static HD_RESULT hd_common_mem_cache_sync(void *va, UINT32 size, int direction) {
    assert(va && size);
    if (direction == HD_COMMON_MEM_DMA_TO_DEVICE) {
        assert(size <= SNAPSHOT_FRAME_BYTES && !(size % (RAW_SIZE_W * sizeof(uint16_t))));
        to_device_size = size;
        to_device_buffer = va;
        ++to_device;
    } else {
        assert(direction == HD_COMMON_MEM_DMA_FROM_DEVICE);
        ++from_device;
    }
    return fail_cache_direction == direction ? -7 : HD_OK;
}
static void liveview_request_fault_stop(VIDEO_LIVEVIEW *stream, int shutter_fault) {
    assert(stream && !shutter_fault);
    ++fault_stops;
}
static int hd_common_mem_munmap(void *va, UINT32 size) {
    assert(va && size); unmaps++; return fail_unmap ? -1 : HD_OK;
}
static UINT64 liveview_get_time_ms(void) { return 33; }
static int snapshot_get_next_id(UINT32 *id) { *id = 42; return 0; }
int virtual_com_raw(uint32_t req,uint32_t session,uint32_t link,const char *kind,
 const char *stage,const char *path,uint64_t index,uint64_t timestamp,
 const unsigned char *buf,size_t size,unsigned w,unsigned h,int allow_retry) {
    (void)req;(void)session;(void)link;(void)index;
    assert(!strcmp(kind, "snapshot") && timestamp == 33000);
    assert(!allow_retry);
    assert(w==RAW_ACTIVE_W && h==RAW_ACTIVE_H);
    assert(size == SNAPSHOT_FRAME_BYTES && saves < 3);
    assert(!strcmp(stage, saves == 0 ? "original" : saves == 1 ? "corrected" : "agc"));
    snprintf(saved_paths[saves], sizeof(saved_paths[saves]), "%s", path);
    saved_buffers[saves++] = buf;
    return 0;
}
'''

MAIN = r'''
/* Independent scalar reference for the RAW12 -> packed ISP input contract. */
static uint16_t expected_tone_pixel(uint16_t raw, const AGC_WEIGHTED_TONE *tone) {
    unsigned dn=raw > 4095U ? 4095U : raw;
    dn=dn > tone->input_offset_dn ? dn-tone->input_offset_dn : 0;
    unsigned packed=dn << (4U+tone->input_gain_shift);
    return (uint16_t)(packed > 65520U ? 65520U : packed);
}
int main(void) {
    uint16_t input[RAW_SIZE_H + 1][RAW_SIZE_W + 2];
    uint16_t original[RAW_SIZE_H + 1][RAW_SIZE_W + 2];
    uint16_t packed[RAW_SIZE_H][RAW_SIZE_W];
    VIDEO_LIVEVIEW stream = {0};
    HD_VIDEO_FRAME src = {0}, agc = {0};
    memset(input, 0x9c, sizeof(input));
    for (UINT32 y = 0; y < RAW_SIZE_H; ++y)
        for (UINT32 x = 0; x < RAW_SIZE_W; ++x)
            input[y+1][x] = (uint16_t)(3900 + y * 20 + x * 3);
    input[3][3] = 7000; /* A RAW copy preserves the full UINT16 range. */
    memcpy(original, input, sizeof(input));
    src.dim.w = RAW_SIZE_W; src.dim.h = RAW_SIZE_H;
    src.blk = (UINTPTR)input; src.phy_addr[0] = (UINTPTR)&input[1][0];
    src.loff[0] = sizeof(input[0]); src.ph[0] = RAW_SIZE_H; src.timestamp = 33000;
    assert(copy_active_raw_frame(&stream, &src, (unsigned char *)packed, sizeof(packed), 0) == 0);
    assert(maps == 1 && unmaps == 1 && from_device == 1);
    assert(!memcmp(original, input, sizeof(input)));
    for (UINT32 y = 0; y < RAW_SIZE_H; ++y)
        assert(!memcmp(packed[y], input[y+1], sizeof(packed[y])));
    fail_map = 1;
    assert(copy_active_raw_frame(&stream, &src, (unsigned char *)packed, sizeof(packed), 0) < 0);
    assert(!stream.raw_read_map_va && maps == 2 && unmaps == 1 && from_device == 1);
    fail_map = 0; fail_cache_direction = HD_COMMON_MEM_DMA_FROM_DEVICE;
    assert(copy_active_raw_frame(&stream, &src, (unsigned char *)packed, sizeof(packed), 0) < 0);
    assert(!stream.raw_read_map_va && maps == 3 && unmaps == 2 && from_device == 2);
    fail_cache_direction = 0; fail_unmap = 1;
    assert(copy_active_raw_frame(&stream, &src, (unsigned char *)packed, sizeof(packed), 0) < 0);
    assert(stream.raw_read_map_va==(UINTPTR)input);
    assert(copy_active_raw_frame(&stream, &src, (unsigned char *)packed, sizeof(packed), 0) < 0);
    assert(maps == 4 && unmaps == 4 && from_device == 3);
    fail_unmap = 0;
    assert(copy_active_raw_frame(&stream, &src, (unsigned char *)packed, sizeof(packed), 0) == 0);
    assert(!stream.raw_read_map_va && maps == 5 && unmaps == 6 && from_device == 4);

    _Alignas(uint16_t) unsigned char a[SNAPSHOT_FRAME_BYTES], b[SNAPSHOT_FRAME_BYTES];
    unsigned char c[SNAPSHOT_FRAME_BYTES];
    g_snapshot_writer.input_buffer=a; g_snapshot_writer.corrected_buffer=b;
    g_snapshot_writer.agc_output_buffer=c;
    g_snapshot_writer.thread_created=1; g_snapshot_writer.busy=1; g_snapshot_writer.stage_mask=7U;
    uint16_t corrected[RAW_SIZE_H][RAW_SIZE_W], mapped[RAW_SIZE_H][RAW_SIZE_W];
    HD_VIDEO_FRAME corr=src;
    memset(corrected, 0x11, sizeof(corrected));
    corr.blk=corr.phy_addr[0]=(UINTPTR)corrected; corr.loff[0]=RAW_SIZE_W*2;
    stream.cap_lease.held=1;
    stream.thermal_ffc_out.blk=stream.thermal_ffc_out.pa=stream.thermal_ffc_out.va=(UINTPTR)corrected;
    stream.thermal_agc_histogram_p1_p99_out_blk=stream.thermal_agc_histogram_p1_p99_out_pa=
        stream.thermal_agc_histogram_p1_p99_out_va=(UINTPTR)mapped;
    uint16_t nuc[RAW_SIZE_H][RAW_SIZE_W]={{5000}}, tdc[RAW_SIZE_H][RAW_SIZE_W]={{6000}};
    stream.thermal_nuc_out.blk=stream.thermal_nuc_out.pa=stream.thermal_nuc_out.va=(UINTPTR)nuc;
    stream.thermal_tdc_out.blk=stream.thermal_tdc_out.pa=stream.thermal_tdc_out.va=(UINTPTR)tdc;
    const UINTPTR hardware_outputs[]={(UINTPTR)tdc, (UINTPTR)nuc, (UINTPTR)corrected};
    maps=unmaps=from_device=0;
    for (unsigned i=0; i<3; ++i) {
        HD_VIDEO_FRAME frame=corr;
        frame.blk=frame.phy_addr[0]=hardware_outputs[i];
        assert(copy_active_raw_frame(&stream, &frame, b, sizeof(b), 0) == 0);
        assert(!memcmp(b, (const void *)hardware_outputs[i], sizeof(b)));
        assert(!maps && !unmaps && from_device==(int)i+1);
    }
    stream.temporal_nr=temporal_nr_create(RAW_SIZE_W,RAW_SIZE_H);
    assert(stream.temporal_nr);
    stream.agc_weighted_worker=agc_weighted_worker_start(RAW_SIZE_W,RAW_SIZE_H);
    assert(stream.agc_weighted_worker);
    maps=unmaps=from_device=0;
    AGC_WEIGHTED_PARAMS weighted_params = AGC_WEIGHTED_DEFAULT_PARAMS;
    uint16_t scaled[RAW_SIZE_H][RAW_SIZE_W];
    const RAW_INPUT_SLOT slot = {.blk = (UINTPTR)scaled, .pa = (UINTPTR)scaled, .va = (UINTPTR)scaled};
    HD_VIDEO_FRAME rawall_input = {0};
    const AGC_WEIGHTED_LUT *lut = NULL;
    corrected[0][0]=0;
    corrected[0][1]=1000;
    corrected[0][2]=4095;
    corrected[0][3]=4096;
    corrected[0][4]=65535;
    memset(mapped, 0x33, sizeof(mapped));
    memset(&agc, 0, sizeof(agc));
    fail_cache_direction=HD_COMMON_MEM_DMA_FROM_DEVICE;
    assert(liveview_prepare_agc_lut(&stream,&corr,0,&agc,&slot,&rawall_input,0,&weighted_params,NULL,&lut)<0);
    assert(from_device==1 && !fault_stops && !to_device && !rawall_input.blk);
    fail_cache_direction=0;
    assert(liveview_prepare_agc_lut(&stream,&corr,0,&agc,&slot,&rawall_input,0,&weighted_params,NULL,&lut)==1);
    assert(from_device==2 && !lut && !rawall_input.blk && !agc.blk);
    int weighted_status=1;
    const struct timespec delay={0,1000000};
    for (int i=0; i<200 && weighted_status==1; ++i) {
        nanosleep(&delay,NULL);
        weighted_status=liveview_prepare_agc_lut(&stream,&corr,0,&agc,&slot,&rawall_input,0,&weighted_params,NULL,&lut);
    }
    assert(weighted_status==0 && lut);
    assert(!agc.blk && mapped[0][0]==0x3333);
    assert(rawall_input.blk==slot.blk && rawall_input.phy_addr[0]==slot.pa);
    assert(rawall_input.timestamp==corr.timestamp && rawall_input.loff[0]==sizeof(scaled[0]));
    assert(to_device==1 && to_device_buffer==scaled && to_device_size==SNAPSHOT_FRAME_BYTES);
    for (UINT32 y=0; y<RAW_SIZE_H; ++y)
        for (UINT32 x=0; x<RAW_SIZE_W; ++x)
            assert(scaled[y][x]==expected_tone_pixel(corrected[y][x], &lut->tone));
    assert(corrected[0][3]==4096 && corrected[0][4]==65535);
    assert(liveview_prepare_agc_lut(&stream,&corr,0,&agc,&slot,&rawall_input,1,&weighted_params,NULL,&lut)==0);
    assert(agc.phy_addr[0]==(UINTPTR)mapped);
    assert(mapped[0][3]==lut->points[4095] && mapped[0][4]==lut->points[4095]);
    memset(&rawall_input, 0, sizeof(rawall_input));
    memset(&agc, 0, sizeof(agc));
    memset(mapped, 0x33, sizeof(mapped));
    fail_cache_direction=HD_COMMON_MEM_DMA_TO_DEVICE;
    assert(liveview_prepare_agc_lut(&stream,&corr,0,&agc,&slot,&rawall_input,0,&weighted_params,NULL,&lut)<0);
    assert(fault_stops==1 && !rawall_input.blk);
    fail_cache_direction=0;
    for (UINT32 y=0; y<RAW_SIZE_H; ++y)
        for (UINT32 x=0; x<RAW_SIZE_W; ++x)
            corrected[y][x]=(uint16_t)(3000U + x + y);
    memset(mapped, 0x33, sizeof(mapped));
    memset(&agc, 0, sizeof(agc));
    int scaled_writes=to_device;
    int tone_status=liveview_prepare_agc_lut(&stream,&corr,0,&agc,&slot,&rawall_input,0,&weighted_params,NULL,&lut);
    for (int i=0; i<200 && tone_status==1; ++i) {
        nanosleep(&delay,NULL);
        tone_status=liveview_prepare_agc_lut(&stream,&corr,0,&agc,&slot,&rawall_input,0,&weighted_params,NULL,&lut);
    }
    assert(tone_status==0 && lut);
    assert(!agc.blk && mapped[0][0]==0x3333 && rawall_input.blk==slot.blk && to_device==scaled_writes+1);
    assert(scaled[0][0] == expected_tone_pixel(3000U, &lut->tone));
    assert(liveview_prepare_agc_lut(&stream,&corr,0,&agc,&slot,&rawall_input,1,&weighted_params,NULL,&lut)==0);
    assert(agc.phy_addr[0]==(UINTPTR)mapped && agc.timestamp==corr.timestamp);
    assert(mapped[0][0]==lut->points[corrected[0][0]]);
    assert(mapped[RAW_SIZE_H-1][RAW_SIZE_W-1]==lut->points[corrected[RAW_SIZE_H-1][RAW_SIZE_W-1]]);
    /* Spatial NR follows Temporal_NR but precedes the tone offset.
     * At (0,0), two replicated edges on the unit ramp add 0.5 DN. */
    stream.spatial_nr_strength=SPATIAL_NR_HIGH;
    assert(!liveview_prepare_agc_lut(&stream,&corr,0,&agc,&slot,&rawall_input,1,&weighted_params,NULL,&lut));
    assert(mapped[0][0]==lut->points[3000] && corrected[0][0]==3000);
    assert(scaled[0][0]==expected_tone_pixel(3000U,&lut->tone)+(8U<<lut->tone.input_gain_shift));
    stream.spatial_nr_strength=SPATIAL_NR_OFF;
    /* A busy writer consumes no RAW12 output bandwidth. */
    g_raw_recording.active=1; g_raw_recording.type=2;
    {
        g_snapshot_writer.busy=1;
        g_raw_recording.skipped=0;
        memset(mapped, 0x55, sizeof(mapped));
        for (int burst=0; burst<10; ++burst) {
            unsigned mask=raw_recording_reserve(0);
            assert(!mask && g_raw_recording.skipped==(unsigned)burst+1);
            assert(liveview_prepare_agc_lut(&stream,&corr,0,&agc,&slot,&rawall_input,
                (mask & 4U)!=0, &weighted_params,NULL,&lut)==0);
            for (UINT32 y=0; y<RAW_SIZE_H; ++y)
                for (UINT32 x=0; x<RAW_SIZE_W; ++x) {
                    assert(mapped[y][x]==0x5555);
                    assert(scaled[y][x]==expected_tone_pixel(corrected[y][x], &lut->tone));
                }
        }
        g_snapshot_writer.busy=0;
        assert(raw_recording_reserve(0)==4U);
        assert(liveview_prepare_agc_lut(&stream,&corr,0,&agc,&slot,&rawall_input,1,
            &weighted_params,NULL,&lut)==0);
        assert(mapped[0][0]==lut->points[corrected[0][0]]);
        raw_recording_cancel_reservation();
    }
    g_raw_recording.active=0;
    puts("PASS: busy RAW writer skips 10 captures without RAW12 writes, preview and next capture intact");
    /* Switching algorithms must never display the active Weighted Mapping curve. */
    AGC_HISTOGRAM_P1_P99_PARAMS histogram_params = AGC_HISTOGRAM_P1_P99_DEFAULT_PARAMS;
    uint16_t expected_histogram[RAW_SIZE_H][RAW_SIZE_W];
    uint32_t histogram[4096] = {0}, histogram_lut[4096];
    AGC_HISTOGRAM_P1_P99_STATE histogram_state = {0};
    for (unsigned y = 0; y < RAW_SIZE_H; ++y)
        for (unsigned x = 0; x < RAW_SIZE_W; ++x)
            ++histogram[corrected[y][x] > 4095U ? 4095U : corrected[y][x]];
    int histogram_result = agc_histogram_p1_p99_build_lut(histogram, histogram_lut,
        RAW_SIZE_W * RAW_SIZE_H, &histogram_params, &histogram_state, NULL, NULL);
    assert(histogram_result >= 0);
    for (unsigned y = 0; y < RAW_SIZE_H; ++y) {
        for (unsigned x = 0; x < RAW_SIZE_W; ++x) {
            unsigned dn = corrected[y][x] > 4095U ? 4095U : corrected[y][x];
            expected_histogram[y][x] = histogram_result == AGC_HISTOGRAM_P1_P99_STATUS_FLAT_RANGE ?
                dn : histogram_lut[dn];
        }
    }
    rawall_input = (HD_VIDEO_FRAME){0};
    agc = (HD_VIDEO_FRAME){0};
    int histogram_status = liveview_prepare_agc_lut(&stream,&corr,0,&agc,&slot,&rawall_input,1,
        NULL,&histogram_params,&lut);
    assert(histogram_status==1 && !lut && !rawall_input.blk && !agc.blk);
    for (int i=0; i<200 && histogram_status==1; ++i) {
        nanosleep(&delay,NULL);
        histogram_status=liveview_prepare_agc_lut(&stream,&corr,0,&agc,&slot,&rawall_input,1,
            NULL,&histogram_params,&lut);
    }
    assert(histogram_status==0 && lut && rawall_input.blk==slot.blk && agc.blk==(UINTPTR)mapped);
    assert(!memcmp(mapped,expected_histogram,sizeof(mapped)));
    for (UINT32 y=0; y<RAW_SIZE_H; ++y)
        for (UINT32 x=0; x<RAW_SIZE_W; ++x)
            assert(scaled[y][x]==expected_tone_pixel(corrected[y][x], &lut->tone));
    uint64_t revision=lut->revision;
    for (int i=0; i<200 && lut->revision==revision; ++i) {
        assert(liveview_prepare_agc_lut(&stream,&corr,0,&agc,&slot,&rawall_input,1,
            NULL,&histogram_params,&lut)==0);
        nanosleep(&delay,NULL);
    }
    assert(lut->revision==revision+1);
    /* Export the current DN through the full LUT while the preview follows
     * a one-DN change by only 4/16 DN. The source must stay unfiltered. */
    corrected[0][0] = 3001;
    assert(liveview_prepare_agc_lut(&stream,&corr,0,&agc,&slot,&rawall_input,1,
        NULL,&histogram_params,&lut)==0);
    assert(corrected[0][0]==3001 && mapped[0][0]==lut->points[3001]);
    unsigned base = expected_tone_pixel(3000U, &lut->tone);
    assert(scaled[0][0] == base + (4U << lut->tone.input_gain_shift));
    assert(scaled[0][0] != expected_tone_pixel(3001U, &lut->tone));
    puts("PASS: Percentile Linear reuses the background worker and matches CPU RAW12 capture");
    /* AGC Off packs Q4 using the same slot/cache path. No retrieval of an old LUT
     * and no writing of the last exported AGC buffer. */
    uint16_t saved_capture[RAW_SIZE_H][RAW_SIZE_W];
    memcpy(saved_capture,mapped,sizeof(mapped));
    /* The AGC Off path only needs the display history, even without a LUT worker. */
    agc_weighted_worker_stop(stream.agc_weighted_worker);
    stream.agc_weighted_worker=NULL;
    temporal_nr_reset(stream.temporal_nr);
    lut=NULL;
    for (int i=0; i<2; ++i) {
        corrected[0][0]=3000+i;
        assert(!liveview_prepare_agc_lut(&stream,&corr,0,&agc,&slot,&rawall_input,0,NULL,NULL,&lut));
        assert(!lut && scaled[0][0]==48000+i*4 && corrected[0][0]==3000+i);
        assert(rawall_input.blk==slot.blk && to_device_buffer==scaled && to_device_size==SNAPSHOT_FRAME_BYTES);
    }
    temporal_nr_set_level(stream.temporal_nr,TEMPORAL_NR_OFF);
    stream.spatial_nr_strength=SPATIAL_NR_LOW;
    corrected[0][0]=3000;
    assert(!liveview_prepare_agc_lut(&stream,&corr,0,&agc,&slot,&rawall_input,0,NULL,NULL,&lut));
    assert(!lut && scaled[0][0]==48004 && corrected[0][0]==3000);
    stream.spatial_nr_strength=SPATIAL_NR_OFF;
    corrected[0][0]=3001;
    assert(!memcmp(saved_capture,mapped,sizeof(mapped)));
    assert(!maps && !unmaps && from_device > 0);
    from_device=0;
    assert(queue_pipeline_snapshot(&stream, &src, &corr, &agc, 0) == 0);
    assert(maps==1 && unmaps==1 && from_device==2); /* Only VCAP maps; VCAP/FFC are invalidated. */
    assert(g_snapshot_writer.stage_mask == 7U);
    assert(!memcmp(a, packed, sizeof(a)));
    assert(!memcmp(b, corrected, sizeof(b)) && !memcmp(c, mapped, sizeof(c)));
    assert(snapshot_write_job(42) == 0 && saves == 3);
    assert(strstr(saved_paths[0], "input_raw16"));
    assert(strstr(saved_paths[1], "corrected_raw16"));
    assert(strstr(saved_paths[2], "agc_output_raw16"));
    assert(saved_buffers[0] == a && saved_buffers[1] == b && saved_buffers[2] == c);
    saves=0; g_snapshot_writer.pending=0; g_snapshot_writer.busy=1;
    stream.corrected_q3 = 1;
    assert(queue_pipeline_snapshot(&stream, &src, &corr, NULL, 0) == 0);
    assert(g_snapshot_writer.stage_mask == 3U);
    stream.corrected_q3 = 0; /* Snapshot metadata must stay bound to the captured frame. */
    assert(snapshot_write_job(43) == 0 && saves == 2);
    assert(strstr(saved_paths[1], "corrected_x8_raw16"));
    g_snapshot_writer.pending=0; g_snapshot_writer.busy=1;
    g_snapshot_writer.stage_mask=4U;
    assert(queue_pipeline_snapshot(&stream, &src, &corr, NULL, 0) < 0);
    assert(!g_snapshot_writer.pending && !g_snapshot_writer.busy);
    g_snapshot_writer.busy=1;
    agc.phy_addr[0]+=2; /* Bad metadata for a fixed CPU buffer cannot create another alias. */
    assert(queue_pipeline_snapshot(&stream, &src, &corr, &agc, 0) < 0);
    assert(!g_snapshot_writer.pending && !g_snapshot_writer.busy && maps==2);
    agc.phy_addr[0]-=2;
    stream.corrected_q3 = 1;
    const char *record_tags[]={"original_raw16", "corrected_x8_raw16", "agc_output_raw16"};
    const void *expected[]={packed, corrected, mapped};
    for (int type=0; type<3; ++type) {
        g_raw_recording.active=1; g_raw_recording.type=type;
        g_snapshot_writer.pending=0; g_snapshot_writer.busy=0;
        assert(raw_recording_reserve(0) == (1U << type));
        raw_recording_queue(&stream, &src, &corr, &agc, 0);
        assert(g_snapshot_writer.pending && g_snapshot_writer.busy);
        assert(!memcmp(a, expected[type], sizeof(a)));
        assert(strstr(g_raw_recording.path, record_tags[type]));
    }
    g_snapshot_writer.busy=0; g_snapshot_writer.pending=0;
    stream.corrected_q3 = 0;
    assert(raw_recording_reserve(0)==4U);
    raw_recording_cancel_reservation();
    assert(g_raw_recording.active && !g_snapshot_writer.busy);
    assert(raw_recording_reserve(0)==4U);
    raw_recording_queue(&stream, &src, &corr, NULL, 0);
    assert(!g_raw_recording.active && !g_snapshot_writer.busy);
    /* Original is repaired on the exported copy only. Corrected and AGC
       already came from the final repaired plane. */
    assert(!repairs);
    g_snapshot_writer.busy=1;
    g_snapshot_writer.stage_mask=7U;
    assert(!queue_pipeline_snapshot(&stream, &src, &corr, &agc, 1));
    assert(repairs==1 && *(uint16_t *)a==1234 && !memcmp(input,original,sizeof(input)));
    assert(!memcmp(b,corrected,sizeof(b)) && !memcmp(c,mapped,sizeof(c)));
    for (int type=0; type<3; ++type) {
        g_raw_recording.active=1; g_raw_recording.type=type;
        g_snapshot_writer.pending=0; g_snapshot_writer.busy=0;
        assert(raw_recording_reserve(0)==(1U << type));
        raw_recording_queue(&stream, &src, &corr, &agc, 1);
        assert(repairs==2 && !memcmp(input,original,sizeof(input)));
        if (!type) assert(*(uint16_t *)a==1234);
        else assert(!memcmp(a,expected[type],sizeof(a)));
    }
    puts("PASS: snapshot and recording repair only the Original copy without changing the VCAP source");
    /* Exercise loan rotation with a real worker and all three correction sources.
     * Treat each returned plane as the next DMA destination immediately. */
    uint16_t spare[RAW_SIZE_H][RAW_SIZE_W];
    stream.thermal_lut_source = (RAW_INPUT_SLOT){(UINTPTR)spare, (UINTPTR)spare, (UINTPTR)spare};
    RAW_INPUT_SLOT *sources[] = {&stream.thermal_ffc_out, &stream.thermal_nuc_out, &stream.thermal_tdc_out};
    stream.cap_lease.held = 0;
    for (int path = 0; path < 4; ++path) {
        const int weighted = path & 1;
        stream.corrected_q3 = path >> 1;
        temporal_nr_reset(stream.temporal_nr);
        stream.agc_weighted_worker = agc_weighted_worker_start(RAW_SIZE_W, RAW_SIZE_H);
        assert(stream.agc_weighted_worker);
        uint64_t revision = 0;
        for (int i = 0; i < 9; ++i) {
            RAW_INPUT_SLOT *plane = sources[i%3];
            RAW_INPUT_SLOT old = stream.thermal_lut_source;
            HD_VIDEO_FRAME frame = corr;
            frame.blk = plane->blk;
            frame.phy_addr[0] = plane->pa;
            assert(frame.blk != old.blk);
            uint16_t *pixels = (uint16_t *)plane->va;
            unsigned base = 1000 + i*10;
            for (unsigned j = 0; j < RAW_SIZE_W * RAW_SIZE_H; ++j)
                pixels[j] = stream.corrected_q3 ? 8*(base + j) + j%8 : base + j;
            int status = -1;
            /* Both modes can lend the unfiltered plane even with display history.
             * A held VCAP lease (pending snapshot) forces the copy path. */
            int loan = i % 3 != 2;
            stream.cap_lease.held = !loan;
            int patched = i % 2;
            int reads = from_device, writes = to_device;
            if (patched) {
                assert(liveview_apply_bpr(&stream, &frame) == HD_OK);
                assert(from_device == reads + 1 && to_device == writes + 1);
                assert(to_device_buffer == pixels && to_device_size == RAW_SIZE_W * 2);
            }
            for (int attempt = 0; attempt < 1000; ++attempt) {
                status = liveview_prepare_agc_lut(&stream, &frame, patched, &agc, &slot,
                    &rawall_input, 0, weighted ? &weighted_params : NULL,
                    weighted ? NULL : &histogram_params, &lut);
                assert(status >= 0);
                assert(from_device == reads + 1 + (patched ? 0 : attempt));
                assert(pixels[0] == (patched ? 1234U : stream.corrected_q3 ? 8*base : base));
                if (loan ? plane->blk != frame.blk : (lut && lut->revision > revision)) break;
                nanosleep(&delay,NULL);
            }
            assert(status == (i == 0));
            if (i) { assert(lut && lut->revision > revision); revision = lut->revision; }
            if (loan) {
                assert(stream.thermal_lut_source.blk == frame.blk && stream.thermal_lut_source.va == (UINTPTR)pixels);
                assert(plane->blk == old.blk && plane->pa == old.pa && plane->va == old.va);
                memset((void *)plane->va, 0xff, sizeof spare);
            } else {
                assert(stream.thermal_lut_source.blk == old.blk && plane->blk == frame.blk);
            }
            if (status == 0) {
                uint16_t reference[RAW_SIZE_W*RAW_SIZE_H];
                assert(lut && rawall_input.blk == slot.blk);
                assert(to_device_buffer == scaled && to_device_size == SNAPSHOT_FRAME_BYTES);
                AGC_ISP_PREVIEW preview = {.pixels=reference, .input_q3=stream.corrected_q3};
                assert(!agc_pack_preview(pixels, RAW_SIZE_W*2, RAW_SIZE_W, RAW_SIZE_H,
                                         &lut->tone, &preview));
                assert(!memcmp(reference, scaled, sizeof reference));
            }
        }
        agc_weighted_worker_stop(stream.agc_weighted_worker);
    }
    temporal_nr_destroy(stream.temporal_nr);
    puts("PASS: correction slots rotate safely through startup and ISP Tone preview");
    puts("PASS: BPR and AGC share one correction input sync per frame with both LUT modes");
    puts("PASS: VCAP mapping, cache invalidation and unmap retry, fixed correction and AGC buffers");
    puts("PASS: ISP preview preserves RAW12 export and sync failure stops slot reuse");
    puts("PASS: original, corrected and AGC snapshots and recordings, unavailable AGC and copy failure");
}
'''


def main():
    import firmware as fw
    cc = shutil.which(os.environ.get("CC", "gcc"))
    assert cc
    writer = fw.writer_state()
    writer += '''
static SNAPSHOT_WRITER g_snapshot_writer = {
    .lock=PTHREAD_MUTEX_INITIALIZER, .cond=PTHREAD_COND_INITIALIZER
};
static void snapshot_writer_cancel_request(void) { g_snapshot_writer.busy=0; }
#include "Device/Shutter/shutter.h"
GPIO_SHUTTER_STATE gpio_shutter_get_state(void) { return GPIO_SHUTTER_OPEN; }
static void raw_recording_stop_locked(const char *reason) { (void)reason; g_raw_recording.active=0; }
'''
    selected = (
        """static int repairs;
#include "Correction/BPR/bpr.h"
#undef BPR_RAW_WIDTH
#undef BPR_RAW_HEIGHT
#define BPR_RAW_WIDTH RAW_SIZE_W
#define BPR_RAW_HEIGHT RAW_SIZE_H
BPR_DIRTY_ROWS bpr_apply(volatile uint16_t *dst, unsigned stride) {
    assert(stride == RAW_ACTIVE_W);
    dst[0] = 1234;
    ++repairs;
    return (BPR_DIRTY_ROWS){1,{{0,1}}};
}
""",
        fw.raw_mapping(),
        fw.definitions(fw.pipeline("Buffer/raw_buffer.c"), "raw_cpu_output_frame"),
        fw.definitions(fw.pipeline("Processing/tone_control.c"), "liveview_prepare_agc_lut"),
        fw.definitions(fw.pipeline("Export/raw_transfer.c"), "raw_stage_name"),
        fw.definitions(fw.pipeline("Export/snapshot.c"), "snapshot_write_job", "queue_pipeline_snapshot"),
        fw.definitions(fw.pipeline("Export/recording.c"), "raw_recording_reserve",
                       "raw_recording_cancel_reservation", "raw_recording_queue"),
    )
    env = dict(os.environ)
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env.get("PATH", "")
    with tempfile.TemporaryDirectory(prefix="raw_capture_pipeline_") as directory:
        tmp = Path(directory)
        unit = tmp / "pipeline.c"
        unit.write_text(PREFIX + writer + "\n".join(selected) + MAIN, encoding="utf-8")
        exe = tmp / "pipeline.exe"
        subprocess.run([cc, "-std=c11", "-D__LINUX", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-Wno-sign-compare", "-I", str(ROOT), str(unit),
                        str(ROOT / "Enhancement/AGC/agc_mode.c"),
                        str(ROOT / "Control/Menu/menu_input.c"),
                        str(ROOT / "Enhancement/Noise/nr_worker.c"),
                        str(ROOT / "Enhancement/Noise/Temporal_NR/temporal_nr.c"),
                        str(ROOT / "Enhancement/AGC/agc_histogram_p1_p99.c"),
                        str(ROOT / "Enhancement/AGC/agc_weighted.c"),
                        str(ROOT / "Enhancement/AGC/agc_lut_worker.c"),
                        str(ROOT / "Enhancement/AGC/agc_tone_fit.c"),
                        str(ROOT / "Enhancement/Preview/preview_pack.c"),
                        "-pthread", "-lm", "-o", str(exe)], env=env, check=True)
        subprocess.run([str(exe)], env=env, check=True)


if __name__ == "__main__":
    main()
