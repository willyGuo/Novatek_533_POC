"""Exercise real mapped DNS and snapshot/recording dispatch with host HDAL mocks."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

from raw_denoise_sources import RAW_DENOISE_SOURCES

ROOT = Path(__file__).resolve().parents[1]


def section(source, start, end):
    a = source.index(start)
    return source[a:source.index(end, a)]


PREFIX = r'''
#define RAW_STAGE_BEGIN(name) ((void)0)
#define RAW_STAGE_RECORD(stream, stage, start) ((void)0)
#include <assert.h>
#include <limits.h>
#include <inttypes.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include "Pipeline/command/virtual_com.h"
#include "Enhancement/Denoise/raw_temporal_denoise.h"
#include "Enhancement/AGC/agc_histogram_p1_p99.h"
#include "Enhancement/AGC/agc_weighted.h"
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
    UINTPTR raw_source_blk,raw_source_pa,raw_source_va;
    HD_VIDEO_FRAME raw_source_vcap;
    UINTPTR thermal_dns_out_blk, thermal_dns_out_pa, thermal_dns_out_va;
    UINTPTR thermal_agc_histogram_p1_p99_out_blk, thermal_agc_histogram_p1_p99_out_pa,
        thermal_agc_histogram_p1_p99_out_va;
    UINTPTR thermal_ffc_out_blk, thermal_ffc_out_pa, thermal_ffc_out_va;
    UINTPTR thermal_nuc_out_blk, thermal_nuc_out_pa, thermal_nuc_out_va;
    UINTPTR thermal_tdc_out_blk, thermal_tdc_out_pa, thermal_tdc_out_va;
    UINTPTR raw_read_map_va;
    UINT32 raw_read_map_size;
    AGC_HISTOGRAM_P1_P99_STATE agc_histogram_p1_p99_state;
    AGC_WEIGHTED_WORKSPACE *agc_weighted_workspace;
    uint32_t *agc_histogram_p1_p99_workspace;
    unsigned weighted_history_generation;
    RAW_TEMPORAL_DENOISE_STATE raw_temporal;
} VIDEO_LIVEVIEW;
static unsigned g_weighted_history_generation;
static int maps, unmaps, from_device, fail_map, fail_unmap, fail_cache;
static int saves;
static char saved_paths[4][180];
static const unsigned char *saved_buffers[4];
static UINTPTR hd_common_mem_blk2pa(UINTPTR blk) { return blk; }
static void *hd_common_mem_mmap(int type, UINTPTR pa, UINT32 size) {
    (void)type; assert(size); maps++; return fail_map ? NULL : (void *)pa;
}
static HD_RESULT hd_common_mem_cache_sync(void *va, UINT32 size, int direction) {
    assert(va && size && direction==HD_COMMON_MEM_DMA_FROM_DEVICE);
    ++from_device;
    return fail_cache ? -7 : HD_OK;
}
static int hd_common_mem_munmap(void *va, UINT32 size) {
    assert(va && size); unmaps++; return fail_unmap ? -1 : HD_OK;
}
static UINT64 liveview_get_time_ms(void) { return 33; }
static int snapshot_get_next_id(UINT32 *id) { *id = 42; return 0; }
int virtual_com_raw(uint32_t req,uint32_t session,uint32_t link,const char *kind,
 const char *stage,const char *path,uint64_t index,uint64_t timestamp,
 const unsigned char *buf,size_t size,unsigned w,unsigned h,int allow_retry) {
    (void)req;(void)session;(void)link;(void)kind;(void)stage;(void)index;(void)timestamp;
    assert(!allow_retry);
    assert(w==RAW_ACTIVE_W && h==RAW_ACTIVE_H);
    assert(size == SNAPSHOT_FRAME_BYTES && saves < 4);
    snprintf(saved_paths[saves], sizeof(saved_paths[saves]), "%s", path);
    saved_buffers[saves++] = buf;
    return 0;
}
'''

MAIN = r'''
int main(void) {
    uint16_t input[RAW_SIZE_H + 1][RAW_SIZE_W + 2];
    uint16_t original[RAW_SIZE_H + 1][RAW_SIZE_W + 2];
    uint16_t output[RAW_SIZE_H][RAW_SIZE_W];
    VIDEO_LIVEVIEW stream = {0};
    HD_VIDEO_FRAME src = {0}, dns = {0}, agc = {0};
    RAW_TEMPORAL_DENOISE_PARAMS params = RAW_TEMPORAL_DENOISE_DEFAULTS;
    memset(input, 0x9c, sizeof(input));
    for (UINT32 y = 0; y < RAW_SIZE_H; ++y)
        for (UINT32 x = 0; x < RAW_SIZE_W; ++x)
            input[y+1][x] = (uint16_t)(3900 + y * 20 + x * 3);
    input[3][3] = 7000; /* Corrected UINT16 must not be clipped to RAW12. */
    memcpy(original, input, sizeof(input));
    src.dim.w = RAW_SIZE_W; src.dim.h = RAW_SIZE_H;
    src.blk = (UINTPTR)input; src.phy_addr[0] = (UINTPTR)&input[1][0];
    src.loff[0] = sizeof(input[0]); src.ph[0] = RAW_SIZE_H; src.timestamp = 33000;
    stream.thermal_dns_out_blk = stream.thermal_dns_out_pa =
        stream.thermal_dns_out_va = (UINTPTR)output;
    params.spatial_enable = 1;
    assert(liveview_apply_raw_denoise(&stream, &src, &dns, &params) == 2);
    assert(maps == 1 && unmaps == 1 && from_device == 1);
    assert(!memcmp(original, input, sizeof(input)));
    assert(dns.phy_addr[0] == (UINTPTR)output && dns.blk == (UINTPTR)output);
    assert(dns.loff[0] == RAW_SIZE_W*2 && dns.ph[0] == RAW_SIZE_H);
    assert(dns.timestamp == src.timestamp);
    for (int y = 0; y < (int)RAW_SIZE_H; ++y) {
        for (int x = 0; x < (int)RAW_SIZE_W; ++x) {
            uint32_t sum = 0;
            for (int dy = -1; dy <= 1; ++dy)
                for (int dx = -1; dx <= 1; ++dx) {
                    int cy = y+dy < 0 ? 0 : y+dy >= (int)RAW_SIZE_H ? RAW_SIZE_H-1 : y+dy;
                    int cx = x+dx < 0 ? 0 : x+dx >= (int)RAW_SIZE_W ? RAW_SIZE_W-1 : x+dx;
                    sum += input[cy+1][cx];
                }
            assert(output[y][x] == (((sum*256U+4U)/9U+128U)/256U));
        }
    }
    fail_map = 1;
    assert(liveview_apply_raw_denoise(&stream, &src, &dns, &params) < 0);
    fail_map = 0; fail_cache = 1;
    assert(liveview_apply_raw_denoise(&stream, &src, &dns, &params) < 0);
    assert(!stream.raw_read_map_va);
    fail_cache = 0; fail_unmap = 1;
    assert(liveview_apply_raw_denoise(&stream, &src, &dns, &params) < 0);
    assert(stream.raw_read_map_va==(UINTPTR)input);
    fail_unmap = 0;
    params.spatial_enable = 0;
    memset(output, 0xa5, sizeof(output)); memset(&dns, 0, sizeof(dns));
    assert(liveview_apply_raw_denoise(&stream, &src, &dns, &params) == 0);
    assert(output[0][0] == 0xa5a5 && dns.phy_addr[0] == 0);
    assert(!stream.raw_read_map_va);
    raw_temporal_denoise_destroy(&stream.raw_temporal);

    unsigned char a[SNAPSHOT_FRAME_BYTES], b[SNAPSHOT_FRAME_BYTES];
    unsigned char c[SNAPSHOT_FRAME_BYTES], d[SNAPSHOT_FRAME_BYTES];
    g_snapshot_writer.input_buffer=a; g_snapshot_writer.corrected_buffer=b;
    g_snapshot_writer.agc_output_buffer=c; g_snapshot_writer.dns_buffer=d;
    g_snapshot_writer.thread_created=1; g_snapshot_writer.busy=1; g_snapshot_writer.stage_mask=15;
    uint16_t corrected[RAW_SIZE_H][RAW_SIZE_W], mapped[RAW_SIZE_H][RAW_SIZE_W];
    HD_VIDEO_FRAME corr=src;
    memset(corrected, 0x11, sizeof(corrected)); memset(mapped, 0x33, sizeof(mapped));
    memset(output, 0x22, sizeof(output));
    corr.blk=corr.phy_addr[0]=(UINTPTR)corrected; corr.loff[0]=RAW_SIZE_W*2;
    stream.thermal_ffc_out_blk=stream.thermal_ffc_out_pa=stream.thermal_ffc_out_va=(UINTPTR)corrected;
    dns=corr; dns.blk=dns.phy_addr[0]=(UINTPTR)output;
    stream.thermal_agc_histogram_p1_p99_out_blk=stream.thermal_agc_histogram_p1_p99_out_pa=
        stream.thermal_agc_histogram_p1_p99_out_va=(UINTPTR)mapped;
    uint32_t hist[4096]; uint16_t lo, hi;
    AGC_WEIGHTED_WORKSPACE weighted={0};
    stream.agc_histogram_p1_p99_workspace=hist; stream.agc_weighted_workspace=&weighted;
    maps=unmaps=from_device=0;
    assert(liveview_apply_agc_histogram_p1_p99(&stream,&dns,&agc,&lo,&hi)==1);
    assert(lo==4095 && hi==4095 && mapped[0][0]==4095);
    assert(liveview_apply_agc_weighted(&stream,&dns,&agc)==0);
    assert(agc.phy_addr[0]==(UINTPTR)mapped && agc.timestamp==dns.timestamp);
    assert(!maps && !unmaps && !from_device); /* Both AGCs consume CPU-owned DNS via its existing VA. */
    agc_weighted_workspace_release(&weighted);
    memset(mapped, 0x33, sizeof(mapped));
    assert(queue_pipeline_snapshot(&stream, &src, &corr, 0, &agc, 1, &dns) == 0);
    assert(maps==1 && unmaps==1 && from_device==2); /* Only VCAP maps; VCAP/FFC are invalidated. */
    assert(g_snapshot_writer.has_dns && g_snapshot_writer.has_agc_output);
    assert(!memcmp(b, corrected, sizeof(b)) && !memcmp(c, mapped, sizeof(c)));
    assert(!memcmp(d, output, sizeof(d)) && memcmp(b, d, sizeof(b)));
    assert(snapshot_write_job(42, 0, 1, 1) == 0 && saves == 4);
    assert(strstr(saved_paths[1], "corrected_raw16"));
    assert(strstr(saved_paths[3], "post_denoise_raw16"));
    assert(saved_buffers[1] == b && saved_buffers[3] == d);
    saves=0; g_snapshot_writer.pending=0; g_snapshot_writer.busy=1;
    assert(queue_pipeline_snapshot(&stream, &src, &corr, 0, NULL, 0, NULL) == 0);
    assert(!g_snapshot_writer.has_dns && !g_snapshot_writer.has_agc_output);
    assert(snapshot_write_job(43, 0, 0, 0) == 0 && saves == 2);
    g_snapshot_writer.pending=0; g_snapshot_writer.busy=1;
    dns.phy_addr[0]+=2; /* Bad metadata for a fixed CPU buffer cannot create another alias. */
    assert(queue_pipeline_snapshot(&stream, &src, &corr, 0, NULL, 0, &dns) < 0);
    assert(!g_snapshot_writer.pending && !g_snapshot_writer.busy);
    dns.phy_addr[0]-=2;
    for (int type=0; type<4; ++type) {
        const unsigned char *expected = type==0 ? (unsigned char *)&input[1][0] :
            type==1 ? (unsigned char *)corrected : type==2 ? (unsigned char *)mapped : (unsigned char *)output;
        g_raw_recording.active=1; g_raw_recording.type=type;
        g_snapshot_writer.pending=0; g_snapshot_writer.busy=0;
        raw_recording_queue(&stream, &src, &corr, &agc, &dns);
        assert(g_snapshot_writer.pending && g_snapshot_writer.busy);
        assert(!memcmp(a, expected, RAW_SIZE_W*2));
        if (type==3) assert(strstr(g_raw_recording.path, "post_denoise_raw16"));
    }
    g_snapshot_writer.busy=0; g_snapshot_writer.pending=0;
    raw_recording_queue(&stream, &src, &corr, &agc, NULL);
    assert(!g_raw_recording.active && !g_snapshot_writer.busy);
    puts("PASS: VCAP map/invalidate and retained unmap retry; DNS to both AGCs uses existing VA without cache sync");
    puts("PASS: independent Corrected/DNS/AGC snapshots, disabled DNS, copy failure and four recording stages");
}
'''


def main():
    cc = shutil.which(os.environ.get("CC", "gcc"))
    assert cc
    source = (ROOT / "Pipeline/liveview.c").read_text(encoding="utf-8")
    writer = section(source, "typedef struct {\n\tpthread_t thread_id;", "static LIVEVIEW_CONTEXT g_liveview;")
    writer += '''
static SNAPSHOT_WRITER g_snapshot_writer = {
    .lock=PTHREAD_MUTEX_INITIALIZER, .cond=PTHREAD_COND_INITIALIZER
};
static void snapshot_writer_cancel_request(void) { g_snapshot_writer.busy=0; }
#include "Driver/GPIO/gpio_control.h"
GPIO_SHUTTER_STATE gpio_shutter_get_state(void) { return GPIO_SHUTTER_OPEN; }
static void raw_recording_check_limit_locked(void) {}
static void raw_recording_stop_locked(const char *reason) { (void)reason; g_raw_recording.active=0; }
'''
    selected = (
        section(source, "typedef struct {\n\tconst uint16_t *data;", "static int save_y8_diagnostic_buffer("),
        section(source, "static void raw_cpu_output_frame(", "/* Protected by g_raw_input_lock"),
        section(source, "static const char *raw_stage_name(", "static void raw_recording_stop_locked"),
        section(source, "static int queue_pipeline_snapshot(", "static int copy_videoframe_raw"),
        section(source, "static void raw_recording_queue(", "static void record_event_json"),
    )
    env = dict(os.environ)
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env.get("PATH", "")
    with tempfile.TemporaryDirectory(prefix="dns_pipeline_") as directory:
        tmp = Path(directory)
        unit = tmp / "pipeline.c"
        unit.write_text(PREFIX + writer + "\n".join(selected) + MAIN, encoding="utf-8")
        exe = tmp / "pipeline.exe"
        subprocess.run([cc, "-std=c11", "-D__LINUX", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-Wno-sign-compare", "-I", str(ROOT), str(unit), *RAW_DENOISE_SOURCES,
                        str(ROOT / "Enhancement/AGC/agc_mode.c"),
                        str(ROOT / "Enhancement/AGC/agc_histogram_p1_p99.c"),
                        str(ROOT / "Enhancement/AGC/agc_weighted.c"),
                        "-pthread", "-lm", "-o", str(exe)], env=env, check=True)
        subprocess.run([str(exe)], env=env, check=True)


if __name__ == "__main__":
    main()
