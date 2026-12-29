"""Run the capture bridge, rolling temperature and VCAP lease against synthetic ATTO640 rows."""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
HDAL = r"""
#pragma once
#include <stdint.h>
typedef uint32_t UINT32;
typedef int32_t INT32;
typedef uintptr_t UINTPTR;
typedef int HD_RESULT, HD_PATH_ID;
typedef struct {
    struct { unsigned w,h; } dim;
    UINTPTR blk, phy_addr[1];
    unsigned pw[1], ph[1], loff[1];
} HD_VIDEO_FRAME;
#define HD_OK 0
#define HD_ERR_NG -1
#define HD_COMMON_MEM_MEM_TYPE_NONCACHE 2
"""

TEST = r"""
#include "hdal.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include "Pipeline/Buffer/frame_lease.h"

enum { HEIGHT = 480, HEADER = 64, CAP = HEADER + 672 * HEIGHT * 2 };
static _Alignas(64) uint8_t block[CAP], copy[CAP];
static int nmaps, nunmaps, fail_map, fail_unmap, released, fault;
static uint64_t now_ms = 10000;
static int tick(int type, struct timespec *t) {
    assert(type == CLOCK_MONOTONIC);
    t->tv_sec = now_ms / 1000;
    t->tv_nsec = (now_ms % 1000) * 1000000;
    return 0;
}
#define clock_gettime tick
static UINTPTR hd_common_mem_blk2pa(UINTPTR blk) {
    assert(blk == 42);
    return (UINTPTR)block;
}
static void *hd_common_mem_mmap(int kind, UINTPTR pa, UINT32 bytes) {
    assert(kind == HD_COMMON_MEM_MEM_TYPE_NONCACHE && pa == (UINTPTR)block && bytes <= CAP);
    ++nmaps;
    return fail_map ? (void *)-1 : block;
}
static int hd_common_mem_munmap(void *va, UINT32 bytes) {
    assert(va == block && bytes <= CAP);
    ++nunmaps;
    return fail_unmap ? -1 : 0;
}
#include "Device/SensorTemp/vtemp_d.c"
#include "Pipeline/Input/atto640_input.c"
#define VCAP_BLOCK_BYTES CAP
typedef struct { FRAME_LEASE cap_lease; HD_PATH_ID cap_path; } VIDEO_LIVEVIEW;
static HD_VIDEO_FRAME source;
static int hd_videocap_pull_out_buf(int path, HD_VIDEO_FRAME *f, int wait_ms) {
    assert(path == 7 && wait_ms == 100);
    *f = source;
    return 0;
}
static int hd_videocap_release_out_buf(int path, HD_VIDEO_FRAME *f) {
    assert(path == 7 && !memcmp(f, &source, sizeof(*f)));
    released++;
    return 0;
}
static void liveview_request_fault_stop(VIDEO_LIVEVIEW *s, int reason) {
    assert(s && !reason);
    fault++;
}
/* INSERT_PULL */
static void prepare(unsigned stride, unsigned code) {
    memset(block, 0xee, sizeof(block));
    source = (HD_VIDEO_FRAME){.dim = {648, HEIGHT}, .blk = 42,
        .phy_addr = {(UINTPTR)(block + HEADER)}, .pw = {648}, .ph = {HEIGHT}, .loff = {stride}};
    for (unsigned y = 0; y < HEIGHT; ++y) {
        uint16_t *row = (uint16_t *)(block + HEADER + y * stride);
        for (unsigned x = 0; x < 640; ++x) row[x] = (x + y) % 4096;
        for (unsigned x = 640; x < 644; ++x) row[x] = 321;
        for (unsigned x = 644; x < 648; ++x)
            row[x] = y < 48 ? 1 : y >= 432 ? 4094 : code;
    }
    memcpy(copy, block, sizeof(block));
}
static VIDEO_LIVEVIEW stream = {.cap_path = 7};
static void take(unsigned stride) {
    HD_VIDEO_FRAME view;
    assert(liveview_cap_pull(&stream, &view, 100) == HD_OK);
    assert(view.dim.w == 640 && view.pw[0] == 640 && view.loff[0] == stride);
    assert(view.phy_addr[0] == source.phy_addr[0] && !memcmp(copy, block, sizeof(block)));
    assert(liveview_cap_release(&stream) == HD_OK);
    now_ms += 16;
}
int main(void) {
    VTEMP_D_READING r;
    assert(vtemp_d_read(&r) != 0);
    prepare(1344, 2800);
    source.loff[0] = 672;  /* pixel units */
    for (int i = 0; i < 3; ++i) take(1344);
    assert(vtemp_d_read(&r) != 0);
    take(1344);
    assert(!vtemp_d_read(&r) && r.frames == 4 && r.age_ms == 16);
    assert(fabs(r.celsius - 49.218) < 0.0001);
    prepare(1344, 2900);
    for (int i = 0; i < 30; ++i) take(1344);
    assert(!vtemp_d_read(&r) && r.frames == 30 && nmaps == 1 && released == 34);
    assert(fabs(r.celsius - 38.274) < 0.0001);
    now_ms += 984;
    assert(vtemp_d_read(&r) != 0);
    fail_unmap = 1;
    assert(atto640_input_stop() == HD_ERR_NG && nunmaps == 1);
    fail_unmap = 0;
    assert(!atto640_input_stop() && !atto640_input_stop() && nunmaps == 2);

    prepare(1296, 2800);
    fail_map = 1;
    for (int i = 0; i < 5; ++i) take(1296);
    assert(vtemp_d_read(&r) != 0);
    fail_map = 0;
    for (int i = 0; i < 4; ++i) take(1296);
    assert(!vtemp_d_read(&r) && fabs(r.celsius - 49.218) < 0.0001);
    assert(!atto640_input_stop() && vtemp_d_read(&r) != 0);

    /* Half of the valid readings are one code higher, and one invalid
       sample per row is excluded. The fractional half code must survive. */
    for (unsigned y = 0; y < HEIGHT; ++y) {
        uint16_t *row = (uint16_t *)(block + HEADER + y * 1296);
        row[644] = 4096;
        row[645] = 2800;
        row[646] = 2801;
        row[647] = 2800 + y % 2;
    }
    memcpy(copy, block, sizeof(block));
    for (int i = 0; i < 4; ++i) take(1296);
    assert(!vtemp_d_read(&r) && fabs(r.celsius - (355.65 - 0.10944*2800.5)) < 0.0001);
    assert(!atto640_input_stop());

    for (unsigned i = 0; i < 3; ++i) {
        memset(block, i == 0 ? 255 : 0, sizeof(block));
        if (i == 2)
            for (unsigned j = 0; j < CAP; j += 2) { block[j] = 255; block[j+1] = 15; }
        memcpy(copy, block, sizeof(block));
        for (int j = 0; j < 5; ++j) take(1296);
        assert(vtemp_d_read(&r) != 0);
    }
    assert(!atto640_input_stop());
    int old_maps = nmaps;
    prepare(1296, 2800);
    source.dim.w = 640; /* a legacy driver with padding must not be sampled */
    for (int i = 0; i < 5; ++i) take(1296);
    assert(vtemp_d_read(&r) != 0 && nmaps == old_maps);
    HD_VIDEO_FRAME invalid;
    source.dim.w = 648;
    source.loff[0] = 1280;
    int old_released = released;
    assert(liveview_cap_pull(&stream, &invalid, 100) == HD_ERR_NG);
    assert(fault == 1 && released == old_released+1 && !stream.cap_lease.held);
    source.loff[0] = 1344;
    source.phy_addr[0] += 4;
    assert(liveview_cap_pull(&stream, &invalid, 100) == HD_ERR_NG);
    assert(fault == 2 && !stream.cap_lease.held && nmaps == old_maps);
    puts("PASS: VTEMP_D tail, Q4, expiry, 640/648 receiver, padded rows, mapping, lease and Stop retry");
}
"""


def main():
    import firmware as fw
    src = fw.pipeline("Processing/raw_pipeline.c")
    pull = ('HD_RESULT liveview_cap_release(VIDEO_LIVEVIEW *stream);\n' +
            fw.definitions(fw.pipeline("Input/video_capture.c"), "liveview_cap_pull", "liveview_cap_release"))
    assert (src.index("liveview_cap_pull(p_stream0") < src.index("liveview_output_idle(p_stream0, raw_ticket)")
            < src.index("liveview_vcap_rate_skip(rate,"))
    init = (ROOT / "Driver/S10_SysInit2").read_text(encoding="utf-8")
    assert "modprobe nvt_sen_atto640 sen_cfg_path=/mnt/app/sensor/sen_atto640_533.cfg" in init
    assert "vt648_rx" not in init
    assert "vt648_rx" not in (ROOT / "Driver/Sensor/ATTO640/sen_atto640.c").read_text(encoding="utf-8")
    makefile = (ROOT / "Makefile").read_text(encoding="utf-8")
    assert "Pipeline/Input/atto640_input.c" in makefile and "Device/SensorTemp/vtemp_d.c" in makefile
    with tempfile.TemporaryDirectory(prefix="nt533_vtemp_") as temp:
        tmp = Path(temp)
        (tmp / "hdal.h").write_text(HDAL, encoding="utf-8")
        (tmp / "test.c").write_text(TEST.replace("/* INSERT_PULL */", pull), encoding="utf-8")
        cc = shutil.which(os.environ.get("CC", "gcc"))
        assert cc
        env = dict(os.environ, PATH=str(Path(cc).parent) + os.pathsep + os.environ["PATH"])
        exe = tmp / "test.exe"
        subprocess.run([cc, "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror", "-I", str(tmp),
                        "-I", str(ROOT), str(tmp / "test.c"), "-pthread", "-lm", "-o", str(exe)],
                       env=env, check=True)
        subprocess.run([str(exe)], env=env, check=True, timeout=10)


if __name__ == "__main__":
    main()
