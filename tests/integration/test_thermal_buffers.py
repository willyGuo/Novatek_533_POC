"""Exercise the real HDAL pool layout and RAW buffer lifecycle with fault injection."""
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]

HDAL = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef int HD_RESULT;
typedef uint32_t UINT32;
typedef uint64_t UINT64;
typedef uintptr_t UINTPTR, HD_COMMON_MEM_VB_BLK;
typedef int AGC_WEIGHTED_WORKER, AGC_WEIGHTED_TONE, TEMPORAL_NR, NR_WORKER;
typedef struct { unsigned ddr_id, type, blk_size, blk_cnt; } HD_COMMON_MEM_POOL_INFO;
typedef struct { HD_COMMON_MEM_POOL_INFO pool_info[6]; } HD_COMMON_MEM_INIT_CONFIG;
#define HD_OK 0
#define HD_ERR_NG (-1)
#define HD_COMMON_MEM_VB_INVALID_BLK ((UINTPTR)-1)
#define HD_COMMON_MEM_COMMON_POOL 1
#define HD_COMMON_MEM_MEM_TYPE_CACHE 2
#define HD_COMMON_MEM_DMA_TO_DEVICE 3
#define DDR_ID0 0
#define DBGINFO_BUFSIZE() 32
#define VDO_CA_BUF_SIZE(w,h) 4
#define VDO_LA_BUF_SIZE(w,h) 4
#define VDO_RAW_BUFSIZE(w,h,fmt) ((w)*(h)*2U)
#define VDO_YUV_BUFSIZE(w,h,fmt) ((w)*(h)*3U/2U)
#define TDC_TABLE_BYTES 128
#define ATTO640_INPUT_POOL_WIDTH 672U
#define RAW_SIZE_W 8U
#define RAW_SIZE_H 4U
#define RAW_ACTIVE_W RAW_SIZE_W
#define RAW_ACTIVE_H RAW_SIZE_H
'''

MOCK = r'''
enum { OK, GET_NULL, GET_INVALID, PA, MAP_NULL, MAP_INVALID, CACHE, WORKER, HISTORY, NR_UNAVAILABLE };
enum { COUNT = THERMAL_BUFFER_COUNT + RAW_INPUT_SLOT_COUNT, BYTES = RAW_SIZE_W * RAW_SIZE_H * 2 };
static UINT32 memory[COUNT+1][BYTES/sizeof(UINT32)];
static int owned[COUNT+1], mapped[COUNT+1];
static unsigned next, fail_block, fail_stage, unmap_error, release_error, syncs, flushes;
static int worker, history, helper, g_liveview_mirror, mem_error;
static int fails(unsigned stage) { return fail_stage == stage && next == fail_block; }
static int hd_common_mem_init(const HD_COMMON_MEM_INIT_CONFIG *cfg) {
    assert(VCAP_OUTPUT_DEPTH == 3 && COUNT == 16);
    assert(cfg->pool_info[0].blk_cnt == COUNT + 2U + VCAP_OUTPUT_DEPTH);
    assert(cfg->pool_info[0].blk_size == 32 + 4 + 4 + ATTO640_INPUT_POOL_WIDTH * RAW_SIZE_H * 2U);
    assert(cfg->pool_info[1].blk_cnt == 11);
    assert(cfg->pool_info[2].blk_cnt == 5);
    /* Three queued frames, one being scanned out and one being prepared. */
    assert(cfg->pool_info[5].blk_cnt == 5 && cfg->pool_info[5].blk_size == 1280 * 480 * 3 / 2 + 32);
    for (unsigned i = 0; i < 6; ++i) {
        assert(cfg->pool_info[i].type == HD_COMMON_MEM_COMMON_POOL);
        assert(cfg->pool_info[i].ddr_id == DDR_ID0);
    }
    return mem_error;
}
static int hd_common_mem_uninit(void) { return mem_error; }
static UINTPTR hd_common_mem_get_block(int pool, UINT32 size, int ddr) {
    assert(pool == HD_COMMON_MEM_COMMON_POOL && size == BYTES && ddr == DDR_ID0);
    ++next;
    assert(next <= COUNT && !owned[next]);
    if (fails(GET_NULL)) return 0;
    if (fails(GET_INVALID)) return HD_COMMON_MEM_VB_INVALID_BLK;
    owned[next] = 1;
    return next;
}
static UINTPTR hd_common_mem_blk2pa(UINTPTR block) {
    assert(block == next && owned[block]);
    return fails(PA) ? 0 : block * BYTES;
}
static void *hd_common_mem_mmap(int type, UINTPTR pa, UINT32 size) {
    assert(type == HD_COMMON_MEM_MEM_TYPE_CACHE && pa == next * BYTES && size == BYTES);
    if (fails(MAP_NULL)) return NULL;
    if (fails(MAP_INVALID)) return (void *)(UINTPTR)-1;
    mapped[next] = 1;
    return memory[next];
}
static int hd_common_mem_flush_cache(void *va, UINT32 size) {
    assert(va == memory[next] && size == BYTES);
    ++flushes;
    return fails(CACHE) ? -7 : HD_OK;
}
static int hd_common_mem_cache_sync(void *va, UINT32 size, int direction) {
    assert(va == memory[next] && size == RAW_SCALE_PLANE_BYTES);
    assert(direction == HD_COMMON_MEM_DMA_TO_DEVICE);
    ++syncs;
    return fails(CACHE) ? -7 : HD_OK;
}
static int hd_common_mem_munmap(void *va, UINT32 size) {
    unsigned block = (unsigned)(((UINTPTR)va - (UINTPTR)memory) / BYTES);
    assert(block && block <= COUNT && va == memory[block] && mapped[block] && size == BYTES);
    if (unmap_error == block) return -8;
    mapped[block] = 0;
    return HD_OK;
}
static int hd_common_mem_release_block(UINTPTR block) {
    assert(block && block <= COUNT && owned[block] && !mapped[block]);
    if (release_error == block) return -9;
    owned[block] = 0;
    return HD_OK;
}
static AGC_WEIGHTED_WORKER *agc_weighted_worker_start(UINT32 w, UINT32 h) {
    assert(next == COUNT && w == RAW_SIZE_W && h == RAW_SIZE_H && !worker);
    if (fail_stage == WORKER) return NULL;
    worker = 1;
    return &worker;
}
static void agc_weighted_worker_stop(AGC_WEIGHTED_WORKER *p) {
    if (p) { assert(p == &worker && worker); worker = 0; }
}
static TEMPORAL_NR *temporal_nr_create(UINT32 w, UINT32 h) {
    assert(worker && !history && w == RAW_SIZE_W && h == RAW_SIZE_H);
    if (fail_stage == HISTORY) return NULL;
    history = 1;
    return &history;
}
static void temporal_nr_destroy(TEMPORAL_NR *p) {
    assert(!helper);
    if (p) { assert(p == &history && history); history = 0; }
}
static NR_WORKER *nr_worker_start(UINT32 h) {
    assert(worker && history && !helper && h == RAW_SIZE_H);
    if (fail_stage == NR_UNAVAILABLE) return NULL;
    helper = 1;
    return &helper;
}
static void nr_worker_stop(NR_WORKER *p) {
    if (p) { assert(p == &helper && helper && history); helper = 0; }
}
static int raw_cpu_unmap(VIDEO_LIVEVIEW *stream) { (void)stream; return HD_OK; }
'''

CASES = r'''
static void check_clean(VIDEO_LIVEVIEW *stream) {
    THERMAL_BUFFER buffers[COUNT];
    thermal_frame_buffers(stream, buffers);
    for (unsigned i = 0; i < COUNT; ++i) {
        assert(!owned[i+1] && !mapped[i+1]);
        assert(!*buffers[i].blk && !*buffers[i].pa && !*buffers[i].va);
    }
    assert(!worker && !stream->agc_weighted_worker && !history && !stream->temporal_nr);
    assert(!helper && !stream->nr_worker);
}
int main(void) {
    VIDEO_LIVEVIEW stream = {0};
    for (g_liveview_mirror = 0; g_liveview_mirror <= 1; ++g_liveview_mirror) {
        mem_error = -12;
        assert(mem_init() == -12 && mem_exit() == -12);
        mem_error = 0;
        assert(mem_init() == HD_OK && mem_exit() == HD_OK);
    }
    puts("PASS: RAW/YUV pools reserve 21/11 blocks at VCAP depth 3 across mirror changes and preserve SDK errors");
    for (fail_stage = GET_NULL; fail_stage <= CACHE; ++fail_stage) {
        for (fail_block = 1; fail_block <= COUNT; ++fail_block) {
            next = 0;
            assert(init_thermal_frame(&stream) == (fail_stage == CACHE ? -7 : HD_ERR_NG));
            assert(next == fail_block && exit_thermal_frame(&stream) == HD_OK);
            check_clean(&stream);
        }
    }
    for (fail_stage = WORKER; fail_stage <= HISTORY; ++fail_stage) {
        next = 0;
        assert(init_thermal_frame(&stream) == HD_ERR_NG && exit_thermal_frame(&stream) == HD_OK);
        check_clean(&stream);
    }
    puts("PASS: partial block, address, map, cache and worker-start failures unwind exactly once");
    fail_stage = NR_UNAVAILABLE;
    next = 0;
    assert(init_thermal_frame(&stream) == HD_OK && !stream.nr_worker && history);
    assert(exit_thermal_frame(&stream) == HD_OK);
    check_clean(&stream);
    fail_stage = OK;
    next = syncs = flushes = 0;
    memset(memory, 0xab, sizeof(memory));
    assert(init_thermal_frame(&stream) == HD_OK && worker && history && helper);
    assert(next == COUNT && syncs == 1 && flushes == COUNT-1);
    for (unsigned i = 0; i < BYTES/sizeof(UINT32); ++i) {
        assert(((UINT32 *)stream.thermal_k_frame_va)[i] == ((NUC_GAIN_ONE << 16) | NUC_GAIN_ONE));
        assert(((UINT32 *)stream.thermal_nuc_ffc_minus_va)[i] == 0);
        for (unsigned s = 0; s < RAW_INPUT_SLOT_COUNT; ++s)
            assert(((UINT32 *)stream.raw_input_slots[s].va)[i] == 0);
    }
    for (unsigned i = 0; i < RAW_SCALE_PLANE_BYTES; ++i)
        assert(((uint8_t *)stream.thermal_raw_scale_va)[i] == 16);
    stream.raw_input_count = 1;
    assert(exit_thermal_frame(&stream) == HD_ERR_NG && worker && history && helper && mapped[1]);
    stream.raw_input_count = 0;
    unmap_error = stream.thermal_nuc_ffc_minus_blk;
    assert(exit_thermal_frame(&stream) == -8 && mapped[unmap_error] && owned[unmap_error]);
    release_error = unmap_error;
    unmap_error = 0;
    assert(exit_thermal_frame(&stream) == -9 && !mapped[release_error] && owned[release_error]);
    release_error = 0;
    assert(exit_thermal_frame(&stream) == HD_OK && exit_thermal_frame(&stream) == HD_OK);
    check_clean(&stream);
    puts("PASS: unity K, scale plane, staging slots, cache modes and release retries");
}
'''


def main():
    import firmware as fw
    cc = shutil.which(os.environ.get("CC", "gcc"))
    assert cc
    env = dict(os.environ)
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env.get("PATH", "")
    source = fw.pipeline("liveview_internal.h")
    headers = source + (ROOT / "Correction/NUC/nuc.h").read_text(encoding="utf-8")
    headers += (ROOT / "ISP/VPE/vpe_mirror.h").read_text(encoding="utf-8")
    headers += fw.pipeline("Processing/test_pattern.h")
    macros = re.findall(r"^#define (?:VCAP_OUTPUT_DEPTH|THERMAL_BUFFER_COUNT|RAW_INPUT_SLOT_COUNT|RAW_SCALE_PLANE_BYTES|"
                        r"VPE_MIRROR_BUFFER_COUNT|DISPLAY_TEST_PATTERN_BUFFER_COUNT|NUC_GAIN_SHIFT|NUC_GAIN_ONE)\s+.+$", headers, re.M)
    slot = re.search(r"typedef struct \{[^{}]*\} RAW_INPUT_SLOT;", source)
    assert slot and len(macros) == 8
    fields = source[source.index("RAW_INPUT_SLOT raw_input_slots["):source.index("} VIDEO_LIVEVIEW;")]
    video = "typedef struct {\n" + fields.replace("UVC_OUTPUT uvc_output;", "") + "} VIDEO_LIVEVIEW;\n"
    # The two real buffer implementations run with the allocation and error mocks above.
    pool = re.search(r"#define VCAP_BLOCK_BYTES .+?(?=\n\n)", source, re.S)[0] + "\n"
    pool += re.sub(r'^#include .+$', '', fw.pipeline("Buffer/buffer_pool.c"), flags=re.M)
    frames = re.sub(r'^#include .+$', '', fw.pipeline("Buffer/thermal_buffer.c"), flags=re.M)
    code = "\n".join([HDAL, fw.pipeline("Output/DSI/mipi_format.h"), *macros, slot.group(), video, MOCK, pool, frames, CASES])
    with tempfile.TemporaryDirectory(prefix="thermal_buffers_") as tmp:
        unit = Path(tmp) / "thermal_buffers.c"
        unit.write_text(code, encoding="utf-8")
        exe = unit.with_suffix(".exe")
        subprocess.run([cc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", str(unit), "-o", str(exe)],
                       env=env, check=True)
        subprocess.run([str(exe)], env=env, check=True, timeout=10)


if __name__ == "__main__":
    main()
