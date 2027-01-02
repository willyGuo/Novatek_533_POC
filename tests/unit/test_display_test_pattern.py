"""Test shared NV12 patterns, immutable leases and allocation failure with mock HDAL."""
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
typedef int HD_RESULT;
typedef unsigned HD_COMMON_MEM_VB_BLK;
typedef uintptr_t UINTPTR;
typedef uint8_t UINT8;
enum { HD_OK = 0, HD_ERR_NG = -1, DDR_ID0 = 0, HD_COMMON_MEM_COMMON_POOL = 1,
       HD_COMMON_MEM_MEM_TYPE_CACHE, HD_VIDEO_PXLFMT_YUV420 };
#define HD_COMMON_MEM_VB_INVALID_BLK UINT32_MAX
#define MAKEFOURCC(a,b,c,d) ((a) | ((b) << 8) | ((c) << 16) | ((d) << 24))
typedef struct {
    unsigned sign, ddr_id, pxlfmt;
    struct { unsigned w, h; } dim;
    unsigned pw[2], ph[2], loff[2], blk;
    UINTPTR phy_addr[2];
} HD_VIDEO_FRAME;
#endif
"""

CASES = r"""
#include <assert.h>
#include <stddef.h>
#include <stdio.h>
#include "Pipeline/Processing/test_pattern.h"

enum { Y_BYTES = 640 * 480, FRAME_BYTES = Y_BYTES * 3 / 2, FIRST_BLOCK = 21, SLOT_COUNT = DISPLAY_TEST_PATTERN_BUFFER_COUNT };
typedef struct {
    int owned, mapped, flushed;
    UINT8 pixels[FRAME_BYTES];
} MOCK_BLOCK;
static MOCK_BLOCK blocks[SLOT_COUNT];
static int flush_error, release_error;

static HD_COMMON_MEM_VB_BLK hd_common_mem_get_block(int pool, unsigned bytes, int ddr)
{
    assert(pool == HD_COMMON_MEM_COMMON_POOL && bytes == FRAME_BYTES && ddr == DDR_ID0);
    for (unsigned i = 0; i < SLOT_COUNT; ++i) {
        if (!blocks[i].owned) {
            assert(!blocks[i].mapped);
            blocks[i].owned = 1;
            blocks[i].flushed = 0;
            return FIRST_BLOCK + i;
        }
    }
    return HD_COMMON_MEM_VB_INVALID_BLK;
}

static UINTPTR hd_common_mem_blk2pa(HD_COMMON_MEM_VB_BLK block)
{
    return (UINTPTR)blocks[block - FIRST_BLOCK].pixels;
}

static void *hd_common_mem_mmap(int type, UINTPTR pa, unsigned bytes)
{
    assert(type == HD_COMMON_MEM_MEM_TYPE_CACHE && bytes == FRAME_BYTES);
    for (unsigned i = 0; i < SLOT_COUNT; ++i) {
        if (pa != (UINTPTR)blocks[i].pixels) continue;
        assert(blocks[i].owned && !blocks[i].mapped);
        blocks[i].mapped = 1;
        return blocks[i].pixels;
    }
    assert(0);
    return NULL;
}

static HD_RESULT hd_common_mem_flush_cache(void *pixels, unsigned bytes)
{
    assert(bytes == FRAME_BYTES);
    MOCK_BLOCK *block = (MOCK_BLOCK *)((UINT8 *)pixels - offsetof(MOCK_BLOCK, pixels));
    assert(block->owned && block->mapped);
    if (flush_error) return flush_error;
    block->flushed = 1;
    return HD_OK;
}

static HD_RESULT hd_common_mem_munmap(void *pixels, unsigned bytes)
{
    assert(bytes == FRAME_BYTES);
    MOCK_BLOCK *block = (MOCK_BLOCK *)((UINT8 *)pixels - offsetof(MOCK_BLOCK, pixels));
    assert(block->owned && block->mapped);
    block->mapped = 0;
    return HD_OK;
}

static HD_RESULT hd_common_mem_release_block(HD_COMMON_MEM_VB_BLK block)
{
    MOCK_BLOCK *slot = &blocks[block - FIRST_BLOCK];
    assert(slot->owned && !slot->mapped);
    if (release_error) return release_error;
    slot->owned = 0;
    return HD_OK;
}


#include "Pipeline/Processing/test_pattern.c"

static int running, control_locked, raw_source, cfg_writes, source_changes;
void output_route_video_changed(void) { ++source_changes; }
static const char *cfg_failure;
void liveview_control_lock(void) { assert(!control_locked); control_locked = 1; }
void liveview_control_unlock(void) { assert(control_locked); control_locked = 0; }
int liveview_is_running(void) { return running; }
int app_config_get_int(const char *key, int *value)
{
    assert(control_locked && !strcmp(key, "mipi_source"));
    *value = raw_source;
    return 0;
}
int app_config_set_remote(const char *key, const char *value, OUTPUT_ERROR *error)
{
    assert(control_locked && !strcmp(key, "mipi_source") && !strcmp(value, "0"));
    assert(raw_source && !display_test_pattern_get() && display_test_pattern_active());
    HD_VIDEO_FRAME frame;
    assert(display_test_pattern_acquire(&frame) == DISPLAY_PATTERN_PENDING);
    ++cfg_writes;
    if (cfg_failure) {
        error->code = cfg_failure;
        return -1;
    }
    raw_source = 0;
    liveview_clear_test_pattern();
    assert(display_test_pattern_acquire(&frame) == DISPLAY_PATTERN_PENDING);
    return 0;
}

static void check_pixels(const HD_VIDEO_FRAME *frame, unsigned id)
{
    /* FNV-1a fingerprints of the ten original 640x480 luma planes. */
    static const uint32_t luma[] = {
        0x244c4bc5U, 0x9812e5c5U, 0x9e0b15c5U, 0x6b43f5c5U, 0x8d0f0dc5U,
        0x8febedc5U, 0xdfd205c5U, 0xc85fe5c5U, 0x070f83c5U, 0x0f934d45U
    };
    assert(frame->blk >= FIRST_BLOCK && frame->blk < FIRST_BLOCK + SLOT_COUNT);
    const MOCK_BLOCK *block = &blocks[frame->blk - FIRST_BLOCK];
    assert(block->owned && block->flushed);
    assert(frame->sign == MAKEFOURCC('V','F','R','M') && frame->ddr_id == DDR_ID0);
    assert(frame->pxlfmt == HD_VIDEO_PXLFMT_YUV420);
    assert(frame->dim.w == 640 && frame->dim.h == 480);
    assert(frame->pw[0] == 640 && frame->pw[1] == 640);
    assert(frame->ph[0] == 480 && frame->ph[1] == 240);
    assert(frame->loff[0] == 640 && frame->loff[1] == 640);
    assert(frame->phy_addr[0] == (UINTPTR)block->pixels);
    assert(frame->phy_addr[1] == frame->phy_addr[0] + Y_BYTES);
    uint32_t checksum = 2166136261U;
    for (unsigned i = 0; i < Y_BYTES; ++i)
        checksum = (checksum ^ block->pixels[i]) * 16777619U;
    assert(checksum == luma[id - 1]);
    for (unsigned i = Y_BYTES; i < FRAME_BYTES; ++i) assert(block->pixels[i] == 0x80);
}

int main(void)
{
    HD_VIDEO_FRAME frame;
    assert(!display_test_pattern_get() && !display_test_pattern_acquire(&frame));
    assert(!strcmp(liveview_remote_test_pattern(2), "LIVEVIEW_REQUIRED"));
    running = 1;
    raw_source = 3;
    assert(!liveview_remote_test_pattern(0) && raw_source == 3);
    flush_error = -7;
    assert(!strcmp(liveview_remote_test_pattern(2), "TEST_PATTERN_FAILED"));
    assert(!cfg_writes && raw_source == 3);
    flush_error = 0;
    cfg_failure = "OUTPUT_CFG_SAVE_FAILED";
    assert(!strcmp(liveview_remote_test_pattern(2), cfg_failure));
    assert(raw_source == 3 && !display_test_pattern_active() && !display_test_pattern_acquire(&frame));
    for (unsigned i = 0; i < SLOT_COUNT; ++i) assert(!blocks[i].owned && !blocks[i].mapped);
    cfg_failure = NULL;
    for (unsigned id = 1; id <= LIVEVIEW_TEST_PATTERN_MAX; ++id) {
        assert(!liveview_remote_test_pattern(id));
        assert(display_test_pattern_active());
        assert(display_test_pattern_get() == id && display_test_pattern_acquire(&frame) == (int)id);
        check_pixels(&frame, id);
        display_test_pattern_complete();
    }
    assert(source_changes == 10 && !raw_source && cfg_writes == 2); /* Failed and successful RAW exit only. */
    assert(!strcmp(liveview_remote_test_pattern(11), "INVALID_TEST_PATTERN"));
    assert(display_test_pattern_get() == 10);

    /* A failed replacement preserves the last selection. While JPEG owns
     * a lease, later selections can be prepared without touching its block. */
    assert(display_test_pattern_acquire(&frame));
    flush_error = -7;
    assert(!strcmp(liveview_remote_test_pattern(7), "TEST_PATTERN_FAILED"));
    assert(display_test_pattern_get() == 10);
    flush_error = 0;
    assert(!liveview_remote_test_pattern(7) && !liveview_remote_test_pattern(8));
    check_pixels(&frame, 10);
    display_test_pattern_complete();
    assert(!blocks[frame.blk - FIRST_BLOCK].owned);

    assert(display_test_pattern_acquire(&frame));
    check_pixels(&frame, 8);
    assert(!liveview_remote_test_pattern(0) && !display_test_pattern_get() && !display_test_pattern_active());
    check_pixels(&frame, 8);
    display_test_pattern_complete();
    assert(!display_test_pattern_acquire(&frame));

    assert(!liveview_remote_test_pattern(7) && display_test_pattern_acquire(&frame));
    liveview_clear_test_pattern();
    assert(!display_test_pattern_get());
    check_pixels(&frame, 7);
    release_error = -9;
    assert(display_test_pattern_stop() == -9);
    release_error = 0;
    assert(!display_test_pattern_stop() && !display_test_pattern_get());
    for (unsigned i = 0; i < SLOT_COUNT; ++i) assert(!blocks[i].owned && !blocks[i].mapped);
    puts("PASS: RAW to ten NV12 patterns, leases, failure rollback and Stop retry");
    return 0;
}
"""


def main():
    compiler = shutil.which(os.environ.get("CC", "gcc"))
    assert compiler
    env = dict(os.environ)
    env["PATH"] = str(Path(compiler).parent) + os.pathsep + env.get("PATH", "")
    with tempfile.TemporaryDirectory(prefix="display_test_pattern_") as directory:
        tmp = Path(directory)
        (tmp / "hdal.h").write_text(HDAL, encoding="utf-8")
        unit = tmp / "pattern.c"
        exe = unit.with_suffix(".exe")
        unit.write_text(CASES, encoding="utf-8")
        subprocess.run([compiler, "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-I", str(tmp), "-I", str(ROOT), str(unit), "-pthread", "-o", str(exe)],
                       env=env, check=True)
        subprocess.run([str(exe)], env=env, check=True, timeout=10)


if __name__ == "__main__":
    main()
