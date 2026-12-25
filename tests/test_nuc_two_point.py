"""Host checks for fixed NUC acquisition, storage and GFX requests."""
from pathlib import Path
import os
import re
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
HDAL = r"""
#ifndef TEST_HDAL_H
#define TEST_HDAL_H
#include <stdint.h>
typedef uint8_t UINT8;
typedef uint16_t UINT16;
typedef int16_t INT16;
typedef uint32_t UINT32;
typedef int32_t INT32;
typedef uint64_t UINT64;
typedef uintptr_t UINTPTR;
typedef uintptr_t HD_COMMON_MEM_VB_BLK;
typedef int HD_RESULT;
typedef struct { UINTPTR phy_addr[3]; HD_COMMON_MEM_VB_BLK blk; UINT32 loff[3], ph[3]; } HD_VIDEO_FRAME;
#define HD_OK 0
#define FALSE 0
static int fail_cache_after;
static inline int hd_common_mem_flush_cache(void *p, UINT32 n)
{ (void)p; (void)n; return fail_cache_after && --fail_cache_after == 0 ? -7 : 0; }
#endif
"""
GFX = r"""
#include "hdal.h"
#include <assert.h>
typedef struct {
    int command, format;
    struct { int en, id; struct { int property; } data; } property[1];
    struct { int img_id; UINTPTR dram_addr; UINT32 lineoffset, width, height; } images[3];
} VENDOR_GFX_GRPH_TRIGGER_PARAM;
#define VENDOR_GFX_GRPH_CMD_MULTIPLY_DIV 1
#define VENDOR_GFX_GRPH_CMD_MINUS_SHF 2
#define VENDOR_GFX_GRPH_CMD_PLUS_SHF 3
#define VENDOR_GFX_GRPH_FORMAT_8BITS 8
#define VENDOR_GFX_GRPH_FORMAT_16BITS 16
#define VENDOR_GFX_GRPH_PROPERTY_ID_NORMAL 0
#define VENDOR_GFX_GRPH_IMG_ID_A 0
#define VENDOR_GFX_GRPH_IMG_ID_B 1
#define VENDOR_GFX_GRPH_IMG_ID_C 2
#define VENDOR_GFX_GRPH_MULT_PROPTY(a,b,c,d) (d)
static VENDOR_GFX_GRPH_TRIGGER_PARAM gfx_requests[4];
static unsigned gfx_count, fail_gfx_at;
static int vendor_gfx_grph_trigger(int id, VENDOR_GFX_GRPH_TRIGGER_PARAM *request)
{
    assert(id == 0 && gfx_count < 4);
    gfx_requests[gfx_count++] = *request;
    return gfx_count == fail_gfx_at ? -7 : HD_OK;
}
"""
PREFIX = r"""
#include <sys/stat.h>
#include <errno.h>
#include <string.h>
#include <unistd.h>
#ifdef _WIN32
#include <direct.h>
static int host_mkdir(const char *p, int mode) { (void)mode; return _mkdir(p); }
#define mkdir host_mkdir
#endif
static int fail_install;
static int host_rename(const char *a, const char *b) {
    if ((fail_install == 1 && strstr(a, "B_x8.bin.new")) ||
        (fail_install == 2 && strstr(a, "dpc_table.bin.nuc.new"))) {
        fail_install = 0; errno = EIO; return -1;
    }
#ifdef _WIN32
    /* Match POSIX rename replacement semantics inside the temporary test dir. */
    if (access(a, F_OK) == 0) remove(b);
#endif
    return rename(a, b);
}
#define rename host_rename
"""
HARNESS = r"""
#include <assert.h>
static int capture_count, fail_capture = -1, state_balance;
static int capture(UINTPTR dst, UINT32 size) {
    UINT16 *p = (UINT16 *)dst;
    int frame = capture_count++;
    if (frame == fail_capture) return -1;
    assert(size == 640U * 480U * 2U);
    for (UINT32 i = 0; i < size / 2; i++)
        p[i] = (frame < 4 ? 1000 : 2000) + frame % 4 + (i & 1 ? 10 : -10);
    return 0;
}
static int state(const char *name, int active) {
    (void)name;
    if (active && state_balance) return -1;
    state_balance += active ? 1 : -1;
    return 0;
}
int app_config_update_int(const char *key, int value) {
    if (!strcmp(key, "nuc_correction")) nuc_set_enabled(value);
    else assert(0);
    return 0;
}
static void test_nuc_gfx(void)
{
    const UINTPTR raw = 0x1000, gain = 0x2000, positive = 0x3000, negative = 0x4000;
    const UINTPTR scaled = 0x5000, subtracted = 0x6000, corrected = 0x7000;
    HD_VIDEO_FRAME input = {.phy_addr = {raw}, .blk = 1, .loff = {1344}};
    for (fail_gfx_at = 0; fail_gfx_at <= 4; ++fail_gfx_at) {
        HD_VIDEO_FRAME output = {0};
        gfx_count = 0;
        HD_RESULT result = nuc_apply(&input, &output, gain, positive, negative,
            scaled, subtracted, corrected, 2, 640, 480);
        if (fail_gfx_at) {
            assert(result == -7 && gfx_count == fail_gfx_at);
            assert(!output.phy_addr[0] && !output.blk);
            continue;
        }
        assert(result == HD_OK && gfx_count == 4);
        assert(output.loff[0] == 1280 && output.ph[0] == 480);
        for (unsigned i = 0; i < 4; ++i)
            assert(gfx_requests[i].images[0].lineoffset == (i < 2 ? 1344 : 1280));
        assert(output.phy_addr[0] == corrected && output.blk == 2);
        const VENDOR_GFX_GRPH_TRIGGER_PARAM *setup = &gfx_requests[0];
        assert(setup->command == VENDOR_GFX_GRPH_CMD_MULTIPLY_DIV);
        assert(setup->format == VENDOR_GFX_GRPH_FORMAT_8BITS);
        assert(setup->property[0].en && setup->property[0].data.property == 4);
        assert(setup->images[0].width == 640 && setup->images[0].height == 1);
        for (unsigned i = 1; i < 4; ++i) {
            assert(gfx_requests[i].format == VENDOR_GFX_GRPH_FORMAT_16BITS);
            assert(gfx_requests[i].images[0].width == 1280 && gfx_requests[i].images[0].height == 480);
        }
        assert(gfx_requests[1].command == VENDOR_GFX_GRPH_CMD_MULTIPLY_DIV);
        assert(gfx_requests[2].command == VENDOR_GFX_GRPH_CMD_MINUS_SHF);
        assert(gfx_requests[3].command == VENDOR_GFX_GRPH_CMD_PLUS_SHF);
        const UINTPTR ordered_buffers[4][3] = {
            {raw, gain, scaled}, {raw, gain, scaled},
            {scaled, negative, subtracted}, {subtracted, positive, corrected}
        };
        for (unsigned i = 0; i < 4; ++i)
            for (unsigned plane = 0; plane < 3; ++plane)
                assert(gfx_requests[i].images[plane].dram_addr == ordered_buffers[i][plane]);
    }
    puts("PASS: one-row Q7 setup, full-frame gain/offset commands and fail-fast GFX errors");
}

static void test_nuc_zero_offset_planes(void)
{
    const UINTPTR raw = 0x1000, scaled = 0x5000, subtracted = 0x6000, corrected = 0x7000;
    const UINT16 gains[] = {128, 128, 128, 128};
    UINT16 offsets[4] = {0}, plus[4], minus[4];
    UINT8 k[4];
    HD_VIDEO_FRAME input = {.phy_addr = {raw}, .blk = 1, .loff = {1280}}, output = {0};
    const int offset_cases[][2] = {{0, 0}, {17, 0}, {0, -32768}, {17, -32768}, {0, 0}};
    nuc_bind_runtime((UINTPTR)k, (UINTPTR)plus, (UINTPTR)minus, sizeof(offsets), NULL);
    fail_gfx_at = 0;
    for (unsigned i = 0; i < sizeof(offset_cases) / sizeof(offset_cases[0]); ++i) {
        const unsigned add = offset_cases[i][0] != 0;
        const unsigned subtract = offset_cases[i][1] != 0;
        offsets[2] = (UINT16)offset_cases[i][0];
        offsets[3] = (UINT16)offset_cases[i][1];
        assert(nuc_write_pair(gains, offsets) == 0);
        assert(plus[2] == (add ? 17 : 0) && minus[3] == (subtract ? 32768 : 0));
        gfx_count = 0;
        assert(nuc_apply(&input, &output, (UINTPTR)k, (UINTPTR)plus, (UINTPTR)minus,
            scaled, subtracted, corrected, 2, 4, 1) == HD_OK);
        assert(gfx_count == 2U + add + subtract);
        assert(gfx_requests[0].images[2].dram_addr == scaled);
        assert(gfx_requests[1].images[2].dram_addr == ((add || subtract) ? scaled : corrected));
        if (subtract) {
            const VENDOR_GFX_GRPH_TRIGGER_PARAM *p = &gfx_requests[2];
            assert(p->command == VENDOR_GFX_GRPH_CMD_MINUS_SHF);
            assert(p->images[0].dram_addr == scaled && p->images[1].dram_addr == (UINTPTR)minus);
            assert(p->images[2].dram_addr == (add ? subtracted : corrected));
        }
        if (add) {
            const VENDOR_GFX_GRPH_TRIGGER_PARAM *p = &gfx_requests[2 + subtract];
            assert(p->command == VENDOR_GFX_GRPH_CMD_PLUS_SHF);
            assert(p->images[0].dram_addr == (subtract ? subtracted : scaled));
            assert(p->images[1].dram_addr == (UINTPTR)plus && p->images[2].dram_addr == corrected);
        }
        assert(output.phy_addr[0] == corrected && output.blk == 2);
    }
    puts("PASS: NUC reload flags select both, one or no offset GFX passes and preserve final output ownership");
}

int main(void) {
    test_nuc_gfx();
    test_nuc_zero_offset_planes();
    const UINT32 count = 640U * 480U, bytes = count * 2;
    UINT16 *k = calloc(1, bytes), *b = calloc(1, bytes);
    UINT16 *plus = calloc(1, bytes), *minus = calloc(1, bytes);
    UINT16 *saved_k = malloc(bytes), *saved_b = malloc(bytes);
    UINT16 *raw = malloc(bytes);
    UINT16 *pair = malloc(2U * bytes);
    NUC_IMAGE_LAYOUT layout = {640,480,0,0,640,480};
    assert(k && b && plus && minus && saved_k && saved_b && raw && pair);
    nuc_bind_runtime((UINTPTR)k, (UINTPTR)plus, (UINTPTR)minus, bytes, &layout);
    nuc_bind_capture_callback(capture);
    nuc_bind_calibration_state_callback(state);
    assert(nuc_init_table() != 0 && !nuc_is_enabled());

    /* No BPR table or BPR configuration writes are available. */
    assert(nuc_calibration_begin() == NULL && state_balance == 1);
    assert(!nuc_is_enabled() && !capture_count);
    assert(nuc_calibration_phase() == NUC_WAIT_LOW);
    assert(!strcmp(nuc_calibration_capture(1, raw), "NUC_WRONG_PHASE"));
    for (int i = 0; i < 4; ++i) {
        assert(nuc_calibration_capture(0, raw) == NULL);
        assert(capture_count == i + 1 && raw[0] == 990 + i && raw[1] == 1010 + i);
        if (i == 0)
            assert(!strcmp(nuc_calibration_finish_point(0), "NUC_WRONG_PHASE"));
        assert(nuc_calibration_frame_sent(0) == 0);
    }
    assert(nuc_calibration_phase() == NUC_WAIT_LOW);
    assert(nuc_calibration_finish_point(0) == NULL);
    assert(nuc_calibration_phase() == NUC_WAIT_HIGH);
    assert(!strcmp(nuc_calibration_finish_point(1), "NUC_WRONG_PHASE"));
    assert(nuc_calibration_capture(1, raw) == NULL && capture_count == 5);
    assert(raw[0] == 1990 && raw[1] == 2010);
    assert(nuc_calibration_frame_sent(1) == 0);
    assert(nuc_calibration_finish_point(1) == NULL);
    assert(nuc_calibration_phase() == NUC_WAIT_PAIR);
    assert(!nuc_table_is_loaded() && access(NUC_DIR "/K_q7.bin", F_OK) != 0);
    for (UINT32 i = 0; i < count; ++i) {
        pair[i] = 128;
        pair[count + i] = (UINT16)(i & 1 ? -10 : 10);
    }
    assert(nuc_write_mem_to_file("pair.bin", pair, 2U * bytes) == 0);
    UINT32 generation = nuc_correction_generation();
    fail_cache_after = 2;
    assert(!strcmp(nuc_install_table_pair("pair.bin", 1), "NUC_CACHE_SYNC_FAILED"));
    assert(!nuc_table_is_loaded() && !nuc_is_enabled() && nuc_correction_generation() == generation);
    assert(access(NUC_DIR "/K_q7.bin", F_OK) != 0 && access(NUC_DIR "/B_x8.bin", F_OK) != 0);
    assert(nuc_calibration_phase() == NUC_WAIT_PAIR && state_balance == 1);
    assert(nuc_install_table_pair("pair.bin", 1) == NULL);
    assert(!nuc_calibration_phase() && !state_balance && nuc_is_enabled());
    assert(nuc_read_file_to_mem(NUC_DIR "/K_q7.bin", saved_k, bytes) == 0);
    assert(nuc_read_file_to_mem(NUC_DIR "/B_x8.bin", saved_b, bytes) == 0);
    for (UINT32 i = 0; i < count; i++) {
        assert(saved_k[i] == 128);
        assert((INT16)saved_b[i] == (i & 1 ? -10 : 10));
        assert(((UINT8 *)k)[i] == 128);
        assert(plus[i] == (i & 1 ? 0 : 10));
        assert(minus[i] == (i & 1 ? 10 : 0));
    }

    capture_count = 0;
    assert(nuc_calibration_begin() == NULL);
    assert(nuc_calibration_capture(0, raw) == NULL && capture_count == 1);
    nuc_calibration_cancel();
    assert(!nuc_calibration_phase() && !state_balance && nuc_is_enabled());

    capture_count = 0;
    assert(nuc_calibration_begin() == NULL);
    assert(nuc_calibration_capture(0, raw) == NULL);
    assert(nuc_calibration_frame_sent(0) == 0);
    assert(nuc_calibration_finish_point(0) == NULL);
    fail_capture = 1;
    assert(!strcmp(nuc_calibration_capture(1, raw), "NUC_HIGH_CAPTURE_FAILED"));
    assert(!nuc_calibration_phase() && !state_balance && nuc_is_enabled());
    assert(nuc_read_file_to_mem(NUC_DIR "/K_q7.bin", k, bytes) == 0 && !memcmp(k, saved_k, bytes));
    assert(nuc_read_file_to_mem(NUC_DIR "/B_x8.bin", b, bytes) == 0 && !memcmp(b, saved_b, bytes));
    puts("PASS: unchanged RAW per request, no BPR dependency, acknowledged capture, and host pair application");

    /* A partial file-pair installation rolls back both original files. */
    for (UINT32 i = 0; i < count; i++) k[i] = 129;
    assert(nuc_stage_tables(k, saved_b, NULL) == 0);
    fail_install = 1;
    assert(nuc_commit_staged_tables(0) != 0);
    assert(nuc_read_file_to_mem(NUC_DIR "/K_q7.bin", k, bytes) == 0);
    assert(!memcmp(k, saved_k, bytes));
    assert(nuc_read_file_to_mem(NUC_DIR "/B_x8.bin", b, bytes) == 0);
    assert(!memcmp(b, saved_b, bytes));

    /* Startup recovers an interrupted replacement using both backups. */
    assert(rename(NUC_DIR "/K_q7.bin", NUC_DIR "/K_q7.bin.bak") == 0);
    assert(rename(NUC_DIR "/B_x8.bin", NUC_DIR "/B_x8.bin.bak") == 0);
    assert(nuc_write_mem_to_file(NUC_DIR "/K_q7.bin", saved_k, bytes) == 0);
    assert(nuc_write_mem_to_file(NUC_DIR "/B_x8.bin.new", saved_b, bytes) == 0);
    assert(nuc_reload_table() == 0);
    assert(access(NUC_DIR "/K_q7.bin.bak", F_OK) != 0);
    assert(access(NUC_DIR "/B_x8.bin.new", F_OK) != 0);

    /* Invalid gain/truncated B must not partially overwrite runtime buffers. */
    saved_k[0] = 256;
    assert(nuc_write_mem_to_file(NUC_DIR "/K_q7.bin", saved_k, bytes) == 0);
    memset(plus, 0x55, bytes);
    assert(nuc_reload_table() != 0 && plus[0] == 0x5555);
    saved_k[0] = 128;
    assert(nuc_write_mem_to_file(NUC_DIR "/K_q7.bin", saved_k, bytes) == 0);
    assert(nuc_write_mem_to_file(NUC_DIR "/B_x8.bin", saved_b, 2) == 0);
    assert(nuc_reload_table() != 0 && plus[0] == 0x5555);

    assert(nuc_write_mem_to_file(NUC_DIR "/B_x8.bin", saved_b, bytes) == 0);
    assert(nuc_reload_table() == 0);
    for (UINT32 i = 0; i < count; ++i) {
        pair[i] = 129;
        pair[count + i] = (UINT16)(INT16)-17;
    }
    assert(nuc_write_mem_to_file("pair.bin", pair, bytes) == 0);
    assert(!strcmp(nuc_install_table_pair("pair.bin", 0), "NUC_PAIR_READ_FAILED"));
    pair[0] = 256;
    assert(nuc_write_mem_to_file("pair.bin", pair, 2U * bytes) == 0);
    assert(!strcmp(nuc_install_table_pair("pair.bin", 0), "NUC_GAIN_OUT_OF_RANGE"));
    pair[0] = 129;
    assert(nuc_write_mem_to_file("pair.bin", pair, 2U * bytes) == 0);
    fail_install = 1;
    assert(!strcmp(nuc_install_table_pair("pair.bin", 0), "NUC_SAVE_FAILED"));
    assert(nuc_read_file_to_mem(NUC_DIR "/K_q7.bin", k, bytes) == 0 && !memcmp(k, saved_k, bytes));
    assert(nuc_read_file_to_mem(NUC_DIR "/B_x8.bin", b, bytes) == 0 && !memcmp(b, saved_b, bytes));
    assert(nuc_reload_table() == 0);
    assert(nuc_install_table_pair("pair.bin", 0) == NULL);
    assert(((UINT8 *)k)[0] == 128 && plus[0] == 10 && minus[0] == 0);
    assert(nuc_reload_table() == 0);
    assert(((UINT8 *)k)[0] == 129 && plus[0] == 0 && minus[0] == 17);
    generation = nuc_correction_generation();
    fail_cache_after = 3;
    assert(nuc_reload_table() != 0 && !nuc_table_is_loaded() && !nuc_is_enabled());
    assert(nuc_correction_generation() == generation);
    assert(nuc_reload_table() == 0 && nuc_table_is_loaded() && nuc_is_enabled());
    puts("PASS: partial cache sync blocks activation and save, then a retry restores correction");
    /* Start with running K=129/B=-17 and an existing repair at (3,0). */
    UINT16 old_dpc[BPR_DPC_TABLE_BYTES / 2] = {0x8000, 3, 0xffff};
    UINT16 check_dpc[BPR_DPC_TABLE_BYTES / 2];
    assert(!nuc_write_mem_to_file(BPR_DPC_PATH, old_dpc, sizeof(old_dpc)));
    assert(!bpr_load_table() && bpr_cpu_active());
    const unsigned size = 2U * bytes + BPR_DPC_TABLE_BYTES;
    UINT16 *bundle = calloc(1, size);
    assert(bundle);
    UINT16 *dpc = bundle + 2 * count;
    for (UINT32 i = 0; i < count; ++i) {
        bundle[i] = 131;
        bundle[i+count] = 29;
    }
    dpc[0] = 0x8000; dpc[1] = 640; dpc[2] = 0xffff;
    assert(!strcmp(nuc_install_calibration_bundle("bundle.bin"), "NUC_WRONG_PHASE"));
    assert(!nuc_calibration_begin());
    fail_capture = -1;
    for (int high = 0; high < 2; ++high) {
        assert(!nuc_calibration_capture(high, raw));
        assert(!nuc_calibration_frame_sent(high));
        assert(!nuc_calibration_finish_point(high));
    }
    generation = nuc_correction_generation();
    assert(!nuc_write_mem_to_file("bundle.bin", bundle, size));
    assert(!strcmp(nuc_install_calibration_bundle("bundle.bin"), "DPC_FORMAT_REJECTED"));
    dpc[1] = 1;
    assert(!nuc_write_mem_to_file("bundle.bin", bundle, size));
    assert(!strcmp(nuc_install_calibration_bundle("bundle.bin"), "NUC_DPC_MISMATCH"));
    bundle[1] = 128;
    assert(!nuc_write_mem_to_file("bundle.bin", bundle, size));
    assert(!strcmp(nuc_install_calibration_bundle("bundle.bin"), "NUC_DPC_MISMATCH"));
    bundle[1+count] = 0;
    bundle[0] = 256;
    assert(!nuc_write_mem_to_file("bundle.bin", bundle, size));
    assert(!strcmp(nuc_install_calibration_bundle("bundle.bin"), "NUC_GAIN_OUT_OF_RANGE"));
    bundle[0] = 131;
    assert(!nuc_write_mem_to_file("bundle.bin", bundle, size));
    for (int i = 0; i < 2; ++i) {
        fail_install = i == 1 ? 2 : 0;
        fail_cache_after = i == 0 ? 3 : 0;
        assert(!strcmp(nuc_install_calibration_bundle("bundle.bin"),
                       i == 0 ? "NUC_CACHE_SYNC_FAILED" : "NUC_SAVE_FAILED"));
        assert(nuc_table_is_loaded() && nuc_is_enabled() && nuc_correction_generation() == generation);
        assert(((UINT8 *)k)[0] == 129 && !plus[0] && minus[0] == 17);
        assert(!nuc_read_file_to_mem(NUC_DIR "/K_q7.bin", saved_k, bytes) && !memcmp(saved_k,pair,bytes));
        assert(!nuc_read_file_to_mem(NUC_DIR "/B_x8.bin", saved_b, bytes) && !memcmp(saved_b,pair+count,bytes));
        assert(!nuc_read_file_to_mem(BPR_DPC_PATH, check_dpc, sizeof(check_dpc)));
        assert(!memcmp(old_dpc,check_dpc,sizeof(check_dpc)) && access(NUC_PENDING,F_OK));
        raw[0]=10; raw[1]=0; raw[2]=30; raw[3]=0; raw[4]=50;
        bpr_apply(raw,640);
        assert(!raw[1] && raw[3]==40);
    }
    bpr_set_enabled(0);
    assert(!nuc_install_calibration_bundle("bundle.bin"));
    assert(!bpr_is_enabled() && nuc_is_enabled() && !nuc_calibration_phase() && !state_balance);
    assert(nuc_correction_generation()==generation+1);
    assert(((UINT8 *)k)[0]==131 && plus[0]==29 && !minus[0]);
    assert(((UINT8 *)k)[1]==128 && !plus[1] && !minus[1]);
    assert(!nuc_read_file_to_mem(NUC_DIR "/K_q7.bin", saved_k, bytes) && !memcmp(saved_k,bundle,bytes));
    assert(!nuc_read_file_to_mem(NUC_DIR "/B_x8.bin", saved_b, bytes) && !memcmp(saved_b,bundle+count,bytes));
    assert(!nuc_read_file_to_mem(BPR_DPC_PATH, check_dpc, sizeof(check_dpc)) && !memcmp(dpc,check_dpc,sizeof(check_dpc)));
    bpr_set_enabled(1);
    raw[1] = raw[3] = 0;
    bpr_apply(raw,640);
    assert(raw[1]==20 && !raw[3]);
    puts("PASS: joint K/B + DPC validation, runtime and on-disk rollback on cache and third-file failure");

    /* Crash after replacing two files. Restore every previous file before Liveview. */
    unsigned char journal = NUC_PENDING_JOINT | 7;
    assert(!nuc_write_mem_to_file(NUC_PENDING, &journal, 1));
    for (int i=0;i<3;++i) assert(!rename(nuc_files[i].final_path,nuc_files[i].backup_path));
    assert(!nuc_write_mem_to_file(NUC_DIR "/K_q7.bin", pair, bytes));
    assert(!nuc_write_mem_to_file(NUC_DIR "/B_x8.bin", pair+count, bytes));
    assert(!nuc_write_mem_to_file(nuc_files[2].stage_path, old_dpc, sizeof(old_dpc)));
    assert(!nuc_recover_pending_tables() && !nuc_recover_pending_tables());
    assert(!nuc_read_file_to_mem(NUC_DIR "/K_q7.bin", saved_k, bytes) && !memcmp(saved_k,bundle,bytes));
    assert(!nuc_read_file_to_mem(NUC_DIR "/B_x8.bin", saved_b, bytes) && !memcmp(saved_b,bundle+count,bytes));
    assert(!nuc_read_file_to_mem(BPR_DPC_PATH, check_dpc, sizeof(check_dpc)) && !memcmp(dpc,check_dpc,sizeof(check_dpc)));
    journal = NUC_PENDING_JOINT; /* First-ever install, no original tables. */
    assert(!nuc_write_mem_to_file(NUC_PENDING, &journal, 1));
    assert(!nuc_recover_pending_tables());
    for (int i=0;i<3;++i) assert(access(nuc_files[i].final_path,F_OK));
    puts("PASS: interrupted joint install with and without previous tables");
    bpr_clear_table();
    free(bundle);
    free(pair);
    free(raw);
    puts("PASS: uploaded pair validation, saved pair rollback, deferred application and reload");
    free(k); free(b); free(plus); free(minus); free(saved_k); free(saved_b);
    puts("PASS: Q7 tables, reload validation, rollback and recovery");
    return 0;
}
"""


def main():
    cc = os.environ.get("CC", "gcc")
    if not shutil.which(cc):
        raise RuntimeError("A host C compiler is required (CC or gcc)")
    env = dict(os.environ)
    env["PATH"] = str(Path(shutil.which(cc)).parent) + os.pathsep + env.get("PATH", "")
    with tempfile.TemporaryDirectory(prefix="nuc_two_point_") as name:
        tmp = Path(name)
        (tmp / "hdal.h").write_text(HDAL, encoding="utf-8")
        (tmp / "vendor_gfx.h").write_text(GFX, encoding="utf-8")
        source_path = ROOT / "Correction/NUC/nuc.c"
        source = source_path.read_text(encoding="utf-8")
        source = re.sub(
            r'#include "([^"]+)"',
            lambda m: '#include "' + (source_path.parent / m[1]).resolve().as_posix() + '"'
            if (source_path.parent / m[1]).exists() else m[0], source,
        )
        unit = tmp / "test.c"
        unit.write_text('#include <stdio.h>\n' + PREFIX + source + HARNESS, encoding="utf-8")
        exe = tmp / ("test.exe" if os.name == "nt" else "test")
        subprocess.run([cc, "-std=c11", "-Wall", "-Wextra", "-Werror", "-I", str(tmp),
                        f'-DNUC_DIR="{(tmp / "tables").as_posix()}"',
                        f'-DBPR_DPC_PATH="{(tmp / "tables" / "dpc_table.bin").as_posix()}"',
                        str(unit), str(ROOT / "Correction/BPR/bpr_cpu.c"), str(ROOT / "Pipeline/menu_input.c"), "-o", str(exe)], check=True, env=env)
        subprocess.run([str(exe)], cwd=tmp, check=True, env=env)
        # Check the real CFG source with only the SDK types stubbed.
        prefix = tmp / "portability.h"
        prefix.write_text('#include <stdio.h>\n' + PREFIX, encoding="utf-8")
        subprocess.run([cc, "-std=c11", "-Wall", "-Wextra", "-Werror",
                        "-Wno-unused-function", "-Wno-unused-variable",
                        "-I", str(tmp), "-include", str(prefix), "-fsyntax-only",
                        str(ROOT / "Config/app_config.c")], check=True, env=env)
        print("PASS: application CFG syntax")


if __name__ == "__main__":
    main()
