"""Compare the live NUC/FFC calls with the original per-step saturating RAW16 math."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

from test_ffc_shading import GFX, HDAL, ROOT


HARNESS = r'''
#include <assert.h>
#include <sys/stat.h>
#ifdef _WIN32
#include <direct.h>
#define mkdir(p,m) _mkdir(p)
#endif
#include "Correction/BPR/bpr.h"
#include "Correction/NUC/nuc.c"
#include "Correction/FFC/ffc.c"

int app_config_update_int(const char *key, int value) { (void)key; (void)value; return -1; }
static UINT32 tdc_correction_generation(void) { return 0; }

#define RAW_SIZE_W FFC_SHADING_WIDTH
#define RAW_SIZE_H FFC_SHADING_HEIGHT
#define N (RAW_SIZE_W * RAW_SIZE_H)
#define PA(p) ((UINTPTR)(p))
static UINT16 raw[N], gains[N], offsets[N], np[N], nm[N], fp[N], fm[N];
static UINT16 scratch[N], interval[N], nuc_out[N], ffc_out[N], combined[N];
static UINT8 k[N];
typedef struct {
    UINTPTR thermal_k_frame_pa, thermal_b_plus_pa, thermal_b_minus_pa;
    UINTPTR thermal_nuc_minus_pa, thermal_nuc_plus_pa;
    UINTPTR thermal_ffc_b_plus_pa, thermal_ffc_b_minus_pa, thermal_nuc_ffc_minus_pa;
    struct { UINTPTR pa, blk, va; } thermal_nuc_out, thermal_ffc_out;
} VIDEO_LIVEVIEW;
static VIDEO_LIVEVIEW stream = {
    PA(k), PA(np), PA(nm), PA(scratch), PA(interval), PA(fp), PA(fm), PA(combined),
    {PA(nuc_out), 2, PA(nuc_out)}, {PA(ffc_out), 3, PA(ffc_out)}
};
static unsigned calls, fail_at, builds, diagnostic_reads;

#define RAW_ACTIVE_X 0
#define RAW_ACTIVE_Y 0
#define RAW_ACTIVE_W RAW_SIZE_W
#define RAW_ACTIVE_H RAW_SIZE_H
#define FFC_TEST_SAMPLE_COUNT 4
#define VDO_RAW_BUFSIZE(w,h,fmt) ((w)*(h)*2U)
#define HD_COMMON_MEM_DMA_FROM_DEVICE 1
static int hd_common_mem_cache_sync(void *p, UINT32 bytes, int mode)
{
    assert(p == nuc_out && bytes == sizeof(nuc_out) && mode == HD_COMMON_MEM_DMA_FROM_DEVICE);
    ++diagnostic_reads;
    return HD_OK;
}
#include "diagnostic.inc"

static UINT16 clip(int value)
{
    return value < 0 ? 0 : value > 65535 ? 65535 : value;
}

int vendor_gfx_grph_trigger(int id, VENDOR_GFX_GRPH_TRIGGER_PARAM *p)
{
    const UINT16 *a = (const UINT16 *)p->images[0].dram_addr;
    const UINT16 *b = (const UINT16 *)p->images[1].dram_addr;
    UINT16 *dst = (UINT16 *)p->images[2].dram_addr;
    assert(id == 0 && a && b && dst && dst != a && dst != b);
    if (++calls == fail_at) return -7;
    if (p->format == VENDOR_GFX_GRPH_FORMAT_8BITS) {
        assert(calls == 1 && p->images[0].height == 1);
        assert(p->property[0].data.property == 4);
        return HD_OK;
    }
    assert(p->format == VENDOR_GFX_GRPH_FORMAT_16BITS);
    assert(p->images[0].height == RAW_SIZE_H && p->images[0].width == 2 * RAW_SIZE_W);
    if (dst == combined) {
        ++builds;
        assert(a == nm && b == fp && p->command == VENDOR_GFX_GRPH_CMD_PLUS_SHF);
    }
    if (p->command == VENDOR_GFX_GRPH_CMD_MULTIPLY_DIV) {
        assert((const UINT8 *)b == k);
        for (unsigned i = 0; i < N; ++i) dst[i] = clip((a[i] * k[i]) >> 4);
    } else {
        assert(p->command == VENDOR_GFX_GRPH_CMD_PLUS_SHF || p->command == VENDOR_GFX_GRPH_CMD_MINUS_SHF);
        const int sign = p->command == VENDOR_GFX_GRPH_CMD_PLUS_SHF ? 1 : -1;
        for (unsigned i = 0; i < N; ++i) dst[i] = clip(a[i] + sign * b[i]);
    }
    return HD_OK;
}

/* The host GFX stub exposes its output as ordinary memory. The separate
 * BPR mapping test exercises the device cache and release boundaries. */
static HD_RESULT liveview_apply_bpr(VIDEO_LIVEVIEW *s, const HD_VIDEO_FRAME *f)
{
    assert(s == &stream && f->blk == 3);
    bpr_apply((uint16_t *)f->phy_addr[0], RAW_SIZE_W);
    return HD_OK;
}
static void liveview_request_fault_stop(VIDEO_LIVEVIEW *s, int shutter)
{
    (void)s; (void)shutter;
    assert(0 && "unexpected repair failure");
}

#include "Pipeline/Output/output_types.h"
static unsigned source, nuc_tapped;
static void mipi_copy_stage(VIDEO_LIVEVIEW *s, unsigned ticket, const HD_VIDEO_FRAME *cap,
                            const HD_VIDEO_FRAME *out)
{
    assert(s && ticket==LIVEVIEW_MIPI_NUC && cap->timestamp==123);
    const UINT16 *p=(const UINT16 *)out->phy_addr[0];
    for (unsigned i=0;i<N;++i) {
        int x=clip((raw[i]*gains[i])>>4);
        assert(p[i]==clip(clip(x-nm[i])+np[i]));
    }
    ++nuc_tapped;
}
static int frame(int nuc_enabled, int ffc_enabled, int manual_calibration)
{
    const int bpr_active = bpr_cpu_active();
    const int tdc_active = 0;
    const unsigned correction_epoch = 0;
    HD_VIDEO_FRAME vcap_video_frame = {.phy_addr = {PA(raw)}, .blk = 1,
                            .loff = {RAW_SIZE_W * 2}, .ph = {RAW_SIZE_H}, .timestamp = 123};
    HD_VIDEO_FRAME *current_frame = &vcap_video_frame, nuc_video_frame, ffc_video_frame;
    VIDEO_LIVEVIEW *p_stream0 = &stream;
    HD_RESULT ret;
    calls = builds = 0;
    unsigned ticket=source;
    const int raw_only=0;
#include "live.inc"
    const UINT16 *pixels = (const UINT16 *)current_frame->phy_addr[0];
    assert(current_frame->timestamp == vcap_video_frame.timestamp);
    assert(repair_original == bpr_active);
    assert(current_frame->blk == (pixels == raw ? 1 : pixels == nuc_out ? 2 : 3));
    for (unsigned i = 0; i < N; ++i) {
        int x = raw[i];
        if (!manual_calibration && nuc_enabled) {
            x = clip((x * gains[i]) >> 4);
            x = clip(x - nm[i]);
            x = clip(x + np[i]);
        }
        if (apply_ffc) {
            x = clip(x - fp[i]);
            x = clip(x + fm[i]);
        }
        if (bpr_active && i == 1)
            assert(pixels[i] == (pixels[0] + pixels[2] + 1U) / 2U);
        else
            assert(x == pixels[i]);
    }
    return HD_OK;
raw_delivered:
    assert(!"dual output must continue to preview");
release_vcap_frame:
    return ret;
}

static void publish_ffc(void)
{
    pthread_mutex_lock(&g_shading_lock);
    assert(ffc_write_shading_locked() == 0);
    pthread_mutex_unlock(&g_shading_lock);
}

static void compare_bpr_order(void)
{
    /* Both good neighbors represent 1100 DN after their own gain and
     * shutter corrections. The bad pixel has its own unity gain. */
    UINT16 table[BPR_DPC_TABLE_BYTES/2] = {0x8000, 1, 0xffff};
    FILE *fp_table = fopen(BPR_DPC_PATH, "wb");
    assert(fp_table && fwrite(table,1,sizeof(table),fp_table)==sizeof(table) && !fclose(fp_table));
    assert(bpr_load_table()==0);
    for (unsigned i=0; i<N; ++i) {
        raw[i]=1100;
        gains[i]=128;
        offsets[i]=0;
        g_shading_base[i]=0;
    }
    raw[1]=0;
    raw[2]=1200;
    gains[2]=64;
    g_shading_base[2]=-500*8;
    assert(nuc_write_pair(gains, offsets)==0);
    nuc_publish_pair();
    ffc_set_upstream_state(1, 0, nuc_correction_generation(), 0, 0);
    publish_ffc();

    /* Old order, then restore the sole defective sample for the new order. */
    bpr_apply(raw,RAW_SIZE_W);
    assert(raw[1]==1150 && !bpr_set_enabled(0));
    assert(frame(1,1,0)==HD_OK && ffc_out[1]==1150*8);
    assert(ffc_out[0]==1100*8 && ffc_out[2]==1100*8);
    raw[1]=0;
    assert(!bpr_set_enabled(1));
    assert(frame(1,1,0)==HD_OK && !raw[1] && ffc_out[1]==1100*8);
    for (unsigned i=0; i<N; ++i) assert(ffc_out[i]==1100*8);
    bpr_clear_table();
    puts("PASS: synthetic flat scene with unequal gains, BPR before vs after FFC: 1150 vs 1100 DN");
}

int main(void)
{
    nuc_bind_runtime(PA(k), PA(np), PA(nm), sizeof(raw), NULL);
    ffc_bind_runtime(PA(fp), PA(fm), sizeof(raw));
    assert(g_shading_base);
    ffc_set_shading_input_mode(1, 0);
    for (unsigned mask = 0; mask < 16; ++mask) {
        const int add_n = !!(mask & 1), sub_n = !!(mask & 2);
        const int sub_f = !!(mask & 4), add_f = !!(mask & 8);
        const int merged = sub_n && sub_f;
        for (unsigned i = 0; i < N; ++i) {
            raw[i] = (UINT16)(i * 197U + 1U);
            gains[i] = i < 65536 ? 128 : i % 255 + 1;
            offsets[i] = (UINT16)(i & 1 ? add_n * 32767 : -sub_n * 32768);
            g_shading_base[i] = (INT16)(i & 2 ? -add_f * 32768 : sub_f * 32767);
        }
        assert(nuc_write_pair(gains, offsets) == 0);
        nuc_publish_pair();
        ffc_set_upstream_state(1, 0, nuc_correction_generation(), 0, 0);
        publish_ffc();
        const unsigned original = 2 + add_n + sub_n + sub_f + add_f;
        assert(frame(1, 1, 0) == HD_OK && calls == original && builds == (unsigned)merged);
        if (merged) assert(combined[0] == 65535);
        assert(frame(1, 1, 0) == HD_OK && calls == original - merged && !builds);
        assert(frame(1, 0, 0) == HD_OK && calls == 2U + add_n + sub_n);
        assert(frame(1, 1, 1) == HD_OK && !calls);
        assert(frame(1, 1, 0) == HD_OK && calls == original - merged);
    }
    source = LIVEVIEW_MIPI_NUC;
    assert(frame(1,1,0)==HD_OK && nuc_tapped==1 && calls==6);
    source = 0; /* Next preview skipped by the MIPI limiter can fuse again. */
    assert(frame(1,1,0)==HD_OK && nuc_tapped==1 && calls==5);
    puts("PASS: 16 sign-plane combinations, per-step clipping, zero, bypass and cached GFX counts");
    memcpy(ffc_out, raw, sizeof(raw));
    calls = 0;
    assert(liveview_run_ffc_gfx_test(&stream, RAW_SIZE_W * 2) == HD_OK);
    assert(calls == 2 && diagnostic_reads == 1 && !builds);
    assert(frame(1, 1, 0) == HD_OK && calls == 5 && !builds);
    puts("PASS: standalone GFX diagnostic reads the original FFC table and leaves the combined table intact");
    for (fail_at = 1; fail_at <= 6; ++fail_at) {
        publish_ffc();
        assert(frame(1, 1, 0) == -7 && calls == fail_at);
        unsigned failed = fail_at;
        fail_at = 0;
        assert(frame(1, 1, 0) == HD_OK);
        assert(builds == (failed <= 4));
        fail_at = failed;
    }
    fail_at = 0;
    /* A dirty shading rebuild can remove the FFC subtraction after NUC deferred its own. */
    INT16 *shading = calloc(N, sizeof(*shading));
    assert(shading);
    for (unsigned i = 0; i < N; ++i) if (fp[i]) shading[i] = -(INT16)fp[i];
    ffc_publish_shading(shading, 0);
    ffc_set_shading_enabled(1);
    assert(frame(1, 1, 0) == HD_OK && !builds && !g_ffc.has_b_plus);
    ffc_set_shading_enabled(0);
    assert(frame(1, 1, 0) == HD_OK && g_ffc.has_b_plus);
    assert(frame(1, 1, 0) == HD_OK && builds == 1);
    assert(frame(1, 1, 0) == HD_OK && calls == 5);
    fail_cache_after = 2;
    ffc_set_shading_enabled(1);
    assert(frame(1, 1, 0) != HD_OK && !ffc_table_is_ready());
    assert(frame(1, 1, 0) == HD_OK && calls == 4);
    ffc_set_shading_enabled(0);
    publish_ffc();
    assert(frame(1, 1, 0) == HD_OK && builds == 1);
    offsets[0] = (UINT16)-1;
    assert(nuc_write_pair(gains, offsets) == 0);
    nuc_publish_pair();
    assert(frame(1, 1, 0) == HD_OK && calls == 4 && ffc_refresh_is_required());
    publish_ffc();
    assert(frame(1, 1, 0) == HD_OK && builds == 1 && combined[0] == 32768);
    ffc_set_upstream_state(0, 0, 0, 0, 0);
    publish_ffc();
    assert(frame(0, 1, 0) == HD_OK && calls == 2 && !builds);
    compare_bpr_order();
    ffc_bind_runtime(0, 0, 0);
    puts("PASS: all six GFX failure positions, shading changes, cache failure and NUC reload");
}
'''


def main():
    import firmware as fw
    cc = shutil.which(os.environ.get("CC", "gcc"))
    assert cc
    env = dict(os.environ)
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env.get("PATH", "")
    source = fw.pipeline("Processing/raw_pipeline.c")
    start = source.index("const unsigned nuc_generation = nuc_correction_generation();")
    end = source.index("/* Corrected RAW is also the input", start)
    with tempfile.TemporaryDirectory(prefix="nuc_ffc_") as name:
        tmp = Path(name)
        (tmp / "live.inc").write_text(source[start:end], encoding="utf-8")
        diagnostic = fw.definitions(fw.pipeline("Calibration/ffc_sequence.c"), "liveview_run_ffc_gfx_test")
        (tmp / "diagnostic.inc").write_text(diagnostic, encoding="utf-8")
        (tmp / "hdal.h").write_text(HDAL + "\n#define FALSE 0\n", encoding="utf-8")
        gfx = GFX + """
#define VENDOR_GFX_GRPH_CMD_MULTIPLY_DIV 3
#define VENDOR_GFX_GRPH_FORMAT_8BITS 8
#define VENDOR_GFX_GRPH_MULT_PROPTY(a,b,c,d) (d)
"""
        (tmp / "vendor_gfx.h").write_text("#pragma once\n" + gfx, encoding="utf-8")
        unit = tmp / "test.c"
        unit.write_text(HARNESS, encoding="utf-8")
        exe = tmp / "test.exe"
        subprocess.run([cc, "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-I", str(tmp), "-I", str(ROOT), '-DFFC_SHADING_DIR="."',
                        '-DBPR_DPC_PATH="table.bin"', str(ROOT / "Correction/BPR/bpr_cpu.c"),
                        str(unit), str(ROOT / "Config/config_file.c"), str(ROOT / "Control/Menu/menu_input.c"),
                        "-pthread", "-o", str(exe)], check=True, env=env)
        subprocess.run([str(exe)], cwd=tmp, check=True, env=env, timeout=20)


if __name__ == "__main__":
    main()
