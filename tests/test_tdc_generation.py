"""Exercise the real TDC table writer: both signs, last row and change epochs."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
REFERENCE_DEFAULT = next(line for line in (ROOT / "Correction/TDC/tdc.h").read_text(encoding="utf-8").splitlines()
                         if line.startswith("#define TDC_DEFAULT_REFERENCE_TEMPERATURE_TENTHS "))
COMPONENT_DEFINES = "\n".join(line for line in (ROOT / "Correction/TDC/tdc.h").read_text(encoding="utf-8").splitlines()
                               if line.startswith("#define TDC_COMPONENT_"))
GFX_MOCK = r'''
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include "Correction/TDC/tdc_diagnostic.h"
typedef uintptr_t UINTPTR;
typedef uint32_t UINT32;
typedef uint16_t UINT16;
typedef int32_t INT32;
typedef int HD_RESULT;
#define HD_OK 0
#define HD_ERR_NG (-1)
#define DDR_ID0 0
#define HD_COMMON_MEM_DMA_TO_DEVICE 0
#define HD_COMMON_MEM_DMA_FROM_DEVICE 1
#define TDC_RAW_WIDTH 640U
#define VENDOR_GFX_GRPH_CMD_MINUS_SHF 1
#define VENDOR_GFX_GRPH_CMD_PLUS_SHF 2
#define VENDOR_GFX_GRPH_FORMAT_16BITS 16
#define VENDOR_GFX_GRPH_PROPERTY_ID_NORMAL 0
#define VENDOR_GFX_GRPH_IMG_ID_A 0
#define VENDOR_GFX_GRPH_IMG_ID_B 1
#define VENDOR_GFX_GRPH_IMG_ID_C 2
typedef struct {
    int command, format;
    struct { int en, id; union { int property; } data; } property[1];
    struct { int img_id; UINTPTR dram_addr; UINT32 lineoffset, width, height; } images[3];
} VENDOR_GFX_GRPH_TRIGGER_PARAM;
static int mock_gfx_fault, mock_gfx_phase;
static unsigned mock_runtime_ops;
static void *mock_gfx_buffer;
static UINTPTR mock_runtime_planes[5];
static HD_RESULT hd_common_mem_alloc(char *name, UINTPTR *pa, void **va, UINT32 bytes, int ddr)
{
    assert(name && ddr == DDR_ID0 && !mock_gfx_buffer && bytes == 5 * 640 * 16 * 2);
    *va = mock_gfx_buffer = malloc(bytes);
    *pa = (UINTPTR)*va;
    mock_gfx_phase = 0;
    return *va ? HD_OK : HD_ERR_NG;
}
static HD_RESULT hd_common_mem_free(UINTPTR pa, void *va)
{
    assert(va == mock_gfx_buffer && pa == (UINTPTR)va);
    free(va);
    mock_gfx_buffer = NULL;
    return HD_OK;
}
static HD_RESULT hd_common_mem_cache_sync(void *va, UINT32 bytes, int direction)
{
    if (direction == HD_COMMON_MEM_DMA_TO_DEVICE) {
        assert(mock_gfx_phase == 0 && va == mock_gfx_buffer && bytes == 5 * 640 * 16 * 2);
        mock_gfx_phase = 1;
    } else {
        assert(direction == HD_COMMON_MEM_DMA_FROM_DEVICE && mock_gfx_phase == 3);
        assert(va == (unsigned char *)mock_gfx_buffer + 4 * 640 * 16 * 2 && bytes == 640 * 16 * 2);
        mock_gfx_phase = 4;
    }
    return HD_OK;
}
static HD_RESULT vendor_gfx_grph_trigger(int id, VENDOR_GFX_GRPH_TRIGGER_PARAM *p)
{
    unsigned width = mock_gfx_buffer ? 640 : 4;
    unsigned height = mock_gfx_buffer ? 16 : 2;
    assert(id == 0 && p->format == 16 && p->images[0].width == width * 2 && p->images[0].height == height);
    assert(p->property[0].en && p->property[0].data.property == 0);
    int minus = p->command == VENDOR_GFX_GRPH_CMD_MINUS_SHF;
    assert(minus || p->command == VENDOR_GFX_GRPH_CMD_PLUS_SHF);
    int dual = mock_gfx_buffer || mock_runtime_ops == 3;
    assert(mock_gfx_phase == (minus || !dual ? 1 : 2));
    if (!dual)
        assert(mock_runtime_ops == (minus ? 1U : 2U));
    const int planes[2][3] = {{3, 2, 4}, {0, 1, 3}};
    const int single[3] = {0, minus ? 1 : 2, 4};
    for (int i = 0; i < 3; ++i) {
        int plane = dual ? planes[minus][i] : single[i];
        UINTPTR address = mock_gfx_buffer ? (UINTPTR)mock_gfx_buffer + plane * width * height * 2
                                        : mock_runtime_planes[plane];
        unsigned row_bytes = !mock_gfx_buffer && plane == 0 ? 24U : width * 2;
        assert(p->images[i].img_id == i && p->images[i].lineoffset == row_bytes);
        assert(p->images[i].dram_addr == address);
    }
    if (!minus && mock_gfx_fault == 2)
        return HD_ERR_NG;
    const UINT16 *a = (const UINT16 *)p->images[0].dram_addr;
    const UINT16 *b = (const UINT16 *)p->images[1].dram_addr;
    UINT16 *dst = (UINT16 *)p->images[2].dram_addr;
    for (unsigned i = 0; i < width * height; ++i) {
        unsigned src = (i / width) * (p->images[0].lineoffset / 2) + i % width;
        int value = minus ? a[src] - b[i] : a[src] + b[i];
        dst[i] = (UINT16)(value < 0 ? 0 : value > 65535 ? 65535 : value);
    }
    if (!minus && mock_gfx_fault == 1)
        dst[0]++;
    p->format = 0; /* The next GFX request must have a fresh descriptor. */
    ++mock_gfx_phase;
    return HD_OK;
}
'''


def gfx_diagnostic_source():
    src = (ROOT / "Correction/TDC/tdc.c").read_text(encoding="utf-8")
    preparation = src[src.index("static int16_t tdc_clip_correction"):
                      src.index("static void tdc_print_diagnostic(void)\n{")]
    split = src[src.index("static inline void tdc_split_correction"):
                src.index("/* The inactive bank contains")]
    apply = src[src.index("static HD_RESULT tdc_apply_gfx"):src.index("HD_RESULT tdc_apply(")]
    return GFX_MOCK + "\n" + REFERENCE_DEFAULT + "\n" + preparation + split + apply

PREFIX = r'''
#define _DEFAULT_SOURCE
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <pthread.h>
#include <sys/stat.h>
#ifdef _WIN32
#include <windows.h>
#endif
#ifdef __linux__
#include <unistd.h>
#endif
#include "Correction/TDC/tdc_diagnostic.h"
typedef uint32_t UINT32;
typedef uint64_t UINT64;
typedef int32_t INT32;
typedef uint16_t UINT16;
typedef uintptr_t UINTPTR;
typedef int HD_RESULT;
#define HD_OK 0
#define HD_ERR_NG (-1)
#define TDC_TABLE_BYTES 32U
#define TDC_RAW_BYTES 16U
#define TDC_RAW_PIXELS 8U
#define TDC_CORRECTION_BANK_BYTES (2U * TDC_RAW_BYTES)
#define TDC_FILE_DCC "DCC_value.bin"
#define TDC_FILE_LC "LC_value.bin"
typedef UINTPTR HD_COMMON_MEM_VB_BLK;
typedef struct { UINTPTR phy_addr[1]; HD_COMMON_MEM_VB_BLK blk; UINT32 loff[1], ph[1]; } HD_VIDEO_FRAME;
#define HD_COMMON_MEM_VB_INVALID_BLK ((HD_COMMON_MEM_VB_BLK)-1)
#define HD_COMMON_MEM_COMMON_POOL 1
#define HD_COMMON_MEM_MEM_TYPE_CACHE 1
static UINT32 g_tdc_generation;
static int g_tdc_sensor_table_loaded, g_tdc_lens_table_loaded;
static float sensor=26, lens=25;
static int read_fail, lens_read_fail, save_fail, cache_fail;
static unsigned sensor_reads, lens_reads, cache_flushes;
static pthread_mutex_t read_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t read_cond = PTHREAD_COND_INITIALIZER;
static int hold_lens_read, lens_read_started;
static pthread_mutex_t g_manual_calibration_lock = PTHREAD_MUTEX_INITIALIZER;
static int g_manual_calibration_active;
static UINT64 time_ms = 1000;
static unsigned scheduler_clock_reads;
static UINT64 liveview_get_time_ms(void) { ++scheduler_clock_reads; return time_ms; }
static unsigned mock_blocks, mock_maps;
static int mock_fail_alloc, mock_fail_map;
static HD_COMMON_MEM_VB_BLK hd_common_mem_get_block(int pool, UINT32 size, int ddr)
{
    assert(pool == HD_COMMON_MEM_COMMON_POOL && ddr == 0);
    if (mock_fail_alloc) return HD_COMMON_MEM_VB_INVALID_BLK;
    void *block = malloc(size);
    assert(block);
    ++mock_blocks;
    return (UINTPTR)block;
}
static UINTPTR hd_common_mem_blk2pa(HD_COMMON_MEM_VB_BLK blk) { return blk; }
static void *hd_common_mem_mmap(int type, UINTPTR address, UINT32 size)
{
    assert(type == HD_COMMON_MEM_MEM_TYPE_CACHE && address && size);
    if (mock_fail_map) return (void *)-1;
    ++mock_maps;
    return (void *)address;
}
static HD_RESULT hd_common_mem_munmap(void *address, UINT32 size)
{
    assert(address && size && mock_maps);
    --mock_maps;
    return HD_OK;
}
static HD_RESULT hd_common_mem_release_block(HD_COMMON_MEM_VB_BLK blk)
{
    assert(blk != HD_COMMON_MEM_VB_INVALID_BLK && blk && mock_blocks);
    free((void *)blk);
    --mock_blocks;
    return HD_OK;
}
static int sensor_temp_read(float *v) { ++sensor_reads; *v=sensor; return read_fail ? -1 : 0; }
static int lens_temp_read(float *v)
{
    pthread_mutex_lock(&read_lock);
    lens_read_started = 1;
    pthread_cond_signal(&read_cond);
    while (hold_lens_read) pthread_cond_wait(&read_cond, &read_lock);
    pthread_mutex_unlock(&read_lock);
    ++lens_reads;
    *v = lens;
    return lens_read_fail ? -1 : 0;
}
static int hd_common_mem_flush_cache(void *p, UINT32 n)
{
    assert(p && n==TDC_CORRECTION_BANK_BYTES);
    ++cache_flushes;
    return cache_fail ? HD_ERR_NG : HD_OK;
}
static int config_file_commit(const char *temporary, const char *target)
{
    if (save_fail) return -1;
#ifdef _WIN32
    return MoveFileExA(temporary, target, MOVEFILE_REPLACE_EXISTING) ? 0 : -1;
#else
    return rename(temporary, target);
#endif
}
static void write_slopes(const float *slopes) {
    FILE *file=fopen("received.bin","wb");
    assert(file && fwrite(slopes, 1, TDC_TABLE_BYTES, file) == TDC_TABLE_BYTES);
    assert(!fclose(file));
}
'''
MAIN = r'''
#define plus ((UINT16 *)g_tdc.correction[g_tdc_active_bank].va)
#define minus (plus + TDC_RAW_PIXELS)

static void wait_for_job(int expect_ready)
{
    pthread_mutex_lock(&g_tdc_update_lock);
    while (g_tdc_update.state == TDC_QUEUED || g_tdc_update.state == TDC_BUILDING)
        pthread_cond_wait(&g_tdc_update_cond, &g_tdc_update_lock);
    assert(g_tdc_update.state == (expect_ready ? TDC_READY : TDC_IDLE));
    pthread_mutex_unlock(&g_tdc_update_lock);
}

static void assert_gfx_correction(unsigned expected_bank, unsigned ops, UINT16 first, UINT16 second)
{
    UINT16 raw[TDC_RAW_PIXELS] = {2000, 2000, 1, 65534, 0, 65535, 3, 65534};
    UINT16 result[TDC_RAW_PIXELS] = {0};
    UINT16 padded[24] = {0};
    memcpy(padded, raw, 8);
    memcpy(padded + 12, raw + 4, 8);
    HD_VIDEO_FRAME input = {{(UINTPTR)padded}, 1, {24}, {2}}, output;
    mock_runtime_planes[0] = (UINTPTR)padded;
    mock_runtime_planes[1] = g_tdc.correction[expected_bank].pa;
    mock_runtime_planes[2] = mock_runtime_planes[1] + TDC_RAW_BYTES;
    mock_runtime_planes[3] = g_tdc.scratch.pa;
    mock_runtime_planes[4] = (UINTPTR)result;
    mock_runtime_ops = ops;
    mock_gfx_phase = 1;
    assert(tdc_apply(&input, &output, (UINTPTR)result, 2, 4, 2) == HD_OK);
    assert(mock_gfx_phase == 1 + !!(ops & TDC_OP_SUBTRACT) + !!(ops & TDC_OP_ADD));
    assert(output.loff[0] == (ops ? 8 : 24) && output.ph[0] == 2);
    if (!ops) {
        assert(output.phy_addr[0] == input.phy_addr[0] && output.blk == input.blk && result[0] == 0);
    } else {
        assert(output.phy_addr[0] == (UINTPTR)result && output.blk == 2);
        assert(result[0] == first && result[1] == second);
        for (unsigned i = 0; i < TDC_RAW_PIXELS; ++i) {
            int subtracted = raw[i] < plus[i] ? 0 : raw[i] - plus[i];
            int corrected = subtracted + minus[i];
            assert(result[i] == (corrected > 65535 ? 65535 : corrected));
        }
    }
}

static void tdc_set_reference_temperatures_tenths(int sensor, int lens)
{
    tdc_set_parameters(1, 1, sensor, lens);
}

static int tdc_get_reference_temperatures(float *sensor, float *lens)
{
    unsigned components;
    return tdc_get_correction_status(sensor, lens, &components);
}

int main(void) {
    float dcc[8]={1,-2,3,-4,5,-6,7,-8}, lc[8]={0};
    UINT16 correction[2][2 * TDC_RAW_PIXELS]={0}, scratch[TDC_RAW_PIXELS];
    g_tdc.sensor.va=dcc; g_tdc.lens.va=lc;
    for (unsigned bank = 0; bank < 2; ++bank) {
        g_tdc.correction[bank].va = correction[bank];
        g_tdc.correction[bank].pa = (UINTPTR)correction[bank];
    }
    g_tdc.scratch.pa=(UINTPTR)scratch;
    assert(tdc_update_correction_table() == HD_OK && !tdc_is_active() && !sensor_reads && !lens_reads);
    g_tdc_sensor_table_loaded = g_tdc_lens_table_loaded = 1;
    assert(tdc_update_correction_table() == HD_OK && !tdc_is_active() && !sensor_reads && !lens_reads);
    tdc_set_reference_temperatures_tenths(250, 250);
    read_fail=1;
    assert(tdc_update_correction_table()<0 && !tdc_is_active());
    read_fail=0;
    assert(tdc_update_correction_table()==0 && g_tdc_generation==1);
    assert(tdc_is_active());
    assert(plus[6]==7 && minus[7]==8);
    assert(cache_flushes == 1);
    assert(tdc_update_correction_table()==0 && g_tdc_generation==1 && cache_flushes == 1);
    sensor=24;
    assert(tdc_update_correction_table()==0 && g_tdc_generation==2);
    assert(plus[7]==8 && minus[6]==7 && !minus[7] && !plus[6]);
    sensor=25;
    cache_fail=1;
    assert(tdc_update_correction_table()<0 && g_tdc_generation==2);
    assert_gfx_correction(g_tdc_active_bank, TDC_OP_SUBTRACT | TDC_OP_ADD, 2001, 1998);
    cache_fail=0;
    assert(tdc_update_correction_table()==0 && g_tdc_generation==3);
    for (int i=0; i<8; ++i) assert(!plus[i] && !minus[i]);
    assert_gfx_correction(g_tdc_active_bank, 0, 2000, 2000);
    sensor=26;
    memset(dcc, 0, sizeof(dcc));
    dcc[0]=2; dcc[6]=7;
    assert(tdc_update_correction_table()==0);
    assert_gfx_correction(g_tdc_active_bank, TDC_OP_SUBTRACT, 1998, 2000);
    dcc[0]=-2; dcc[6]=0; dcc[7]=-7;
    assert(tdc_update_correction_table()==0);
    assert_gfx_correction(g_tdc_active_bank, TDC_OP_ADD, 2002, 2000);
    puts("PASS: empty, subtract-only, add-only and mixed banks issue only required calls and preserve saturation");
    dcc[0]=-40000; dcc[7]=40000;
    assert(tdc_update_correction_table()==0 && minus[0]==32768 && plus[7]==32767);
    UINT32 epoch=g_tdc_generation;
    read_fail=1;
    assert(tdc_update_correction_table()<0 && g_tdc_generation==epoch && minus[0]==32768);
    puts("PASS: real TDC writer clears both signs over full frame, versions actual changes and retains table on read failure");
    g_tdc_sensor_table_loaded = g_tdc_lens_table_loaded = 0;
    read_fail=0;
    lens_read_fail=1;
    unsigned prior_lens_reads=lens_reads;
    float uploaded[8]={1,-2,0,0,0,0,0,0};
    write_slopes(uploaded);
    assert(!tdc_install_table("received.bin",1,1) && tdc_table_loaded(1) && tdc_is_active());
    assert(!tdc_table_loaded(0) && plus[0]==1 && minus[1]==2 && g_tdc_generation==epoch+1);
    assert(!tdc_update_correction_table() && !tdc_reload_tables() && lens_reads==prior_lens_reads);
    puts("PASS: Sensor table alone applies on upload, update and reload, even when Lens temperature is unavailable");
    write_slopes(uploaded);
    assert(!strcmp(tdc_install_table("received.bin",0,1),"TDC_TEMPERATURE_READ_FAILED"));
    assert(!tdc_table_loaded(0) && g_tdc_generation==epoch+1);
    lens_read_fail=0;
    lens=27;
    assert(!tdc_install_table("received.bin",0,1) && tdc_is_active() && tdc_table_loaded(0));
    assert(plus[0]==3 && minus[1]==6 && g_tdc_generation==epoch+2);
    uploaded[0]=NAN;
    write_slopes(uploaded);
    assert(!strcmp(tdc_install_table("received.bin",1,1),"TDC_FORMAT_REJECTED"));
    uploaded[0]=10;
    write_slopes(uploaded);
    save_fail=1;
    assert(!strcmp(tdc_install_table("received.bin",1,1),"TDC_SAVE_FAILED"));
    assert(dcc[0]==1 && plus[0]==3 && g_tdc_generation==epoch+2);
    save_fail=0;
    assert(!tdc_reload_tables() && dcc[0]==1 && plus[0]==3 && g_tdc_generation==epoch+2);
    puts("PASS: two tables combine and failed temperature reads, invalid tables and failed saves retain correction");
    TDC_DIAGNOSTIC diagnostic;
    assert(!tdc_run_diagnostic(&diagnostic) && !mock_gfx_buffer && mock_gfx_phase == 4);
    assert(diagnostic.passed == TDC_DIAGNOSTIC_POINTS);
    assert(diagnostic.raw_in_dn == 2000 && diagnostic.points[5].drift_dn == 4.5f &&
        diagnostic.points[5].correction_dn == 5 && diagnostic.points[5].gfx_raw_dn == 1995 &&
        diagnostic.points[6].correction_dn == -5 && diagnostic.points[6].gfx_raw_dn == 2005);
    assert(dcc[0]==1 && plus[0]==3 && g_tdc_generation==epoch+2);
    mock_gfx_fault = 1;
    assert(!tdc_run_diagnostic(&diagnostic) && diagnostic.passed == 9);
    assert(!diagnostic.points[0].passed && diagnostic.points[0].gfx_raw_dn == 1991);
    mock_gfx_fault = 2;
    assert(!strcmp(tdc_run_diagnostic(&diagnostic),"TDC_DIAGNOSTIC_GFX_FAILED") && !mock_gfx_buffer);
    mock_gfx_fault = 0;
    tdc_print_diagnostic();
    /* Model startup with a valid Lens file and no Sensor calibration. */
    assert(!remove(TDC_FILE_DCC));
    g_tdc_sensor_table_loaded = g_tdc_lens_table_loaded = 0;
    read_fail=1;
    unsigned prior_sensor_reads=sensor_reads;
    assert(!tdc_reload_tables() && tdc_is_active() && !tdc_table_loaded(1) && tdc_table_loaded(0));
    assert(!tdc_update_correction_table() && sensor_reads==prior_sensor_reads && plus[0]==2 && minus[1]==4);
    puts("PASS: Lens table alone reloads and computes without reading Sensor temperature");

    memset(&g_tdc, 0, sizeof(g_tdc));
    mock_fail_alloc = 1;
    assert(init_thermal_TDC_mem() < 0 && exit_TDC_mem() == HD_OK && !mock_blocks && !mock_maps);
    mock_fail_alloc = 0;
    mock_fail_map = 1;
    assert(init_thermal_TDC_mem() < 0 && mock_blocks == 1 && !mock_maps);
    assert(exit_TDC_mem() == HD_OK && !mock_blocks && !mock_maps);
    mock_fail_map = 0;
    assert(init_thermal_TDC_mem() == HD_OK && mock_blocks == 5 && mock_maps == 4);
    assert(!g_tdc.scratch.va && !tdc_is_active());
    assert(tdc_update_correction_table() == HD_OK && tdc_is_active());
    epoch = g_tdc_generation;
    unsigned active_bank = g_tdc_active_bank;
    pthread_mutex_lock(&read_lock);
    hold_lens_read = 1;
    lens_read_started = 0;
    lens = 29;
    pthread_mutex_unlock(&read_lock);
    UINT64 next = time_ms;
    do {
        liveview_update_temperature_tables_locked(&next);
    } while (next == time_ms);
    assert(next == time_ms + 60000);
    pthread_mutex_lock(&read_lock);
    while (!lens_read_started) pthread_cond_wait(&read_cond, &read_lock);
    liveview_update_temperature_tables_locked(&next);
    assert(g_tdc_generation==epoch && g_tdc_active_bank==active_bank && plus[0]==2 && minus[1]==4);
    assert_gfx_correction(active_bank, TDC_OP_SUBTRACT | TDC_OP_ADD, 1998, 2004);
    hold_lens_read = 0;
    pthread_cond_signal(&read_cond);
    pthread_mutex_unlock(&read_lock);
    wait_for_job(1);
    assert(g_tdc_generation==epoch && g_tdc_active_bank==active_bank && plus[0]==2 && minus[1]==4);
    g_manual_calibration_active = 1;
    time_ms += 1000;
    liveview_update_temperature_tables_locked(&next);
    assert(next == time_ms + 60000 && g_tdc_generation == epoch && g_tdc_active_bank == active_bank);
    g_manual_calibration_active = 0;
    liveview_update_temperature_tables_locked(&next);
    assert(g_tdc_generation==epoch+1 && g_tdc_active_bank!=active_bank && plus[0]==4 && minus[1]==8);
    assert_gfx_correction(1U - active_bank, TDC_OP_SUBTRACT | TDC_OP_ADD, 1996, 2008);
    puts("PASS: blocked temperature read leaves the active table available and only RAW polling swaps the completed bank");

    unsigned previous_flushes = cache_flushes;
    assert(tdc_poll_update(1, time_ms));
    wait_for_job(0);
    assert(cache_flushes==previous_flushes && g_tdc_generation==epoch+1);
    lens = 30;
    cache_fail = 1;
    assert(tdc_poll_update(1, time_ms));
    wait_for_job(0);
    assert(!tdc_poll_update(0, time_ms) && g_tdc_generation==epoch+1 && plus[0]==4 && minus[1]==8);
    cache_fail = 0;
    assert(tdc_poll_update(1, time_ms));
    wait_for_job(1);
    tdc_pause_updates();
    assert(!tdc_poll_update(1, time_ms) && g_tdc_generation==epoch+1 && plus[0]==4 && minus[1]==8);
    tdc_resume_updates();
    assert(tdc_poll_update(1, time_ms));
    wait_for_job(1);
    assert(!tdc_poll_update(0, time_ms) && g_tdc_generation==epoch+2 && plus[0]==5 && minus[1]==10);
    puts("PASS: equal values skip publication, cache failures retain the active bank and pause discards superseded work");
    float sensor_reference, lens_reference;
    unsigned prior_lens_reads_for_reference = lens_reads;
    tdc_set_reference_temperatures_tenths(270, 250);
    assert(!tdc_poll_update(0, time_ms) && g_tdc_generation == epoch+2);
    assert(!tdc_get_reference_temperatures(&sensor_reference, &lens_reference));
    assert(sensor_reference == 27.0f && lens_reference == 25.0f && lens_reads == prior_lens_reads_for_reference);
    puts("PASS: changing a reference for a missing component updates readback without reading temperatures or refreshing FFC");
    assert(exit_TDC_mem() == HD_OK && !mock_blocks && !mock_maps && !tdc_is_active());
    puts("PASS: TDC allocation and cleanup handle partial failure, skip scratch mmap, and gate the first apply");

    uploaded[0] = 2;
    uploaded[1] = -3;
    write_slopes(uploaded);
    assert(!tdc_install_table("received.bin",1,0));
    assert(init_thermal_TDC_mem() == HD_OK);
    tdc_set_reference_temperatures_tenths(265, 280);
    read_fail = 0;
    sensor = 29;
    lens = 30;
    assert(!tdc_get_reference_temperatures(&sensor_reference, &lens_reference));
    assert(sensor_reference == 26.5f && lens_reference == 28.0f);
    assert(tdc_update_correction_table() == HD_OK && plus[0]==7 && minus[1]==12);
    char status[384];
    assert(!liveview_tdc_status(status, sizeof(status)));
    assert(strstr(status, "\"sensor_reference_temperature_c\":26.5"));
    assert(strstr(status, "\"lens_reference_temperature_c\":28.0"));
    lens = 31;
    while (!tdc_poll_update(1, time_ms)) {}
    wait_for_job(1);
    assert(!tdc_poll_update(0, time_ms) && plus[0]==8 && minus[1]==14);

    epoch = g_tdc_generation;
    tdc_set_reference_temperatures_tenths(275, 280);
    assert(!liveview_tdc_status(status, sizeof(status)));
    assert(strstr(status, "\"sensor_reference_temperature_c\":26.5"));
    assert(strstr(status, "\"reference_update_pending\":true"));
    pthread_mutex_lock(&read_lock);
    hold_lens_read = 1;
    lens_read_started = 0;
    pthread_mutex_unlock(&read_lock);
    assert(tdc_poll_update(0, time_ms));
    pthread_mutex_lock(&read_lock);
    while (!lens_read_started) pthread_cond_wait(&read_cond, &read_lock);
    tdc_set_reference_temperatures_tenths(280, 290);
    assert(!tdc_poll_update(0, time_ms) && g_tdc_generation == epoch && plus[0] == 8);
    hold_lens_read = 0;
    pthread_cond_signal(&read_cond);
    pthread_mutex_unlock(&read_lock);
    wait_for_job(0);
    assert(tdc_poll_update(0, time_ms) && g_tdc_generation == epoch && plus[0] == 8);
    wait_for_job(1);
    assert(!tdc_poll_update(0, time_ms) && g_tdc_generation == epoch+1 && plus[0] == 4 && minus[1] == 7);
    assert(!liveview_tdc_status(status, sizeof(status)));
    assert(strstr(status, "\"sensor_reference_temperature_c\":28.0"));
    assert(strstr(status, "\"lens_reference_temperature_c\":29.0"));
    assert(strstr(status, "\"reference_update_pending\":false"));

    lens_read_fail = 1;
    tdc_set_reference_temperatures_tenths(290, 290);
    assert(tdc_poll_update(0, time_ms));
    wait_for_job(0);
    assert(!tdc_poll_update(0, time_ms) && g_tdc_generation == epoch+1);
    assert(tdc_get_reference_temperatures(&sensor_reference, &lens_reference));
    assert(sensor_reference == 28.0f && lens_reference == 29.0f);
    lens_read_fail = 0;
    time_ms += 999;
    assert(!tdc_poll_update(1, time_ms));
    ++time_ms;
    assert(tdc_poll_update(0, time_ms));
    wait_for_job(1);
    assert(!tdc_poll_update(0, time_ms) && g_tdc_generation == epoch+2 && plus[0] == 2 && minus[1] == 4);
    puts("PASS: live reference edits bypass the interval, reject stale work and retry failed reads after 1 s");

    lens_read_fail = 1;
    tdc_set_parameters(0, 1, 290, 290);
    assert(tdc_poll_update(0, time_ms));
    wait_for_job(0);
    assert(!tdc_poll_update(0, time_ms));
    assert(tdc_active_components() == (TDC_COMPONENT_SENSOR | TDC_COMPONENT_LENS));
    lens_read_fail = 0;
    time_ms += 1000;
    assert(tdc_poll_update(0, time_ms));
    wait_for_job(1);
    assert(!tdc_poll_update(0, time_ms) && tdc_active_components() == TDC_COMPONENT_LENS);
    tdc_set_reference_temperatures_tenths(290, 290);
    assert(tdc_poll_update(0, time_ms));
    wait_for_job(1);
    assert(!tdc_poll_update(0, time_ms));
    assert(tdc_active_components() == (TDC_COMPONENT_SENSOR | TDC_COMPONENT_LENS));
    puts("PASS: disabling Sensor remains pending after a Lens sensor read failure");

    prior_lens_reads = lens_reads;
    lens_read_fail = 1;
    tdc_set_parameters(1, 0, 265, 280);
    assert(tdc_poll_update(0, time_ms));
    wait_for_job(1);
    assert(tdc_active_components() == (TDC_COMPONENT_SENSOR | TDC_COMPONENT_LENS));
    assert(!tdc_poll_update(0, time_ms) && tdc_active_components() == TDC_COMPONENT_SENSOR);
    assert(plus[0] == 5 && minus[1] == 8 && lens_reads == prior_lens_reads);
    assert(!liveview_tdc_status(status, sizeof(status)) && strstr(status, "\"sensor_active\":true"));
    assert(strstr(status, "\"lens_active\":false"));

    prior_sensor_reads = sensor_reads;
    read_fail = 1;
    lens_read_fail = 0;
    tdc_set_parameters(0, 1, 265, 280);
    assert(tdc_poll_update(0, time_ms));
    wait_for_job(1);
    assert(!tdc_poll_update(0, time_ms) && tdc_active_components() == TDC_COMPONENT_LENS);
    assert(plus[0] == 3 && minus[1] == 6 && sensor_reads == prior_sensor_reads);

    prior_lens_reads = lens_reads;
    lens_read_fail = 1;
    unsigned prior_generation = g_tdc_generation;
    write_slopes(uploaded);
    tdc_pause_updates();
    assert(!tdc_install_table("received.bin",1,1));
    tdc_resume_updates();
    assert(sensor_reads == prior_sensor_reads && lens_reads == prior_lens_reads);
    assert(g_tdc_generation == prior_generation && tdc_active_components() == TDC_COMPONENT_LENS);
    tdc_set_parameters(0, 0, 265, 280);
    assert(tdc_update_needed()); /* Commit the disable before dropping out of polling. */
    UINT64 next_update = time_ms + 60000;
    liveview_update_temperature_tables_locked(&next_update);
    assert(!tdc_is_active() && !tdc_update_needed());
    assert(sensor_reads == prior_sensor_reads && lens_reads == prior_lens_reads);
    unsigned prior_clock_reads = scheduler_clock_reads;
    pthread_mutex_lock(&g_manual_calibration_lock);
    liveview_update_temperature_tables_locked(&next_update);
    pthread_mutex_unlock(&g_manual_calibration_lock);
    assert(scheduler_clock_reads == prior_clock_reads && next_update == time_ms + 60000);

    tdc_set_parameters(0, 0, 266, 280);
    assert(tdc_update_needed()); /* Metadata edits must still be consumed in bypass. */
    liveview_update_temperature_tables_locked(&next_update);
    assert(!tdc_update_needed() && !tdc_is_active());
    assert(!tdc_get_reference_temperatures(&sensor_reference, &lens_reference));
    assert(sensor_reference == 26.6f && lens_reference == 28.0f);
    assert(sensor_reads == prior_sensor_reads && lens_reads == prior_lens_reads);
    uploaded[0] = 7;
    write_slopes(uploaded);
    tdc_pause_updates();
    assert(!tdc_install_table("received.bin",0,1));
    assert(!tdc_reload_tables() && !tdc_is_active());
    tdc_resume_updates();
    assert(sensor_reads == prior_sensor_reads && lens_reads == prior_lens_reads);
    lens_read_fail = 0;
    tdc_set_parameters(0, 1, 265, 280);
    assert(tdc_update_needed());
    next_update = time_ms + 1U;
    liveview_update_temperature_tables_locked(&next_update);
    assert(next_update == time_ms + 60000);
    wait_for_job(1);
    liveview_update_temperature_tables_locked(&next_update);
    assert(tdc_active_components() == TDC_COMPONENT_LENS && plus[0] == 21);
    puts("PASS: idle disabled TDC skips the clock and correction lock, while edits and re-enable resume polling");

    assert(exit_TDC_mem() == HD_OK && !mock_blocks && !mock_maps);
    puts("PASS: Sensor and Lens switch independently, bypass disabled reads and retain uploaded coefficients");
}
'''


def main():
    cc = shutil.which(os.environ.get("CC", "gcc"))
    assert cc
    env = dict(os.environ)
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env.get("PATH", "")
    source = (ROOT / "Correction/TDC/tdc.c").read_text(encoding="utf-8")
    a = source.index('static int16_t tdc_clip_correction')
    b = source.index('\nHD_RESULT tdc_apply(', a)
    reader = source[source.index('static int tdc_read_table_file'):source.index('static int tdc_show_sensor_temperature')]
    loaded = source[source.index('static unsigned tdc_component_mask'):source.index('static int tdc_read_table_file')]
    enable = source[source.index('static unsigned tdc_active_components'):source.index('HD_RESULT init_thermal_TDC_mem')]
    enable = 'static UINT32 g_tdc_interval_sec = 60U;\n' + enable
    storage = source[source.index('typedef struct {'):source.index('static UINT32 g_tdc_generation;')]
    retry_interval = next(line for line in source.splitlines() if line.startswith('#define TDC_SETTINGS_RETRY_MS'))
    lifecycle = source[source.index('HD_RESULT init_thermal_TDC_mem'):a]
    liveview = (ROOT / "Pipeline/liveview.c").read_text(encoding="utf-8")
    start = liveview.index("static void liveview_update_temperature_tables_locked")
    scheduler = liveview[start:liveview.index("/* Call under g_manual_calibration_lock", start)]
    start = liveview.index("int liveview_tdc_status(")
    status = ("static void liveview_control_lock(void) {}\nstatic void liveview_control_unlock(void) {}\n"
              "static int liveview_tdc_can_load_tables(void) { return 1; }\n" +
              liveview[start:liveview.index("const char *liveview_run_tdc_diagnostic", start)])
    wrapper = 'static const char *liveview_run_tdc_diagnostic(TDC_DIAGNOSTIC *out) { return tdc_run_diagnostic(out); }\n'
    with tempfile.TemporaryDirectory(prefix="tdc_epoch_") as name:
        tmp = Path(name)
        unit = tmp / "tdc.c"
        unit.write_text(PREFIX + GFX_MOCK + '\n' + REFERENCE_DEFAULT + '\n' + COMPONENT_DEFINES + '\n' +
                         retry_interval + '\n' + storage + wrapper + loaded + reader + enable + lifecycle +
                        source[a:b] + '\n#undef TDC_RAW_WIDTH\n#define TDC_RAW_WIDTH 4U\n#define TDC_RAW_HEIGHT 2U\n' +
                        source[b:] + scheduler + status + MAIN, encoding="utf-8")
        exe = tmp / "tdc.exe"
        subprocess.run([cc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-I", str(ROOT), str(unit),
                        "-pthread", "-lm", "-o", str(exe)], env=env, check=True)
        subprocess.run([str(exe)], env=env, check=True, cwd=tmp, timeout=10)


if __name__ == "__main__":
    main()
