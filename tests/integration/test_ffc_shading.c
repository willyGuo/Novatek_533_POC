#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include "hdal.h"
#include "Pipeline/liveview.h"
#include "Correction/BPR/bpr_table.h"

static int fail_rename, shutter_closed;
static int host_rename(const char *a, const char *b)
{
    assert(!shutter_closed); /* Publish only after successfully reopening. */
    if (fail_rename) { fail_rename=0; errno=EIO; return -1; }
#ifdef _WIN32
    return MoveFileExA(a,b,MOVEFILE_REPLACE_EXISTING) ? 0 : -1;
#else
    return rename(a,b);
#endif
}
#include <pthread.h>
static pthread_mutex_t read_gate = PTHREAD_MUTEX_INITIALIZER;
static int stall_payload;
static size_t host_fread(void *dst, size_t size, size_t count, FILE *fp)
{
    if (stall_payload && size == 1 && count == 16384 && ftell(fp) == 32 + 16384) {
        pthread_mutex_lock(&read_gate);
        pthread_mutex_unlock(&read_gate);
    }
    return fread(dst, size, count, fp);
}
#define fread host_fread
#define rename host_rename
#include "Correction/FFC/ffc.c"
#undef rename
#undef fread

static int gfx_calls, fail_gfx;
int vendor_gfx_grph_trigger(int id, VENDOR_GFX_GRPH_TRIGGER_PARAM *p)
{
    (void)id;
    ++gfx_calls;
    if (fail_gfx) { fail_gfx=0; return -7; }
    for (UINT32 y=0; y<p->images[0].height; ++y) {
        UINT16 *a=(UINT16 *)(p->images[0].dram_addr+y*p->images[0].lineoffset);
        UINT16 *b=(UINT16 *)(p->images[1].dram_addr+y*p->images[1].lineoffset);
        UINT16 *c=(UINT16 *)(p->images[2].dram_addr+y*p->images[2].lineoffset);
        for (UINT32 x=0; x<p->images[0].width/2; ++x) {
            int value=p->command==VENDOR_GFX_GRPH_CMD_MINUS_SHF ? a[x]-b[x] : a[x]+b[x];
            value=value<0 ? 0 : value>65535 ? 65535 : value;
            c[x]=(UINT16)(value>>p->property[0].data.property);
        }
    }
    return HD_OK;
}

#define RAW_SIZE_W FFC_SHADING_WIDTH
#define RAW_SIZE_H FFC_SHADING_HEIGHT
#define RAW_ACTIVE_X 0
#define RAW_ACTIVE_Y 0
#define SNAPSHOT_FRAME_BYTES BYTES
#define RAW_ACTIVE_W RAW_SIZE_W
#define RAW_ACTIVE_H RAW_SIZE_H
#define FFC_AVERAGE_FRAME_COUNT 4U
#define SHUTTER_CALIBRATION_PAUSED 1
#define PIXELS ((size_t)RAW_SIZE_W*RAW_SIZE_H)
#define BYTES (PIXELS*sizeof(UINT16))
#define RAW_INPUT_SLOT_COUNT 2U
typedef struct { UINTPTR pa, blk, va; } RAW_INPUT_SLOT;
typedef struct { HD_VIDEO_FRAME frames[FFC_AVERAGE_FRAME_COUNT]; UINT64 opened_ms; } STARTUP_FFC;
typedef struct {
    int cap_path, stop_requested;
    int startup_ffc_done;
    UINT64 startup_tdc_next_ms;
    RAW_INPUT_SLOT thermal_tdc_out, thermal_nuc_out, thermal_ffc_out;
    RAW_INPUT_SLOT raw_input_slots[RAW_INPUT_SLOT_COUNT], thermal_lut_source;
    UINTPTR thermal_k_frame_pa, thermal_b_plus_pa, thermal_b_minus_pa;
    UINTPTR thermal_nuc_minus_pa, thermal_nuc_plus_pa;
} VIDEO_LIVEVIEW;
static pthread_mutex_t g_shutter_calibration_lock=PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t g_manual_calibration_lock=PTHREAD_MUTEX_INITIALIZER;
static int g_manual_calibration_active, bpr_capture_active, g_shutter_reschedule;
static int liveview_bpr_capture_active(void) { return bpr_capture_active; }
static unsigned g_weighted_history_generation, g_shutter_close_wait_ms;
static unsigned g_correction_calibration_generation;
static int nuc_enabled=1, tdc_enabled, temp_updates;
static int pulled, released, held, drained, open_calls, close_calls, reads;
static int fail_pull, fail_nuc, fail_read, fail_open, stop_at;
static int raw_constant=-1, vary_raw, padded_rows;
static int replay, replay_nuc, shutter_fault;
static void liveview_set_shutter_fault(int fault) { shutter_fault=fault; }
static HD_RESULT tdc_update_correction_table(void) { return HD_OK; }
static UINT32 tdc_get_interval_sec(void) { return 60; }
#define HD_COMMON_MEM_DMA_TO_DEVICE 1
static HD_RESULT hd_common_mem_cache_sync(void *p, UINT32 n, int dir) {
    assert(!held && p && n==BYTES && dir==HD_COMMON_MEM_DMA_TO_DEVICE);
    return hd_common_mem_flush_cache(p,n);
}
static UINT16 *raw_frame, *nuc_frame, *scratch, *plus, *minus, *out, *intermediate;
static VIDEO_LIVEVIEW *running_stream;
int nuc_is_enabled(void) { return nuc_enabled; }
int tdc_is_enabled(void) { return tdc_enabled; }
int tdc_is_active(void) { return tdc_enabled; }
UINT32 nuc_correction_generation(void) { return 1; }
UINT32 tdc_correction_generation(void) { return 1; }
static void liveview_update_temperature_tables_locked(UINT64 *next)
{ ++temp_updates; *next=1; }
static UINT32 gfx_elapsed, elapsed_ms, wait_closed, wait_open;
static int shutter_outlier, fail_diagnostic;
static UINT64 liveview_get_time_ms(void) { return 1000 + elapsed_ms; }
static void liveview_sleep_ms(UINT32 ms)
{
    if (shutter_closed) wait_closed += ms;
    else wait_open += ms;
}
static int gpio_shutter_open(void)
{
    ++open_calls;
    if (open_calls==fail_open) return -1;
    shutter_closed=0;
    return 0;
}
static int gpio_shutter_close(void) { ++close_calls; shutter_closed=1; return 0; }
static int hd_videocap_pull_out_buf(int path, HD_VIDEO_FRAME *f, int timeout)
{
    (void)path;
    assert(!held);
    if (timeout==0 && ++drained%3==0) return HD_ERR_UNDERRUN;
    if (++pulled==fail_pull) return -9;
    for (size_t i=0; i<PIXELS; ++i)
        raw_frame[i]=(raw_constant>=0 ? raw_constant : shutter_closed ? (i%2 ? 795 : 805) : (i%2 ? 1010 : 990))
            + (vary_raw ? pulled : 0);
    if (shutter_closed && shutter_outlier) raw_frame[17]=shutter_outlier;
    if (padded_rows) {
        for (UINT32 y=RAW_SIZE_H; y--;) {
            UINT16 *row=raw_frame+y*(RAW_SIZE_W+3U);
            memmove(row, raw_frame+y*RAW_SIZE_W, RAW_SIZE_W*sizeof(UINT16));
            row[RAW_SIZE_W]=row[RAW_SIZE_W+1]=row[RAW_SIZE_W+2]=0;
        }
    }
    f->phy_addr[0]=(UINTPTR)raw_frame;
    f->blk=(UINTPTR)raw_frame;
    f->loff[0]=(RAW_SIZE_W+(padded_rows ? 3U : 0U))*2;
    f->timestamp=(UINT64)pulled*33333U;
    held=1;
    if (pulled==stop_at) running_stream->stop_requested=1;
    return 0;
}
static int hd_videocap_release_out_buf(int path, HD_VIDEO_FRAME *f)
{ (void)path; (void)f; assert(held); held=0; ++released; return 0; }
HD_RESULT tdc_apply(HD_VIDEO_FRAME *in, HD_VIDEO_FRAME *output,
    UINTPTR pa, HD_COMMON_MEM_VB_BLK blk, UINT32 w, UINT32 h)
{ (void)pa; (void)blk; (void)w; (void)h; *output=*in; return 0; }
HD_RESULT nuc_apply(HD_VIDEO_FRAME *in, HD_VIDEO_FRAME *output, UINTPTR k,
    UINTPTR bp, UINTPTR bm, UINTPTR nm, UINTPTR np, UINTPTR dst,
    HD_COMMON_MEM_VB_BLK blk, UINT32 w, UINT32 h)
{
    (void)k; (void)bp; (void)bm; (void)nm; (void)np; (void)dst; (void)blk; (void)w; (void)h;
    if (fail_nuc) return -8;
    if (replay) {
        assert(!held && !shutter_closed && in->loff[0]==RAW_SIZE_W*2);
        assert(((UINT16 *)in->phy_addr[0])[0]==808+replay_nuc);
        ++replay_nuc;
    }
    for (size_t i=0; i<PIXELS; ++i) nuc_frame[i]=((UINT16 *)in->phy_addr[0])[i]+20;
    *output=*in; output->phy_addr[0]=(UINTPTR)nuc_frame;
    return 0;
}
typedef struct { const UINT16 *data; UINT32 stride; } RAW_CPU_READ;
static int mapped;
static int raw_cpu_read_open(VIDEO_LIVEVIEW *stream, const HD_VIDEO_FRAME *f, RAW_CPU_READ *read)
{
    (void)stream;
    assert((replay ? !held : held) && !mapped);
    if (++reads==fail_read) return HD_ERR_NG;
    read->data=(const UINT16 *)f->phy_addr[0];
    read->stride=f->loff[0];
    mapped=1;
    return HD_OK;
}
static int raw_cpu_read_close(VIDEO_LIVEVIEW *stream, const RAW_CPU_READ *read)
{
    (void)stream; (void)read;
    assert((replay ? !held : held) && mapped);
    mapped=0;
    return HD_OK;
}
static int liveview_run_ffc_gfx_test(VIDEO_LIVEVIEW *s, UINT32 stride)
{
    (void)s; (void)stride;
    assert(!shutter_closed && !held);
    elapsed_ms += gfx_elapsed;
    return fail_diagnostic ? -1 : 0;
}
static int liveview_cap_pull(VIDEO_LIVEVIEW *s, HD_VIDEO_FRAME *f, int timeout)
{ return hd_videocap_pull_out_buf(s->cap_path,f,timeout); }
static int liveview_cap_release(VIDEO_LIVEVIEW *s)
{ return hd_videocap_release_out_buf(s->cap_path,NULL); }
static inline int liveview_is_stopping(const VIDEO_LIVEVIEW *s) { return s->stop_requested; }
static void liveview_request_fault_stop(VIDEO_LIVEVIEW *s, int shutter_fault)
{ assert(!shutter_fault); s->stop_requested=1; }
#include FFC_WORKER_SOURCE
static pthread_mutex_t g_liveview_lifecycle_lock=PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t g_ffc_test_lock=PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_ffc_test_cond=PTHREAD_COND_INITIALIZER;
static struct { int running; } g_liveview;
static int g_ffc_test_pending, g_ffc_test_running, g_ffc_test_result;
static int g_ffc_enable_after_test, g_ffc_test_worker_active;
static LIVEVIEW_FFC_RAW_CAPTURE *g_ffc_test_capture;
void liveview_set_shutter_close_wait_ms(unsigned int ms) { g_shutter_close_wait_ms=ms; }
static void reset_capture(VIDEO_LIVEVIEW *stream);
#include FFC_CONTROL_SOURCE
static void test_ffc_controls(VIDEO_LIVEVIEW *stream, UINT64 *next)
{
    UINT64 deadline=0;
    g_liveview.running=1; g_ffc_test_worker_active=1;
    assert(ffc_init_table()==0);
    assert(liveview_set_ffc_enabled(1)==2 && g_ffc_test_pending && g_ffc_enable_after_test==1);
    assert(!ffc_is_enabled());
    assert(liveview_set_ffc_enabled(0)==0 && g_ffc_enable_after_test==-1);
    assert(ffc_update_table_from_raw((UINTPTR)scratch,RAW_SIZE_W*2,0,0,RAW_SIZE_W,RAW_SIZE_H, NULL)==0);
    liveview_finish_ffc_test(0);
    assert(!ffc_is_enabled() && !g_ffc_test_pending && !g_ffc_enable_after_test);
    assert(liveview_set_ffc_enabled(1)==0 && ffc_is_enabled());
    assert(ffc_init_table()==0);
    assert(liveview_set_ffc_enabled(1)==2);
    liveview_finish_ffc_test(-1);
    assert(!ffc_is_enabled() && !ffc_table_is_ready() && !g_ffc_enable_after_test);
    ffc_set_enabled(1);
    assert(liveview_set_shutter_interval_sec(0)==0);
    assert(liveview_prepare_shutter_interval(&deadline)==0 && !deadline);
    assert(liveview_set_shutter_interval_sec(10)==0);
    assert(liveview_prepare_shutter_interval(&deadline)==0 && deadline==11000);
    /* Simulate a control command after the worker decided the timer was due. */
    reset_capture(stream);
    assert(liveview_set_shutter_interval_sec(0)==0 && deadline==11000);
    assert(liveview_run_shutter_calibration_cycle(stream,next,0,0,NULL)==SHUTTER_CALIBRATION_PAUSED);
    assert(!close_calls && !open_calls && !pulled);
    assert(liveview_prepare_shutter_interval(&deadline)==0 && !deadline);
    assert(liveview_set_shutter_interval_sec(10)==0);
    assert(liveview_prepare_shutter_interval(&deadline)==0 && deadline==11000);
    assert(liveview_set_shutter_interval_sec(2)==0);
    assert(liveview_run_shutter_calibration_cycle(stream,next,0,0,NULL)==SHUTTER_CALIBRATION_PAUSED);
    assert(!close_calls && !open_calls && !pulled);
    assert(liveview_prepare_shutter_interval(&deadline)==0 && deadline==3000);
    g_manual_calibration_active=1;
    assert(liveview_prepare_shutter_interval(&deadline)==1);
    g_manual_calibration_active=0;
    bpr_capture_active=1;
    assert(liveview_prepare_shutter_interval(&deadline)==1);
    reset_capture(stream);
    assert(liveview_run_shutter_calibration_cycle(stream,next,0,1,NULL)==SHUTTER_CALIBRATION_PAUSED);
    assert(liveview_run_shading_calibration(stream,next)<0 && !pulled && !close_calls);
    bpr_capture_active=0;
    assert(liveview_apply_shutter_close_wait_ms(250)==0 && g_shutter_close_wait_ms==250);
    assert(liveview_apply_shutter_close_wait_ms(0)<0);
    g_liveview.running=0;
    assert(liveview_set_ffc_enabled(0)==1 && ffc_is_enabled());
    assert(liveview_set_shutter_interval_sec(0)==1 && ffc_get_shutter_interval_sec()==2);
    assert(liveview_apply_shutter_close_wait_ms(300)==1 && g_shutter_close_wait_ms==250);
    /* One-time startup calibration remains available with correction/periodic both off. */
    ffc_set_enabled(0); ffc_set_shutter_interval_sec(0);
    reset_capture(stream);
    assert(liveview_run_shutter_calibration_cycle(stream,next,0,1,NULL)==0);
    assert(reads==4 && ffc_table_is_ready() && !ffc_is_enabled() && !shutter_closed);
    puts("PASS: real FFC controller queue/cancel/auto-enable/failure, stopped CFG-only updates, interval reschedule and startup independence");
}


static FFC_FRAME_STATE apply(const UINT16 *input)
{
    HD_VIDEO_FRAME in={0}, result={0};
    FFC_FRAME_STATE applied;
    in.phy_addr[0]=(UINTPTR)input;
    in.loff[0]=RAW_SIZE_W*2;
    assert(ffc_apply(&in,&result,(UINTPTR)plus,(UINTPTR)minus,(UINTPTR)intermediate,
        (UINTPTR)out,(UINTPTR)out,RAW_SIZE_W,RAW_SIZE_H,&applied,0,0)==0);
    assert(result.loff[0]==RAW_SIZE_W*2 && result.ph[0]==RAW_SIZE_H);
    assert(applied.table_ready);
    return applied;
}

static void reset_capture(VIDEO_LIVEVIEW *stream)
{
    assert(!held);
    pulled=released=drained=open_calls=close_calls=reads=temp_updates=0;
    elapsed_ms=gfx_elapsed=wait_closed=wait_open=0;
    shutter_outlier=fail_diagnostic=0;
    fail_pull=fail_nuc=fail_read=fail_open=stop_at=0;
    shutter_closed=0; stream->stop_requested=0;
    running_stream=stream;
}

static void test_startup_ffc(void)
{
    VIDEO_LIVEVIEW stream={0};
    STARTUP_FFC dark={0};
    RAW_INPUT_SLOT *slots[]={&stream.raw_input_slots[0], &stream.raw_input_slots[1],
                             &stream.thermal_ffc_out, &stream.thermal_lut_source};
    for (int i=0;i<4;++i) {
        UINTPTR address=(UINTPTR)malloc(BYTES);
        assert(address);
        *slots[i]=(RAW_INPUT_SLOT){address,address,address};
    }
    g_shutter_close_wait_ms=200;
    vary_raw=1;
    for (unsigned delay=0;delay<=300;delay+=150) {
        reset_capture(&stream);
        stream.startup_ffc_done=0;
        padded_rows=1;
        assert(!liveview_capture_startup_ffc(&stream,&dark,200));
        assert(wait_closed==200 && !wait_open && !held && !mapped && !shutter_closed);
        assert(pulled==6 && pulled==released && close_calls==1 && open_calls==1);
        for (int i=0;i<4;++i) {
            assert(dark.frames[i].phy_addr[0]==slots[i]->pa);
            assert(((UINT16 *)slots[i]->va)[PIXELS-1]==798+i);
        }
        memset(raw_frame,0,BYTES);
        padded_rows=0;
        elapsed_ms=delay;
        replay=1; replay_nuc=0;
        assert(!liveview_finish_startup_ffc(&stream,&dark));
        replay=0;
        assert(replay_nuc==4 && stream.startup_ffc_done && stream.startup_tdc_next_ms);
        assert(wait_open==(delay<200 ? 200-delay : 0) && pulled==8 && released==8);
        assert(!held && !mapped && open_calls==1 && close_calls==1);
    }
    vary_raw=0;
    for (int failure=0; failure<5; ++failure) {
        reset_capture(&stream);
        stream.startup_ffc_done=shutter_fault=0;
        if (failure==0) fail_pull=5;
        if (failure==1) fail_read=2;
        if (failure==2) fail_cache_after=3;
        if (failure==3) stop_at=4;
        if (failure==4) fail_open=1;
        assert(liveview_capture_startup_ffc(&stream,&dark,200)<0 && !stream.startup_ffc_done);
        assert(!held && !mapped && open_calls==1 && close_calls==1);
        assert(shutter_fault==(failure==4) && shutter_closed==shutter_fault);
    }
    reset_capture(&stream);
    assert(!liveview_capture_startup_ffc(&stream,&dark,200));
    fail_nuc=1;
    assert(liveview_finish_startup_ffc(&stream,&dark)<0 && !stream.startup_ffc_done);
    assert(!held && !mapped && !shutter_closed && pulled==released);
    for (int i=0;i<4;++i) free((void *)slots[i]->va);
    puts("PASS: four independent dark frames, one shutter cycle, remaining settle and failure cleanup");
}

static void test_shading_upload(void)
{
    unsigned char *bin = malloc(FFC_SHADING_FILE_BYTES);
    assert(bin);
    FILE *original = fopen(FFC_SHADING_PATH, "rb");
    assert(original && fread(bin, 1, FFC_SHADING_FILE_BYTES, original) == FFC_SHADING_FILE_BYTES);
    fclose(original);
    char stage[512];
    FILE *upload = config_file_stage(FFC_SHADING_PATH, stage, sizeof(stage));
    assert(upload);
    bin[FFC_SHADING_FILE_BYTES - 1] ^= 1;
    assert(fwrite(bin, 1, FFC_SHADING_FILE_BYTES, upload) == FFC_SHADING_FILE_BYTES);
    assert(fclose(upload) == 0);
    assert(!strcmp(ffc_install_shading_file(stage), "FFC_SHADING_FORMAT_REJECTED"));
    remove(stage);
    assert(ffc_shading_is_ready() && g_shading_correction[0] == -15);

    /* The old integer-DN profile must not load into a Q3 session. */
    bin[FFC_SHADING_FILE_BYTES - 1] ^= 1;
    assert(bin[8] == 3);
    bin[8] = 2;
    upload = config_file_stage(FFC_SHADING_PATH, stage, sizeof(stage));
    assert(upload && fwrite(bin, 1, FFC_SHADING_FILE_BYTES, upload) == FFC_SHADING_FILE_BYTES);
    assert(fclose(upload) == 0);
    assert(!strcmp(ffc_install_shading_file(stage), "FFC_SHADING_FORMAT_REJECTED"));
    remove(stage);
    bin[8] = 3;
    /* A valid table may use the other TDC mode; loading leaves the switch alone. */
    bin[24] ^= 1;
    bin[28] ^= 1;
    upload = config_file_stage(FFC_SHADING_PATH, stage, sizeof(stage));
    assert(upload && fwrite(bin, 1, FFC_SHADING_FILE_BYTES, upload) == FFC_SHADING_FILE_BYTES);
    assert(fclose(upload) == 0 && ffc_install_shading_file(stage) == NULL);
    assert(g_shading_tdc == 1 && !ffc_is_shading_enabled() && g_shading_dirty);
    ffc_bind_runtime((UINTPTR)plus,(UINTPTR)minus,(UINT32)BYTES);
    assert(ffc_shading_is_ready() && g_shading_tdc == 1);
    free(bin);
}

static void test_ffc_zero_offset_planes(void)
{
    const UINT32 stride = RAW_SIZE_W * sizeof(UINT16);
    HD_VIDEO_FRAME in = {.blk = 1, .loff = {stride}, .ph = {RAW_SIZE_H},
        .phy_addr = {(UINTPTR)nuc_frame}};
    HD_VIDEO_FRAME result = {0};
    for (size_t i = 0; i < PIXELS; ++i) {
        raw_frame[i] = scratch[i] = 100;
        nuc_frame[i] = i % 2 ? 65535 : 0;
    }
    scratch[0] = 101;
    assert(ffc_shading_calibrate(raw_frame, scratch, 0, NULL) == 0);
    ffc_set_shading_input_mode(1, 0);
    ffc_set_shading_enabled(0);
    assert(ffc_update_table_from_raw((UINTPTR)scratch, stride, 0, 0, RAW_SIZE_W, RAW_SIZE_H, NULL) == 0);

    for (int i = 0; i < 5; ++i) {
        if (i == 1) ffc_set_shading_enabled(1); /* Shading cancels the sole positive offset. */
        if (i == 2) in.ph[0] = 0; /* Still materialize the usual output descriptor. */
        if (i == 3) {
            in.ph[0] = RAW_SIZE_H;
            assert(ffc_update_table_from_raw((UINTPTR)raw_frame, stride, 0, 0, RAW_SIZE_W, RAW_SIZE_H, NULL) == 0);
        }
        if (i == 4) ffc_set_shading_enabled(0);
        nuc_frame[0] = i == 3 ? 65535 : 0;
        gfx_calls = 0;
        assert(ffc_apply(&in, &result, (UINTPTR)plus, (UINTPTR)minus, (UINTPTR)intermediate,
            (UINTPTR)out, 2, RAW_SIZE_W, RAW_SIZE_H, NULL, 0, 0) == HD_OK);
        const int forwarded = i == 1 || i == 4;
        assert(gfx_calls == !forwarded);
        assert(result.phy_addr[0] == (UINTPTR)(forwarded ? nuc_frame : out));
        assert(result.blk == (forwarded ? 1 : 2));
        assert(result.loff[0] == stride && result.ph[0] == RAW_SIZE_H);
        assert(!memcmp((const void *)result.phy_addr[0], nuc_frame, BYTES));
    }
    nuc_frame[0] = 100;
    ffc_set_shading_enabled(1);
    gfx_calls = 0;
    assert(ffc_apply(&in, &result, (UINTPTR)plus, (UINTPTR)minus, (UINTPTR)intermediate,
        (UINTPTR)out, 2, RAW_SIZE_W, RAW_SIZE_H, NULL, 0, 0) == HD_OK);
    assert(gfx_calls == 1 && out[0] == 101 && out[1] == 65535);

    /* Direct VCAP -> FFC with the 648 receiver, no upstream NUC or TDC.
       Check both the single and the dual pass with a non-image tail. */
    static UINT16 wide[RAW_SIZE_H][RAW_SIZE_W + 8];
    for (unsigned y=0; y<RAW_SIZE_H; ++y) {
        memcpy(wide[y], nuc_frame + y * RAW_SIZE_W, stride);
        for (unsigned x=RAW_SIZE_W; x<RAW_SIZE_W+8; ++x) wide[y][x] = 2800;
    }
    in.phy_addr[0] = (UINTPTR)wide;
    in.loff[0] = sizeof(wide[0]);
    assert(ffc_apply(&in, &result, (UINTPTR)plus, (UINTPTR)minus, (UINTPTR)intermediate,
        (UINTPTR)out, 2, RAW_SIZE_W, RAW_SIZE_H, NULL, 0, 0) == HD_OK);
    assert(result.loff[0] == stride && out[0] == 101);
    assert(!memcmp(out+1, nuc_frame+1, BYTES-sizeof(UINT16)));
    ffc_set_shading_enabled(0);
    scratch[0] = 101;
    scratch[1] = 99;
    assert(ffc_update_table_from_raw((UINTPTR)scratch, stride, 0, 0, RAW_SIZE_W, RAW_SIZE_H, NULL) == 0);
    gfx_calls = 0;
    assert(ffc_apply(&in, &result, (UINTPTR)plus, (UINTPTR)minus, (UINTPTR)intermediate,
        (UINTPTR)out, 2, RAW_SIZE_W, RAW_SIZE_H, NULL, 0, 0) == HD_OK);
    assert(gfx_calls == 2 && out[0] == 99 && out[1] == 65535);
    assert(!memcmp(out+2, nuc_frame+2, BYTES-2*sizeof(UINT16)));
    scratch[1] = 100;
    in.phy_addr[0] = (UINTPTR)nuc_frame;
    /* A layout without a shading base still tracks zero planes on table writes. */
    ffc_bind_runtime((UINTPTR)plus, (UINTPTR)minus, 4 * sizeof(UINT16));
    assert(!g_shading_base);
    in.loff[0] = 4 * sizeof(UINT16);
    in.ph[0] = 1;
    assert(ffc_update_table_from_raw((UINTPTR)scratch, in.loff[0], 0, 0, 4, 1, NULL) == 0);
    gfx_calls = 0;
    assert(ffc_apply(&in, &result, (UINTPTR)plus, (UINTPTR)minus, (UINTPTR)intermediate,
        (UINTPTR)out, 2, 4, 1, NULL, 0, 0) == HD_OK);
    assert(gfx_calls == 1 && out[0] == 99);
    assert(ffc_update_table_from_raw((UINTPTR)raw_frame, in.loff[0], 0, 0, 4, 1, NULL) == 0);
    gfx_calls = 0;
    assert(ffc_apply(&in, &result, (UINTPTR)plus, (UINTPTR)minus, (UINTPTR)intermediate,
        (UINTPTR)out, 2, 4, 1, NULL, 0, 0) == HD_OK);
    assert(gfx_calls == 0 && result.phy_addr[0] == in.phy_addr[0]);
    puts("PASS: FFC bypass preserves packed RAW and lease, one-sided passes retain clipping, shading republish refreshes flags");
}

int main(void)
{
    plus=calloc(PIXELS,2); minus=calloc(PIXELS,2); out=calloc(PIXELS,2);
    intermediate=calloc(PIXELS,2); raw_frame=calloc((RAW_SIZE_W+3U)*RAW_SIZE_H,sizeof(*raw_frame));
    nuc_frame=calloc(PIXELS,2); scratch=calloc(PIXELS,2);
    assert(plus && minus && out && intermediate && raw_frame && nuc_frame && scratch);
    ffc_bind_runtime((UINTPTR)plus,(UINTPTR)minus,(UINT32)BYTES);
    assert(ffc_init_table()==0 && !ffc_shading_is_ready());
    for (size_t i=0; i<PIXELS; ++i) {
        raw_frame[i]=i%2 ? 1010 : 990;
        scratch[i]=i%2 ? 795 : 805;
    }
    assert(ffc_update_table_from_raw((UINTPTR)scratch,RAW_SIZE_W*2,0,0,RAW_SIZE_W,RAW_SIZE_H, NULL)==0);
    ffc_set_shading_input_mode(1,0);
    assert(ffc_shading_calibrate(raw_frame,scratch,0, NULL)==0);
    assert(g_shading_correction[0]==-15 && g_shading_correction[1]==15);
    test_shading_upload();
    assert(ffc_shading_calibrate(raw_frame,scratch,0, NULL)==0);
    assert(ffc_update_table_from_raw((UINTPTR)scratch,RAW_SIZE_W*2,0,0,RAW_SIZE_W,RAW_SIZE_H, NULL)==0);
    ffc_set_shading_input_mode(1,0);
    ffc_set_shading_enabled(1);
    for (int repeat=0; repeat<3; ++repeat) {
        apply(raw_frame);
        for (size_t i=0; i<PIXELS; ++i) assert(out[i]==1000);
        assert(ffc_shading_is_active());
    }
    const FFC_FRAME_STATE before_toggle = ffc_set_shading_input_mode(1, 0);
    assert(before_toggle.table_ready);
    ffc_set_shading_enabled(2); /* Same normalized value, no full table rebuild. */
    assert(!g_shading_dirty && apply(raw_frame).table_generation==before_toggle.table_generation);
    ffc_set_shading_enabled(0);
    const FFC_FRAME_STATE requested = ffc_set_shading_input_mode(1, 0);
    assert(requested.table_ready && requested.table_generation == before_toggle.table_generation);
    ffc_set_shading_enabled(0); /* Same value must not cancel a pending rebuild. */
    assert(g_shading_dirty);
    const FFC_FRAME_STATE rebuilt = apply(raw_frame);
    assert(rebuilt.table_ready && rebuilt.table_generation != requested.table_generation);
    ffc_set_shading_enabled(0);
    assert(!g_shading_dirty && apply(raw_frame).table_generation == rebuilt.table_generation);
    assert(out[0]==985 && out[1]==1015 && !ffc_shading_is_active());
    ffc_set_shading_enabled(1);
    ffc_set_shading_input_mode(0,0); apply(raw_frame);
    assert(out[0]==985 && !ffc_shading_is_active());
    ffc_set_shading_input_mode(1,1); apply(raw_frame);
    assert(out[0]==985 && !ffc_shading_is_active());
    ffc_set_shading_input_mode(1,0); apply(raw_frame);
    assert(out[0]==1000 && ffc_shading_is_active());
    for (size_t i=0; i<PIXELS; ++i) scratch[i]=i%2 ? 65535 : 0;
    assert(ffc_update_table_from_raw((UINTPTR)scratch,RAW_SIZE_W*2,0,0,RAW_SIZE_W,RAW_SIZE_H, NULL)==0);
    assert(!ffc_shading_is_active()); /* Whole-image fallback for base+C overflow. */
    assert(plus[1]==32767 && minus[0]==32767);
    ffc_set_shading_enabled(0);
    for (size_t i=0; i<PIXELS; ++i) { scratch[i]=65535; raw_frame[i]=40000; }
    scratch[0]=0;
    assert(ffc_update_table_from_raw((UINTPTR)scratch,RAW_SIZE_W*2,0,0,RAW_SIZE_W,RAW_SIZE_H, NULL)==0);
    apply(raw_frame);
    assert(minus[0]==32768 && out[0]==65535);
    assert(ffc_compare_gfx_samples((UINTPTR)raw_frame,(UINTPTR)out,RAW_SIZE_W*2,
        0,0,RAW_SIZE_W,RAW_SIZE_H,2)==0);
    ffc_set_shading_enabled(1);
    for (size_t i=0; i<PIXELS; ++i) { raw_frame[i]=i%2 ? 1010 : 990; scratch[i]=i%2 ? 795 : 805; }
    fail_rename=1;
    assert(ffc_shading_calibrate(raw_frame,scratch,0, NULL)<0);
    assert(g_shading_correction[0]==-15);
    raw_frame[0]=0; scratch[0]=65535;
    assert(ffc_shading_calibrate(raw_frame,scratch,0, NULL)<0);
    assert(g_shading_correction[0]==-15); /* Invalid C is never published. */
    ffc_bind_runtime((UINTPTR)plus,(UINTPTR)minus,(UINT32)BYTES);
    assert(ffc_shading_is_ready()); /* Failed save retained previous disk table. */
    /* Stall the second payload chunk, including across a rebind. */
    pthread_mutex_lock(&read_gate);
    stall_payload = 1;
    ffc_bind_runtime((UINTPTR)plus,(UINTPTR)minus,(UINT32)BYTES);
    assert(!ffc_shading_is_ready() && g_shading_base && ffc_init_table()==0);
    assert(shading_load.abandoned && shading_load.running);
    assert(__atomic_load_n(&shading_load.bytes, __ATOMIC_RELAXED)==16384);
    ffc_bind_runtime(0,0,0);
    ffc_bind_runtime((UINTPTR)plus,(UINTPTR)minus,(UINT32)BYTES);
    assert(!ffc_shading_is_ready() && shading_load.abandoned);
    pthread_mutex_unlock(&read_gate);
    pthread_mutex_lock(&shading_load.lock);
    while (shading_load.running)
        pthread_cond_wait(&shading_load.done, &shading_load.lock);
    pthread_mutex_unlock(&shading_load.lock);
    stall_payload = 0;
    assert(!ffc_shading_is_ready());
    ffc_bind_runtime((UINTPTR)plus,(UINTPTR)minus,(UINT32)BYTES);
    assert(ffc_shading_is_ready());
    puts("PASS: stalled shading read falls back, rejects late table and retries on restart");
    FILE *fp=fopen(FFC_SHADING_PATH,"r+b"); assert(fp);
    assert(fseek(fp,32,SEEK_SET)==0); fputc(0,fp); fclose(fp);
    ffc_bind_runtime((UINTPTR)plus,(UINTPTR)minus,(UINT32)BYTES);
    assert(!ffc_shading_is_ready()); /* Checksum rejects corrupted payload. */
    VIDEO_LIVEVIEW stream={0}; UINT64 next=0;
    stream.thermal_ffc_out.va=(UINTPTR)scratch;
    reset_capture(&stream);
    unsigned weighted_generation=g_weighted_history_generation;
    assert(liveview_run_shading_calibration(&stream,&next)==0);
    assert(!shutter_closed && !held && pulled==released && reads==64);
    assert(open_calls==2 && close_calls==1 && temp_updates==1);
    assert(pulled==64+3*2 && drained==9); /* Three drains, no extra blocking pulls. */
    assert(ffc_shading_is_ready() && g_weighted_history_generation==weighted_generation+1);
    assert(g_shading_correction[0]==-15 && g_shading_correction[1]==15);
    assert(plus[0]==0 && minus[0]==10 && plus[1]==10 && minus[1]==0);
    UINT32 previous=ffc_shading_checksum(g_shading_correction);
    reset_capture(&stream); fail_nuc=1;
    assert(liveview_run_shading_calibration(&stream,&next)<0);
    assert(!held && !shutter_closed && pulled==released);
    assert(ffc_shading_checksum(g_shading_correction)==previous);
    reset_capture(&stream); fail_read=40; /* Fail during closed-shutter set. */
    assert(liveview_run_shading_calibration(&stream,&next)<0);
    assert(!held && !shutter_closed && pulled==released);
    assert(ffc_shading_checksum(g_shading_correction)==previous);
    reset_capture(&stream); fail_open=2; /* Reopen fails once; cleanup retries. */
    assert(liveview_run_shading_calibration(&stream,&next)<0);
    assert(!held && !shutter_closed && pulled==released && open_calls==3);
    assert(ffc_shading_checksum(g_shading_correction)==previous);
    reset_capture(&stream); stop_at=25;
    assert(liveview_run_shading_calibration(&stream,&next)<0);
    assert(!held && !shutter_closed && pulled==released);
    assert(ffc_shading_checksum(g_shading_correction)==previous);
    reset_capture(&stream); nuc_enabled=0;
    assert(liveview_run_shading_calibration(&stream,&next)<0 && !pulled && !open_calls);
    nuc_enabled=1; g_manual_calibration_active=1;
    assert(liveview_run_shading_calibration(&stream,&next)<0 && !pulled);
    g_manual_calibration_active=0;
    reset_capture(&stream);
    assert(liveview_run_shutter_calibration_cycle(&stream,&next,0,0,NULL)==0);
    assert(!held && !shutter_closed && pulled==released && reads==4);
    assert(pulled==4+2*2 && drained==6);
    test_startup_ffc();
    reset_capture(&stream);
    g_shutter_close_wait_ms=200;
    gfx_elapsed=50;
    vary_raw=1;
    LIVEVIEW_FFC_RAW_CAPTURE diagnostic={.frame_bytes=BYTES};
    diagnostic.frames=malloc(2U*LIVEVIEW_FFC_RAW_COUNT*BYTES);
    assert(diagnostic.frames);
    assert(liveview_run_shutter_calibration_cycle(&stream,&next,1,0,&diagnostic)==0);
    assert(diagnostic.count==4 && diagnostic.shutter_reopened && !shutter_closed);
    assert(pulled==released && reads==8);
    assert(pulled==8 && wait_open==150 && wait_closed==200);
    unsigned sum=0;
    for (unsigned i=0; i<diagnostic.count; ++i) {
        UINT16 *original=(UINT16 *)(diagnostic.frames+2*i*BYTES);
        UINT16 *input=(UINT16 *)((unsigned char *)original+BYTES);
        assert(original[0] == 805+diagnostic.timestamp_us[i]/33333U);
        assert(input[0] == original[0]+20);
        if (i) assert(diagnostic.timestamp_us[i] > diagnostic.timestamp_us[i-1]);
        sum+=input[0];
    }
    assert(scratch[0]==sum/diagnostic.count);
    reset_capture(&stream);
    fail_cache_after = 3; /* Both table planes published, diagnostic input still dirty. */
    assert(liveview_run_shutter_calibration_cycle(&stream,&next,1,0,NULL)<0);
    assert(stream.stop_requested && !shutter_closed && !held && pulled==released);
    reset_capture(&stream);
    nuc_enabled=0; padded_rows=1; diagnostic.count=0; diagnostic.shutter_reopened=0;
    assert(liveview_run_shutter_calibration_cycle(&stream,&next,1,0,&diagnostic)==0);
    assert(diagnostic.count==4 && diagnostic.shutter_reopened && !mapped && reads==4);
    for (unsigned i=0; i<diagnostic.count; ++i) {
        UINT16 *original=(UINT16 *)(diagnostic.frames+2*i*BYTES);
        assert(!memcmp(original, (unsigned char *)original+BYTES, BYTES));
        for (UINT32 y=0; y<RAW_SIZE_H; ++y)
            assert(original[y*RAW_SIZE_W]==805+diagnostic.timestamp_us[i]/33333U);
    }
    free(diagnostic.frames);
    vary_raw=0;
    puts("PASS: exact four original and pre-FFC samples, matching timestamps, reopen and average");
    padded_rows=0; nuc_enabled=1;
    reset_capture(&stream);
    raw_constant=800; shutter_outlier=2800; gfx_elapsed=220;
    assert(liveview_run_shutter_calibration_cycle(&stream,&next,1,0,NULL)==0);
    assert(!wait_open && wait_closed==200 && drained==6);
    assert(bpr_cpu_active() && scratch[17]==2820 && scratch[16]==820);
    bpr_apply(scratch,RAW_SIZE_W);
    assert(scratch[17]==820);
    reset_capture(&stream);
    shutter_outlier=2800;
    assert(liveview_run_shutter_calibration_cycle(&stream,&next,1,0,NULL)==0);
    assert(scratch[17]==2820 && bpr_cpu_active()); /* Not hidden by the preceding plan. */
    reset_capture(&stream);
    fail_open=1;
    assert(liveview_run_shutter_calibration_cycle(&stream,&next,1,0,NULL)<0 && bpr_cpu_active());
    reset_capture(&stream);
    fail_diagnostic=1;
    assert(liveview_run_shutter_calibration_cycle(&stream,&next,1,0,NULL)<0 && bpr_cpu_active());
    reset_capture(&stream);
    fail_pull=4;
    assert(liveview_run_shutter_calibration_cycle(&stream,&next,0,0,NULL)<0);
    assert(!shutter_closed && !held && open_calls==1 && bpr_cpu_active());
    reset_capture(&stream);
    assert(liveview_run_shutter_calibration_cycle(&stream,&next,0,0,NULL)==0);
    assert(!bpr_cpu_active());
    reset_capture(&stream);
    fail_pull=7; /* post-open drain fails after the entire sample set */
    shutter_outlier=2800;
    assert(liveview_run_shutter_calibration_cycle(&stream,&next,0,0,NULL)<0);
    assert(!bpr_cpu_active() && !held && !shutter_closed);
    assert(!bpr_set_enabled(0)); /* Dynamic-only Shading still excludes the outlier. */
    reset_capture(&stream);
    shutter_outlier=2800;
    assert(liveview_run_shading_calibration(&stream,&next)==0);
    assert(drained==9 && pulled==70 && reads==64 && bpr_cpu_active());
    assert(g_shading_correction[17]==0 && g_shading_correction[18]==0);
    assert(!bpr_set_enabled(1));
    bpr_set_runtime_enabled(0);
    assert(!bpr_cpu_active() && bpr_is_enabled());
    reset_capture(&stream);
    shutter_outlier=2800;
    assert(liveview_run_shutter_calibration_cycle(&stream,&next,0,0,NULL)==0);
    assert(!bpr_cpu_active() && ffc_table_is_ready() && !shutter_closed);
    assert(!bpr_set_enabled(0));
    bpr_set_runtime_enabled(1);
    assert(!bpr_cpu_active());
    reset_capture(&stream);
    shutter_outlier=100; /* Including one low point would floor the mean from 820 to 819. */
    assert(liveview_run_shutter_calibration_cycle(&stream,&next,0,0,NULL)==0);
    assert(bpr_cpu_active() && g_shading_base[16]==0 && g_shading_base[17]==-700);
    g_liveview.running=1;
    UINT64 deadline=0;
    assert(!liveview_set_ffc_enabled(0) && !ffc_is_enabled());
    assert(!liveview_prepare_shutter_interval(&deadline) && !deadline);
    assert(bpr_runtime_is_enabled() && bpr_cpu_active() && !bpr_is_enabled());
    scratch[16]=800; scratch[17]=100; scratch[18]=840;
    bpr_apply(scratch,RAW_SIZE_W);
    assert(scratch[17]==820);
    assert(!liveview_set_ffc_enabled(1) && ffc_is_enabled() && bpr_cpu_active());
    assert(!liveview_prepare_shutter_interval(&deadline) && deadline);
    g_liveview.running=0;
    puts("PASS: runtime-only FFC and Shading exclusions, dynamic repairs persist through FFC off/on");
    reset_capture(&stream);
    assert(liveview_run_shutter_calibration_cycle(&stream,&next,0,0,NULL)==0);
    assert(!bpr_set_enabled(1) && !bpr_cpu_active()); /* Latest FFC found no dynamic points. */
    bpr_clear_table();
    puts("PASS: drain only, reopen before processing, overlap wait, refresh raw dynamic mask on success");
    padded_rows=1;
    reset_capture(&stream); raw_constant=65535; nuc_enabled=0;
    memset(scratch,0x5a,BYTES);
    assert(liveview_run_shutter_calibration_cycle(&stream,&next,0,0,NULL)==0);
    for (size_t i=0; i<PIXELS; ++i) assert(scratch[i]==0x5a5a && plus[i]==0 && minus[i]==0);
    reset_capture(&stream);
    UINT32 *sum32=liveview_collect_ffc_sum(&stream,32,NULL,NULL);
    assert(sum32);
    UINT16 *mean32=liveview_ffc_average(sum32,32);
    assert(mean32);
    for (size_t i=0; i<PIXELS; ++i) assert(mean32[i]==65535);
    free(sum32);
    free(mean32);
    assert(pulled==released && reads==32);
    padded_rows=0; raw_constant=-1; nuc_enabled=1;
    puts("PASS: 4/32-frame UINT32 averages retain full UINT16 without RAW14 saturation");
    gfx_calls=0; fail_gfx=1;
    HD_VIDEO_FRAME in={0}, result={0}; in.phy_addr[0]=(UINTPTR)raw_frame;
    assert(ffc_apply(&in,&result,(UINTPTR)plus,(UINTPTR)minus,(UINTPTR)intermediate,
        (UINTPTR)out,(UINTPTR)out,RAW_SIZE_W,RAW_SIZE_H,NULL,0,0)==-7 && gfx_calls==1);
    ffc_set_upstream_state(1,0,1,1,0);
    assert(ffc_update_table_from_raw((UINTPTR)scratch,RAW_SIZE_W*2,0,0,RAW_SIZE_W,RAW_SIZE_H, NULL)==0);
    const FFC_FRAME_STATE ready = ffc_set_shading_input_mode(1, 0);
    assert(ready.table_ready);
    const FFC_FRAME_STATE prepared = ffc_prepare_live_frame(1,0,1,2,0);
    assert(prepared.table_ready && prepared.table_generation == ready.table_generation);
    const FFC_FRAME_STATE invalidated = ffc_prepare_live_frame(1,0,2,2,0);
    assert(!invalidated.table_ready && ffc_refresh_is_required());
    assert(invalidated.table_generation != ready.table_generation);
    assert(ffc_update_table_from_raw((UINTPTR)scratch,RAW_SIZE_W*2,0,0,RAW_SIZE_W,RAW_SIZE_H, NULL)==0);
    assert(ffc_table_is_ready() && !ffc_refresh_is_required());
    ffc_set_shutter_interval_sec(0);
    assert(ffc_get_shutter_interval_sec()==0);
    ffc_set_startup_enabled(0); assert(!ffc_is_startup_enabled());
    ffc_set_startup_enabled(1); assert(ffc_is_startup_enabled());
    assert(liveview_poll_corrections(&next));
    assert(ffc_update_table_from_raw((UINTPTR)scratch,RAW_SIZE_W*2,0,0,RAW_SIZE_W,RAW_SIZE_H, NULL)==0);
    assert(!liveview_poll_corrections(&next));
    test_ffc_controls(&stream,&next);
    fail_cache_after = 2;
    assert(ffc_update_table_from_raw((UINTPTR)scratch,RAW_SIZE_W*2,0,0,RAW_SIZE_W,RAW_SIZE_H, NULL)<0);
    assert(!ffc_table_is_ready() && ffc_refresh_is_required());
    gfx_calls=0;
    assert(ffc_apply(&in,&result,(UINTPTR)plus,(UINTPTR)minus,(UINTPTR)intermediate,
        (UINTPTR)out,(UINTPTR)out,RAW_SIZE_W,RAW_SIZE_H,NULL,0,0)<0 && !gfx_calls);
    assert(ffc_update_table_from_raw((UINTPTR)scratch,RAW_SIZE_W*2,0,0,RAW_SIZE_W,RAW_SIZE_H, NULL)==0);
    ffc_set_shading_enabled(!ffc_is_shading_enabled());
    assert(g_shading_dirty);
    fail_cache_after = 2;
    assert(ffc_apply(&in,&result,(UINTPTR)plus,(UINTPTR)minus,(UINTPTR)intermediate,
        (UINTPTR)out,(UINTPTR)out,RAW_SIZE_W,RAW_SIZE_H,NULL,0,0)<0 && !gfx_calls);
    assert(!ffc_table_is_ready() && !ffc_shading_is_active() && ffc_refresh_is_required());
    assert(ffc_update_table_from_raw((UINTPTR)scratch,RAW_SIZE_W*2,0,0,RAW_SIZE_W,RAW_SIZE_H, NULL)==0);
    assert(ffc_table_is_ready() && !ffc_refresh_is_required());
    puts("PASS: partial FFC cache sync blocks GFX until both planes are synchronized");
    test_ffc_zero_offset_planes();
    ffc_bind_runtime(0,0,0);
    assert(!g_shading_base && !g_shading_correction && !ffc_table_is_ready());
    free(plus); free(minus); free(out); free(intermediate);
    free(raw_frame); free(nuc_frame); free(scratch);
    puts("PASS: shading math/sign, no repeated merge, mode gating, save rollback, reload/checksum and GFX failure");
    puts("PASS: upstream invalidation/rebuild, startup flag and interval zero");
    puts("PASS: real 32+32 RAW worker, transition drain, NUC/TDC freeze, frame release, cancellation/reopen/failure cleanup");
}
