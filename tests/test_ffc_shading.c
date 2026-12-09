#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include "hdal.h"
#include "Pipeline/liveview.h"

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
#define rename host_rename
#include "Correction/FFC/ffc.c"
#undef rename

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
#define RAW_ACTIVE_W RAW_SIZE_W
#define RAW_ACTIVE_H RAW_SIZE_H
#define FFC_AVERAGE_FRAME_COUNT 4U
#define SHUTTER_CALIBRATION_PAUSED 1
#define PIXELS ((size_t)RAW_SIZE_W*RAW_SIZE_H)
#define BYTES (PIXELS*sizeof(UINT16))
typedef struct {
    int cap_path, cap_exit;
    UINTPTR thermal_tdc_out_pa, thermal_tdc_out_blk;
    UINTPTR thermal_k_frame_pa, thermal_b_plus_pa, thermal_b_minus_pa;
    UINTPTR thermal_nuc_minus_pa, thermal_nuc_plus_pa;
    UINTPTR thermal_nuc_out_pa, thermal_nuc_out_blk;
    UINTPTR thermal_ffc_out_va;
    void *agc_weighted_workspace;
} VIDEO_LIVEVIEW;
static pthread_mutex_t g_shutter_calibration_lock=PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t g_manual_calibration_lock=PTHREAD_MUTEX_INITIALIZER;
static int g_manual_calibration_active, bpr_capture_active;
static int liveview_bpr_capture_active(void) { return bpr_capture_active; }
static unsigned g_weighted_history_generation, g_shutter_close_wait_ms;
static unsigned g_correction_calibration_generation;
static int nuc_enabled=1, tdc_enabled, temp_updates, weighted_resets;
static int pulled, released, held, drained, open_calls, close_calls, copied;
static int fail_pull, fail_nuc, fail_copy, fail_open, stop_at;
static int raw_constant=-1, vary_raw;
static UINT16 *raw_frame, *nuc_frame, *scratch, *plus, *minus, *out, *intermediate;
static VIDEO_LIVEVIEW *running_stream;
static void agc_weighted_state_reset(void *p) { (void)p; ++weighted_resets; }
int nuc_is_enabled(void) { return nuc_enabled; }
int tdc_is_enabled(void) { return tdc_enabled; }
int tdc_is_active(void) { return tdc_enabled; }
UINT32 nuc_correction_generation(void) { return 1; }
UINT32 tdc_correction_generation(void) { return 1; }
static void liveview_update_temperature_tables_if_needed(UINT64 *next)
{ ++temp_updates; *next=1; }
static void liveview_sleep_ms(UINT32 ms) { (void)ms; }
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
    f->phy_addr[0]=(UINTPTR)raw_frame;
    f->blk=(UINTPTR)raw_frame;
    f->loff[0]=RAW_SIZE_W*2;
    f->timestamp=(UINT64)pulled*33333U;
    held=1;
    if (pulled==stop_at) running_stream->cap_exit=1;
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
    for (size_t i=0; i<PIXELS; ++i) nuc_frame[i]=((UINT16 *)in->phy_addr[0])[i]+20;
    *output=*in; output->phy_addr[0]=(UINTPTR)nuc_frame;
    return 0;
}
static int copy_active_raw_frame(VIDEO_LIVEVIEW *stream, const HD_VIDEO_FRAME *f,
    unsigned char *buf, UINT32 bytes)
{
    (void)stream;
    assert(held && bytes==BYTES);
    if (++copied==fail_copy) return -1;
    memcpy(buf,(void *)f->phy_addr[0],bytes);
    return 0;
}
static int liveview_update_ffc_table_from_average(VIDEO_LIVEVIEW *s, UINT32 stride)
{ return ffc_update_table_from_raw(s->thermal_ffc_out_va,stride,0,0,RAW_SIZE_W,RAW_SIZE_H); }
static int liveview_run_ffc_gfx_test(VIDEO_LIVEVIEW *s, UINT32 stride)
{ (void)s; (void)stride; return 0; }
static int liveview_cap_pull(VIDEO_LIVEVIEW *s, HD_VIDEO_FRAME *f, int timeout)
{ return hd_videocap_pull_out_buf(s->cap_path,f,timeout); }
static int liveview_cap_release(VIDEO_LIVEVIEW *s, HD_VIDEO_FRAME *f)
{ return hd_videocap_release_out_buf(s->cap_path,f); }
#include FFC_WORKER_SOURCE
static pthread_mutex_t g_liveview_lifecycle_lock=PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t g_ffc_test_lock=PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_ffc_test_cond=PTHREAD_COND_INITIALIZER;
static struct { int running; } g_liveview;
static int g_ffc_test_pending, g_ffc_test_running, g_ffc_test_result;
static int g_ffc_test_kind, g_ffc_enable_after_test, g_ffc_test_worker_active;
static LIVEVIEW_FFC_RAW_CAPTURE *g_ffc_test_capture;
static int g_shutter_reschedule_after_manual_calibration;
static UINT64 g_shutter_next_calibration_ms;
static UINT64 liveview_get_time_ms(void) { return 1000; }
void liveview_set_shutter_close_wait_ms(unsigned int ms) { g_shutter_close_wait_ms=ms; }
static void reset_capture(VIDEO_LIVEVIEW *stream);
#include FFC_CONTROL_SOURCE
static void test_ffc_controls(VIDEO_LIVEVIEW *stream, UINT64 *next)
{
    int periodic=0;
    g_liveview.running=1; g_ffc_test_worker_active=1;
    assert(ffc_init_table()==0);
    assert(liveview_set_ffc_enabled(1)==2 && g_ffc_test_pending && g_ffc_enable_after_test==1);
    assert(!ffc_is_enabled());
    assert(liveview_set_ffc_enabled(0)==0 && g_ffc_enable_after_test==-1);
    assert(ffc_update_table_from_raw((UINTPTR)scratch,RAW_SIZE_W*2,0,0,RAW_SIZE_W,RAW_SIZE_H)==0);
    liveview_finish_ffc_test(0);
    assert(!ffc_is_enabled() && !g_ffc_test_pending && !g_ffc_enable_after_test);
    assert(liveview_set_ffc_enabled(1)==0 && ffc_is_enabled());
    assert(ffc_init_table()==0);
    assert(liveview_set_ffc_enabled(1)==2);
    liveview_finish_ffc_test(-1);
    assert(!ffc_is_enabled() && !ffc_table_is_ready() && !g_ffc_enable_after_test);
    ffc_set_enabled(1);
    assert(liveview_set_shutter_interval_sec(0)==0);
    assert(liveview_prepare_shutter_interval(&periodic)==0 && !periodic && !g_shutter_next_calibration_ms);
    assert(liveview_set_shutter_interval_sec(10)==0);
    assert(liveview_prepare_shutter_interval(&periodic)==0 && periodic && g_shutter_next_calibration_ms==11000);
    assert(liveview_set_shutter_interval_sec(2)==0);
    assert(liveview_prepare_shutter_interval(&periodic)==0 && g_shutter_next_calibration_ms==3000);
    g_manual_calibration_active=1;
    assert(liveview_prepare_shutter_interval(&periodic)==1);
    g_manual_calibration_active=0;
    bpr_capture_active=1;
    assert(liveview_prepare_shutter_interval(&periodic)==1);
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
    assert(copied==4 && ffc_table_is_ready() && !ffc_is_enabled() && !shutter_closed);
    puts("PASS: real FFC controller queue/cancel/auto-enable/failure, stopped CFG-only updates, interval reschedule and startup independence");
}


static void apply(const UINT16 *input)
{
    HD_VIDEO_FRAME in={0}, result={0};
    in.phy_addr[0]=(UINTPTR)input;
    in.loff[0]=RAW_SIZE_W*2;
    assert(ffc_apply(&in,&result,(UINTPTR)plus,(UINTPTR)minus,(UINTPTR)intermediate,
        (UINTPTR)out,(UINTPTR)out,RAW_SIZE_W,RAW_SIZE_H)==0);
    assert(result.loff[0]==RAW_SIZE_W*2 && result.ph[0]==RAW_SIZE_H);
}

static void reset_capture(VIDEO_LIVEVIEW *stream)
{
    assert(!held);
    pulled=released=drained=open_calls=close_calls=copied=temp_updates=0;
    fail_pull=fail_nuc=fail_copy=fail_open=stop_at=0;
    shutter_closed=0; stream->cap_exit=0;
    running_stream=stream;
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

    /* A valid table may use the other TDC mode; loading leaves the switch alone. */
    bin[FFC_SHADING_FILE_BYTES - 1] ^= 1;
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

int main(void)
{
    plus=calloc(PIXELS,2); minus=calloc(PIXELS,2); out=calloc(PIXELS,2);
    intermediate=calloc(PIXELS,2); raw_frame=calloc(PIXELS,2);
    nuc_frame=calloc(PIXELS,2); scratch=calloc(PIXELS,2);
    assert(plus && minus && out && intermediate && raw_frame && nuc_frame && scratch);
    ffc_bind_runtime((UINTPTR)plus,(UINTPTR)minus,(UINT32)BYTES);
    assert(ffc_init_table()==0 && !ffc_shading_is_ready());
    for (size_t i=0; i<PIXELS; ++i) {
        raw_frame[i]=i%2 ? 1010 : 990;
        scratch[i]=i%2 ? 795 : 805;
    }
    assert(ffc_update_table_from_raw((UINTPTR)scratch,RAW_SIZE_W*2,0,0,RAW_SIZE_W,RAW_SIZE_H)==0);
    ffc_set_shading_input_mode(1,0,0);
    assert(ffc_shading_calibrate(raw_frame,scratch,0)==0);
    assert(g_shading_correction[0]==-15 && g_shading_correction[1]==15);
    test_shading_upload();
    assert(ffc_shading_calibrate(raw_frame,scratch,0)==0);
    assert(ffc_update_table_from_raw((UINTPTR)scratch,RAW_SIZE_W*2,0,0,RAW_SIZE_W,RAW_SIZE_H)==0);
    ffc_set_shading_input_mode(1,0,0);
    ffc_set_shading_enabled(1);
    for (int repeat=0; repeat<3; ++repeat) {
        apply(raw_frame);
        for (size_t i=0; i<PIXELS; ++i) assert(out[i]==1000);
        assert(ffc_shading_is_active());
    }
    UINT32 epoch=ffc_shading_generation();
    ffc_set_shading_enabled(0);
    assert(ffc_shading_generation()==epoch); /* Requested does not mean rendered. */
    apply(raw_frame);
    assert(ffc_shading_generation()!=epoch);
    assert(out[0]==985 && out[1]==1015 && !ffc_shading_is_active());
    ffc_set_shading_enabled(1);
    ffc_set_shading_input_mode(0,0,0); apply(raw_frame);
    assert(out[0]==985 && !ffc_shading_is_active());
    ffc_set_shading_input_mode(1,1,0); apply(raw_frame);
    assert(out[0]==985 && !ffc_shading_is_active());
    ffc_set_shading_input_mode(1,0,0); apply(raw_frame);
    assert(out[0]==1000 && ffc_shading_is_active());
    for (size_t i=0; i<PIXELS; ++i) scratch[i]=i%2 ? 65535 : 0;
    assert(ffc_update_table_from_raw((UINTPTR)scratch,RAW_SIZE_W*2,0,0,RAW_SIZE_W,RAW_SIZE_H)==0);
    assert(!ffc_shading_is_active()); /* Whole-image fallback for base+C overflow. */
    assert(plus[1]==32767 && minus[0]==32767);
    ffc_set_shading_enabled(0);
    for (size_t i=0; i<PIXELS; ++i) { scratch[i]=65535; raw_frame[i]=40000; }
    scratch[0]=0;
    assert(ffc_update_table_from_raw((UINTPTR)scratch,RAW_SIZE_W*2,0,0,RAW_SIZE_W,RAW_SIZE_H)==0);
    apply(raw_frame);
    assert(minus[0]==32768 && out[0]==65535);
    assert(ffc_compare_gfx_samples((UINTPTR)raw_frame,(UINTPTR)out,RAW_SIZE_W*2,
        0,0,RAW_SIZE_W,RAW_SIZE_H,2)==0);
    ffc_set_shading_enabled(1);
    for (size_t i=0; i<PIXELS; ++i) { raw_frame[i]=i%2 ? 1010 : 990; scratch[i]=i%2 ? 795 : 805; }
    fail_rename=1;
    assert(ffc_shading_calibrate(raw_frame,scratch,0)<0);
    assert(g_shading_correction[0]==-15);
    raw_frame[0]=0; scratch[0]=65535;
    assert(ffc_shading_calibrate(raw_frame,scratch,0)<0);
    assert(g_shading_correction[0]==-15); /* Invalid C is never published. */
    ffc_bind_runtime((UINTPTR)plus,(UINTPTR)minus,(UINT32)BYTES);
    assert(ffc_shading_is_ready()); /* Failed save retained previous disk table. */
    FILE *fp=fopen(FFC_SHADING_PATH,"r+b"); assert(fp);
    assert(fseek(fp,32,SEEK_SET)==0); fputc(0,fp); fclose(fp);
    ffc_bind_runtime((UINTPTR)plus,(UINTPTR)minus,(UINT32)BYTES);
    assert(!ffc_shading_is_ready()); /* Checksum rejects corrupted payload. */
    VIDEO_LIVEVIEW stream={0}; UINT64 next=0;
    stream.thermal_ffc_out_va=(UINTPTR)scratch;
    stream.agc_weighted_workspace=&stream;
    reset_capture(&stream);
    assert(liveview_run_shading_calibration(&stream,&next)==0);
    assert(!shutter_closed && !held && pulled==released && copied==64);
    assert(open_calls==2 && close_calls==1 && temp_updates==1);
    assert(ffc_shading_is_ready() && weighted_resets);
    assert(g_shading_correction[0]==-15 && g_shading_correction[1]==15);
    assert(plus[0]==0 && minus[0]==10 && plus[1]==10 && minus[1]==0);
    UINT32 previous=ffc_shading_checksum(g_shading_correction);
    reset_capture(&stream); fail_nuc=1;
    assert(liveview_run_shading_calibration(&stream,&next)<0);
    assert(!held && !shutter_closed && pulled==released);
    assert(ffc_shading_checksum(g_shading_correction)==previous);
    reset_capture(&stream); fail_copy=40; /* Fail during closed-shutter set. */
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
    assert(!held && !shutter_closed && pulled==released && copied==4);
    reset_capture(&stream);
    vary_raw=1;
    LIVEVIEW_FFC_RAW_CAPTURE diagnostic={.frame_bytes=BYTES};
    diagnostic.frames=malloc(2U*LIVEVIEW_FFC_RAW_COUNT*BYTES);
    assert(diagnostic.frames);
    assert(liveview_run_shutter_calibration_cycle(&stream,&next,1,0,&diagnostic)==0);
    assert(diagnostic.count==4 && diagnostic.shutter_reopened && !shutter_closed);
    assert(pulled==released && copied==8);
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
    free(diagnostic.frames);
    vary_raw=0;
    puts("PASS: exact four original and pre-FFC samples, matching timestamps, reopen and average");
    reset_capture(&stream); raw_constant=65535; nuc_enabled=0;
    assert(liveview_capture_ffc_average(&stream,0,NULL,NULL)==0);
    for (size_t i=0; i<PIXELS; ++i) assert(scratch[i]==65535);
    reset_capture(&stream);
    assert(liveview_capture_ffc_average(&stream,0,scratch,NULL)==0);
    for (size_t i=0; i<PIXELS; ++i) assert(scratch[i]==65535);
    assert(pulled==released && copied==32);
    raw_constant=-1; nuc_enabled=1;
    puts("PASS: 4/32-frame UINT32 averages retain full UINT16 without RAW14 saturation");
    gfx_calls=0; fail_gfx=1;
    HD_VIDEO_FRAME in={0}, result={0}; in.phy_addr[0]=(UINTPTR)raw_frame;
    assert(ffc_apply(&in,&result,(UINTPTR)plus,(UINTPTR)minus,(UINTPTR)intermediate,
        (UINTPTR)out,(UINTPTR)out,RAW_SIZE_W,RAW_SIZE_H)==-7 && gfx_calls==1);
    ffc_set_upstream_state(1,0,1,1,0);
    assert(ffc_update_table_from_raw((UINTPTR)scratch,RAW_SIZE_W*2,0,0,RAW_SIZE_W,RAW_SIZE_H)==0);
    assert(ffc_table_is_ready());
    ffc_set_upstream_state(1,0,2,1,0);
    assert(!ffc_table_is_ready() && ffc_refresh_is_required());
    assert(ffc_update_table_from_raw((UINTPTR)scratch,RAW_SIZE_W*2,0,0,RAW_SIZE_W,RAW_SIZE_H)==0);
    assert(ffc_table_is_ready() && !ffc_refresh_is_required());
    ffc_set_shutter_interval_sec(0);
    assert(ffc_get_shutter_interval_sec()==0);
    ffc_set_startup_enabled(0); assert(!ffc_is_startup_enabled());
    ffc_set_startup_enabled(1); assert(ffc_is_startup_enabled());
    assert(liveview_ffc_needs_refresh());
    assert(ffc_update_table_from_raw((UINTPTR)scratch,RAW_SIZE_W*2,0,0,RAW_SIZE_W,RAW_SIZE_H)==0);
    assert(!liveview_ffc_needs_refresh());
    test_ffc_controls(&stream,&next);
    fail_cache_after = 2;
    assert(ffc_update_table_from_raw((UINTPTR)scratch,RAW_SIZE_W*2,0,0,RAW_SIZE_W,RAW_SIZE_H)<0);
    assert(!ffc_table_is_ready() && ffc_refresh_is_required());
    gfx_calls=0;
    assert(ffc_apply(&in,&result,(UINTPTR)plus,(UINTPTR)minus,(UINTPTR)intermediate,
        (UINTPTR)out,(UINTPTR)out,RAW_SIZE_W,RAW_SIZE_H)<0 && !gfx_calls);
    assert(ffc_update_table_from_raw((UINTPTR)scratch,RAW_SIZE_W*2,0,0,RAW_SIZE_W,RAW_SIZE_H)==0);
    ffc_set_shading_enabled(1);
    fail_cache_after = 2;
    assert(ffc_apply(&in,&result,(UINTPTR)plus,(UINTPTR)minus,(UINTPTR)intermediate,
        (UINTPTR)out,(UINTPTR)out,RAW_SIZE_W,RAW_SIZE_H)<0 && !gfx_calls);
    assert(!ffc_table_is_ready() && !ffc_shading_is_active() && ffc_refresh_is_required());
    assert(ffc_update_table_from_raw((UINTPTR)scratch,RAW_SIZE_W*2,0,0,RAW_SIZE_W,RAW_SIZE_H)==0);
    assert(ffc_table_is_ready() && !ffc_refresh_is_required());
    puts("PASS: partial FFC cache sync blocks GFX until both planes are synchronized");
    ffc_bind_runtime(0,0,0);
    assert(!g_shading_base && !g_shading_correction && !ffc_table_is_ready());
    free(plus); free(minus); free(out); free(intermediate);
    free(raw_frame); free(nuc_frame); free(scratch);
    puts("PASS: shading math/sign, no repeated merge, mode gating, save rollback, reload/checksum and GFX failure");
    puts("PASS: upstream invalidation/rebuild, startup flag and interval zero");
    puts("PASS: real 32+32 RAW worker, transition drain, NUC/TDC freeze, frame release, cancellation/reopen/failure cleanup");
}
