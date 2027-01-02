"""Execute the real Stop path against failing HDAL adapters and owned RAW slots."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]

PREFIX = r'''
#include <assert.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "Pipeline/Buffer/frame_lease.h"
static HD_RESULT atto640_input_stop(void) { return HD_OK; }
typedef struct { int unused; } UVC_OUTPUT;
typedef struct {
    int stop_requested, outputs_ready;
    pthread_t cap_thread_id, proc_thread_id;
    HD_PATH_ID proc_path, cap_path;
    FRAME_LEASE proc_lease, cap_lease;
    UVC_OUTPUT uvc_output;
    uint64_t raw_input_timestamp, raw_input_count;
    uintptr_t thermal_ffc_b_plus_va, thermal_ffc_b_minus_va;
    unsigned raw_input_next_slot;
} VIDEO_LIVEVIEW;
static int liveview_is_stopping(const VIDEO_LIVEVIEW *s) {
    return __atomic_load_n(&s->stop_requested,__ATOMIC_RELAXED);
}
typedef struct {
    VIDEO_LIVEVIEW stream[1];
    int initialized, running, result, common_inited, mem_inited;
    unsigned modules_inited;
    int isp_inited, thermal_frame_created;
    pthread_t nuc_thread_id;
    int nuc_thread_created;
    pthread_t ffc_thread_id;
    int ffc_thread_created;
    int module_open_attempted, cap_thread_created, proc_thread_created;
    int pseudo_started, snapshot_writer_started;
    int cap_started, proc_started;
} LIVEVIEW_CONTEXT;
static pthread_mutex_t g_raw_input_lock=PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_raw_input_cond=PTHREAD_COND_INITIALIZER;
static pthread_mutex_t g_raw_copy_lock=PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_raw_copy_cond=PTHREAD_COND_INITIALIZER;
static pthread_mutex_t g_shutter_calibration_lock=PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t g_manual_calibration_lock=PTHREAD_MUTEX_INITIALIZER;
static int g_raw_copy_pending, g_raw_copy_done, g_raw_copy_result;
static int g_manual_calibration_active, g_shutter_reschedule, fail_mem, fail_common, fail_pseudo, fail_isp;
static int fail_output, fail_vpe, fail_cap, fail_rawall, fail_close;
static int rawall_running, rawall_stops, frees, closes, output_stops;
static int cap_stops, module_exits, mem_exits, common_exits;
static int stop_requested, waiter_created, waiter_exited, encoder_quiescent, yuv_releases;
static pthread_mutex_t waiter_lock=PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t waiter_cond=PTHREAD_COND_INITIALIZER;
static VIDEO_LIVEVIEW *active_stream;
static int dsi_stop_requested;
static void output_route_request_stop(void) { dsi_stop_requested=1; }
static void nuc_calibration_cancel(void) {}
static void raw_recording_stop(const char *reason) { assert(reason); }
static void liveview_finish_ffc_test(int result) { assert(result==-1); }
static void uvc_output_request_stop(UVC_OUTPUT *output) {
    (void)output;
    pthread_mutex_lock(&waiter_lock);
    stop_requested=1;
    pthread_cond_broadcast(&waiter_cond);
    pthread_mutex_unlock(&waiter_lock);
}
static HD_RESULT uvc_output_stop(UVC_OUTPUT *output) {
    (void)output; ++output_stops;
    assert(dsi_stop_requested && stop_requested && (!waiter_created || waiter_exited));
    if (fail_output) return -10;
    encoder_quiescent=1;
    return HD_OK;
}
static int fail_dsi;
static HD_RESULT output_route_stop(void) { assert(encoder_quiescent); return fail_dsi ? -25 : HD_OK; }
static HD_RESULT display_test_pattern_stop(void) {
    assert(encoder_quiescent && !fail_dsi);
    return HD_OK;
}
static HD_RESULT vpe_mirror_stop(void) {
    assert(!fail_dsi);
    assert(encoder_quiescent);
    return fail_vpe ? -11 : HD_OK;
}
static HD_RESULT hd_videoproc_release_out_buf(HD_PATH_ID p,HD_VIDEO_FRAME *f) {
    (void)p; (void)f; assert(encoder_quiescent); ++yuv_releases; return HD_OK;
}
static HD_RESULT hd_videocap_release_out_buf(HD_PATH_ID p,HD_VIDEO_FRAME *f) {
    (void)p; (void)f; return HD_OK;
}
static HD_RESULT Pseudo_Uninit(void) { return fail_pseudo ? -23 : HD_OK; }
static void snapshot_writer_stop(void) {}
static HD_RESULT hd_videocap_stop(HD_PATH_ID path) {
    assert(path==2); ++cap_stops; return fail_cap ? -12 : HD_OK;
}
static HD_RESULT hd_videoproc_stop(HD_PATH_ID path) {
    assert(path==1); ++rawall_stops;
    /* No earlier Stop stage may have cleared hardware ownership. */
    assert(active_stream->raw_input_timestamp);
    if (fail_rawall) return -13;
    rawall_running=0;
    return HD_OK;
}
static HD_RESULT close_module(VIDEO_LIVEVIEW *s) {
    (void)s; ++closes; return fail_close ? -14 : HD_OK;
}
static void nuc_bind_capture_callback(void *p) { (void)p; }
static void nuc_bind_calibration_state_callback(void *p) { (void)p; }
static void bpr_clear_table(void) {}
static void nuc_bind_runtime(uintptr_t k,uintptr_t plus,uintptr_t minus,unsigned size,void *layout) {
    (void)k; (void)plus; (void)minus; (void)size; (void)layout;
}
static void ffc_bind_runtime(uintptr_t a,uintptr_t b,unsigned size) { (void)a; (void)b; (void)size; }
static HD_RESULT exit_thermal_frame(VIDEO_LIVEVIEW *s) {
    assert(!rawall_running);
    assert(!s->raw_input_timestamp && !s->raw_input_count);
    ++frees;
    return HD_OK;
}
static HD_RESULT exit_TDC_mem(void) { return HD_OK; }
static HD_RESULT exit_module(unsigned *count) {
    module_exits+=*count;
    *count=0;
    return HD_OK;
}
static HD_RESULT vendor_isp_uninit(void) { return fail_isp ? -24 : HD_OK; }
static HD_RESULT mem_exit(void) { ++mem_exits; return fail_mem ? -21 : HD_OK; }
static HD_RESULT hd_common_uninit(void) { ++common_exits; return fail_common ? -22 : HD_OK; }
typedef uint64_t UINT64;
static UINT64 liveview_get_time_ms(void) { return 0; }
#define VDO_RAW_BUFSIZE(w,h,fmt) 614400U
static int fail_create, fail_join, fail_table, nuc_loads, ffc_loads;
static int ffc_init_table(void) {
    assert(!frees);
    ++ffc_loads;
    return 0;
}
static int nuc_init_table(void) {
    assert(!frees);
    ++nuc_loads;
    return fail_table ? -1 : 0;
}
static int start_loader(pthread_t *id, const pthread_attr_t *a, void *(*fn)(void *), void *arg) {
    return fail_create ? 1 : pthread_create(id,a,fn,arg);
}
static int join_loader(pthread_t id, void **result) {
    return fail_join ? 1 : pthread_join(id,result);
}
#define pthread_create start_loader
#define pthread_join join_loader
'''

MAIN = r'''
static void *waiting_raw(void *arg) {
    VIDEO_LIVEVIEW *stream=arg;
    liveview_wait_for_outputs(stream);
    assert(liveview_is_stopping(stream) && !stream->outputs_ready);
    return NULL;
}
static void *waiting_display(void *unused) {
    (void)unused;
    pthread_mutex_lock(&waiter_lock);
    while (!stop_requested) pthread_cond_wait(&waiter_cond,&waiter_lock);
    assert(dsi_stop_requested);
    waiter_exited=1;
    pthread_mutex_unlock(&waiter_lock);
    return NULL;
}
static void set_running(LIVEVIEW_CONTEXT *ctx) {
    memset(ctx,0,sizeof(*ctx));
    ctx->running=ctx->common_inited=ctx->mem_inited=1;
    ctx->modules_inited=ctx->isp_inited=ctx->thermal_frame_created=1;
    ctx->module_open_attempted=ctx->pseudo_started=ctx->snapshot_writer_started=1;
    ctx->cap_started=ctx->proc_started=1;
    ctx->stream[0].proc_path=1; ctx->stream[0].cap_path=2;
    ctx->stream[0].raw_input_timestamp=1;
    ctx->stream[0].raw_input_next_slot=1;
    active_stream=ctx->stream; rawall_running=1;
    fail_output=fail_vpe=fail_cap=fail_rawall=fail_close=0;
    rawall_stops=frees=closes=output_stops=cap_stops=0;
    module_exits=mem_exits=common_exits=0;
    dsi_stop_requested=stop_requested=waiter_created=waiter_exited=encoder_quiescent=yuv_releases=0;
}
static void assert_retained(const LIVEVIEW_CONTEXT *ctx) {
    assert(!ctx->running && ctx->thermal_frame_created && ctx->proc_started);
    assert(ctx->stream[0].raw_input_timestamp && rawall_running);
    assert(!frees && !closes && !module_exits && !mem_exits && !common_exits);
}
int main(void) {
    LIVEVIEW_CONTEXT ctx;
    set_running(&ctx);
    liveview_signal_outputs(ctx.stream);
    liveview_wait_for_outputs(ctx.stream);
    assert(ctx.stream[0].outputs_ready);
    set_running(&ctx);
    ctx.cap_thread_created=1;
    assert(!pthread_create(&ctx.stream[0].cap_thread_id,NULL,waiting_raw,ctx.stream));
    assert(liveview_stop_pipeline(&ctx)==HD_OK && !ctx.cap_thread_created);
    set_running(&ctx);
    fail_create=1;
    liveview_start_nuc(&ctx);
    liveview_start_ffc(&ctx,1);
    assert(!ctx.nuc_thread_created && !ctx.ffc_thread_created && liveview_wait_tables(&ctx)==HD_OK);
    assert(nuc_loads==1 && ffc_loads==1);
    fail_create=0; fail_table=1;
    liveview_start_nuc(&ctx);
    liveview_start_ffc(&ctx,1);
    assert(ctx.nuc_thread_created && ctx.ffc_thread_created && liveview_wait_tables(&ctx)==HD_OK);
    assert(!ctx.nuc_thread_created && !ctx.ffc_thread_created && nuc_loads==2 && ffc_loads==2);
    fail_table=0;
    liveview_start_nuc(&ctx);
    liveview_start_ffc(&ctx,1);
    fail_join=1;
    assert(liveview_stop_pipeline(&ctx)==HD_ERR_NG && ctx.nuc_thread_created && ctx.ffc_thread_created);
    assert(ctx.thermal_frame_created && !frees && !closes && !module_exits);
    fail_join=0;
    assert(liveview_stop_pipeline(&ctx)==HD_OK && !ctx.nuc_thread_created);
    assert(!ctx.ffc_thread_created && nuc_loads==3 && ffc_loads==3 && !ctx.thermal_frame_created);
    puts("PASS: Stop releases RAW startup wait and joins both loaders before freeing buffers");
    set_running(&ctx);
    ctx.stream[0].proc_lease.held=1;
    waiter_created=ctx.proc_thread_created=1;
    assert(pthread_create(&ctx.stream[0].proc_thread_id,NULL,waiting_display,NULL)==0);
    liveview_stop_pipeline(&ctx);
    assert(waiter_exited && !ctx.proc_thread_created && yuv_releases==1);
    assert(!ctx.stream[0].proc_lease.held && frees==1);
    puts("PASS: actual Stop cancels the display wait before join and stops encoder before releasing held YUV");
    /* USB/VPE stop failure cannot release or reset the RAWALL input. */
    set_running(&ctx); fail_output=1;
    liveview_stop_pipeline(&ctx); assert_retained(&ctx); assert(!rawall_stops);
    fail_output=0; fail_dsi=1;
    assert(liveview_stop_pipeline(&ctx)==-25); assert_retained(&ctx); assert(!rawall_stops);
    fail_dsi=0; fail_vpe=1;
    liveview_stop_pipeline(&ctx); assert_retained(&ctx); assert(!rawall_stops);
    fail_vpe=0; fail_cap=1;
    liveview_stop_pipeline(&ctx); assert_retained(&ctx); assert(!rawall_stops);
    fail_cap=0; fail_rawall=1;
    liveview_stop_pipeline(&ctx); assert_retained(&ctx);
    assert(rawall_stops==1 && !ctx.cap_started);
    /* A second Stop retries the unfinished backend without restarting capture. */
    fail_rawall=0;
    liveview_stop_pipeline(&ctx);
    assert(rawall_stops==2 && !rawall_running && frees==1 && closes==1);
    assert(!ctx.thermal_frame_created && !ctx.proc_started && !ctx.module_open_attempted);
    assert(!ctx.stream[0].raw_input_timestamp);
    assert(module_exits==1 && mem_exits==1 && common_exits==1);
    liveview_stop_pipeline(&ctx);
    assert(frees==1 && module_exits==1 && mem_exits==1 && common_exits==1);

    /* Close failure occurs after quiescence: retain allocations for retry,
       but the already completed hardware Stop is not issued twice. */
    set_running(&ctx); fail_close=1;
    liveview_stop_pipeline(&ctx);
    assert(!rawall_running && rawall_stops==1 && !ctx.proc_started);
    assert(!ctx.stream[0].raw_input_timestamp && !frees && ctx.thermal_frame_created);
    fail_close=0;
    liveview_stop_pipeline(&ctx);
    assert(rawall_stops==1 && frees==1 && closes==2);

    set_running(&ctx); fail_pseudo=1;
    assert(liveview_stop_pipeline(&ctx)==-23 && ctx.pseudo_started && !frees);
    fail_pseudo=0; fail_isp=1;
    assert(liveview_stop_pipeline(&ctx)==-24 && ctx.isp_inited && !ctx.pseudo_started);
    assert(frees==1 && !mem_exits && module_exits==1);
    fail_isp=0; fail_mem=1;
    assert(liveview_stop_pipeline(&ctx)==-21 && !ctx.isp_inited && module_exits==1);
    assert(ctx.result==-21 && ctx.mem_inited && ctx.common_inited);
    assert(mem_exits==1 && !common_exits && frees==1);
    fail_mem=0; fail_common=1;
    assert(liveview_stop_pipeline(&ctx)==-22);
    assert(ctx.result==-22 && !ctx.mem_inited && ctx.common_inited);
    assert(mem_exits==2 && common_exits==1 && frees==1);
    fail_common=0;
    assert(liveview_stop_pipeline(&ctx)==HD_OK);
    assert(!ctx.mem_inited && !ctx.common_inited);
    assert(mem_exits==2 && common_exits==2 && frees==1);
    puts("PASS: Stop retries only the remaining pool/common release after failure");

    /* Failed startup can allocate RAW slots without ever starting RAWALL. */
    memset(&ctx,0,sizeof(ctx));
    ctx.thermal_frame_created=1; ctx.module_open_attempted=1;
    active_stream=ctx.stream; rawall_running=0;
    rawall_stops=frees=closes=0;
    liveview_stop_pipeline(&ctx);
    assert(!rawall_stops && frees==1 && closes==1 && !ctx.thermal_frame_created);
    puts("PASS: real Stop retains pending RAW slots through USB/VPE/capture/RAWALL stop failures and retries");
    puts("PASS: RAW ownership resets only after quiescence; repeated Stop and partial-start cleanup do not double free");
}
'''


def section(source, start, end):
    a = source.index(start)
    return source[a:source.index(end, a)]


def main():
    import firmware as fw
    compiler = shutil.which(os.environ.get("CC", "gcc"))
    assert compiler
    source = (ROOT / "Pipeline/liveview.c").read_text(encoding="utf-8")
    reset = (fw.definitions(fw.pipeline("Buffer/frame_sync.c"),
                            "raw_input_cancel", "raw_input_reset_after_stop", "raw_input_wake") +
             fw.definitions(fw.pipeline("Calibration/calibration_control.c"), "liveview_cancel_raw_copy"))
    stop = section(source, "static void *liveview_load_nuc(", "static int liveview_start_pipeline(")
    stop += "\n#undef pthread_create\n#undef pthread_join\n"
    stop += section(source, "static HD_RESULT liveview_stop_pipeline(LIVEVIEW_CONTEXT *ctx)\n{", "int liveview_init(")
    env = dict(os.environ)
    env["PATH"] = str(Path(compiler).parent) + os.pathsep + env.get("PATH", "")
    with tempfile.TemporaryDirectory(prefix="raw_stop_") as name:
        tmp = Path(name)
        (tmp / "hdal.h").write_text('''#include <stdint.h>
typedef uint32_t UINT32;
typedef int HD_RESULT;
typedef int HD_PATH_ID;
typedef int INT32;
typedef struct { uint64_t timestamp, count; } HD_VIDEO_FRAME;
#define HD_OK 0
#define HD_ERR_NG (-1)
''', encoding="utf-8")
        unit, exe = tmp / "stop.c", tmp / "stop.exe"
        unit.write_text(PREFIX + reset + stop + MAIN, encoding="utf-8")
        subprocess.run([compiler, "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror", "-I", str(tmp),
                        "-I", str(ROOT), str(unit), "-pthread", "-o", str(exe)], env=env, check=True)
        subprocess.run([str(exe)], env=env, check=True, timeout=10)


if __name__ == "__main__":
    main()
