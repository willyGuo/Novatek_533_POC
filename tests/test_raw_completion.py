"""Host completion/ownership regressions using actual fence and lease functions."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]

PREFIX = r'''
#include <assert.h>
#include <inttypes.h>
#include <pthread.h>
#include <time.h>
#include <stdio.h>
#include <unistd.h>
#include "Pipeline/frame_lease.h"
#include "Enhancement/AGC/agc_mode.h"
#include "Enhancement/AGC/agc_histogram_p1_p99.h"
#include "Enhancement/AGC/agc_weighted.h"
typedef struct {
    HD_COMMON_MEM_VB_BLK blk;
    UINTPTR pa, va;
    UINT64 timestamp, count;
    int pending;
} RAW_INPUT_SLOT;
#define RAW_INPUT_SLOT_COUNT 2U
typedef struct {
    RAW_INPUT_SLOT raw_input_slots[RAW_INPUT_SLOT_COUNT];
    UINT32 raw_input_next_slot;
    int cap_exit;
    int proc_enter, proc_exit, vpe_input_held, video_output;
    HD_VIDEO_FRAME vpe_held_input;
    HD_PATH_ID proc_path;
    FRAME_LEASE proc_lease;
    AGC_WEIGHTED_WORKSPACE *agc_weighted_workspace;
    uint32_t *agc_histogram_p1_p99_workspace;
    AGC_HISTOGRAM_P1_P99_STATE agc_histogram_p1_p99_state;
} VIDEO_LIVEVIEW;
static pthread_mutex_t g_raw_input_lock=PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_raw_input_cond=PTHREAD_COND_INITIALIZER;
static int fault_stops;
static void liveview_request_fault_stop(VIDEO_LIVEVIEW *s, int shutter)
{ (void)shutter; ++fault_stops; s->cap_exit=1; }
'''
BUFFER_PREFIX = r'''
static int unmap_fail, block_fail, block_releases;
static int hd_common_mem_munmap(void *p, UINT32 size) { (void)p; (void)size; return unmap_fail ? -5 : 0; }
static int hd_common_mem_release_block(HD_COMMON_MEM_VB_BLK block) {
    assert(block); ++block_releases; return block_fail ? -6 : 0;
}
'''
AGC_PREFIX = r'''
typedef struct { int id; struct { unsigned enable; } tone; } IQT_TONE_PARAM;
#define IQT_ITEM_TONE_PARAM 1
static int g_agc_baseline_valid=1, fail_tone, iq_calls;
static VIDEO_LIVEVIEW *iq_stream;
static IQT_TONE_PARAM g_agc_baseline_tone={0,{1}}, applied_tone;
static int vendor_isp_set_iq(int key, IQT_TONE_PARAM *tone)
{
    (void)key; ++iq_calls;
    if (iq_stream) assert(!raw_input_pending_locked(iq_stream));
    if (fail_tone) return -1;
    applied_tone=*tone; return 0;
}
'''

DISPLAY_PREFIX = r'''
static int g_liveview_mirror;
static VIDEO_LIVEVIEW *display_stream;
static unsigned display_pulls, display_releases, displayed, yuv_stats, pseudo_calls;
static int display_release_failure;

static HD_RESULT hd_videoproc_pull_out_buf(HD_PATH_ID path, HD_VIDEO_FRAME *out, INT32 wait) {
    static const HD_VIDEO_FRAME frames[] = {{97000,97},{101000,101},{101000,101}};
    assert(path==1 && wait==100);
    assert(display_pulls < sizeof(frames)/sizeof(frames[0]));
    assert(raw_input_pending_locked(display_stream)==(display_pulls < 2));
    *out=frames[display_pulls++];
    return HD_OK;
}
static HD_RESULT hd_videoproc_release_out_buf(HD_PATH_ID path, HD_VIDEO_FRAME *out) {
    assert(path==1 && display_releases < display_pulls);
    assert(out->count==(display_releases == 0 ? 97U : 101U));
    ++display_releases;
    if (display_release_failure) return HD_ERR_NG;
    if (display_releases==3) display_stream->proc_exit=1;
    return HD_OK;
}
static void print_requested_yuv_frame_stats(const HD_VIDEO_FRAME *out) {
    assert(out->timestamp==(display_pulls == 1 ? 97000U : 101000U));
    ++yuv_stats;
}
static HD_RESULT vpe_mirror_process(HD_VIDEO_FRAME *in, HD_VIDEO_FRAME *out) {
    (void)in; (void)out; assert(0); return HD_ERR_NG;
}
static int vpe_mirror_input_pending(void) { assert(0); return 0; }
static HD_RESULT vpe_mirror_release(HD_VIDEO_FRAME *out) {
    (void)out; assert(0); return HD_ERR_NG;
}
static int PseudoColor_YUV420(const HD_VIDEO_FRAME *out) {
    assert(out->timestamp==(display_pulls == 1 ? 97000U : 101000U));
    ++pseudo_calls;
    return 0;
}
static HD_RESULT video_output_push_frame(int *output, HD_VIDEO_FRAME *out) {
    assert(output==&display_stream->video_output);
    assert(out->timestamp==(display_pulls == 1 ? 97000U : 101000U));
    assert(raw_input_pending_locked(display_stream)==(display_pulls == 1));
    ++displayed;
    return HD_OK;
}
'''

MAIN = r'''
static void *complete_later(void *arg) {
    VIDEO_LIVEVIEW *s=arg;
    HD_VIDEO_FRAME wrong={0}, matching={0};
    wrong.timestamp=9; wrong.count=9;
    raw_input_complete(s,&wrong);
    pthread_mutex_lock(&g_raw_input_lock); assert(raw_input_pending_locked(s)); pthread_mutex_unlock(&g_raw_input_lock);
    struct timespec delay={0,10000000}; nanosleep(&delay,NULL);
    matching.timestamp=12345; matching.count=77;
    raw_input_complete(s,&matching);
    return NULL;
}
static int fail_release, pulls;
static HD_RESULT mock_pull(HD_PATH_ID p, HD_VIDEO_FRAME *f, INT32 wait) {
    (void)p; (void)wait; ++pulls; f->count=pulls; f->timestamp=100+pulls; return HD_OK;
}
static HD_RESULT mock_release(HD_PATH_ID p, HD_VIDEO_FRAME *f) {
    (void)p;
    if (fail_release) { fail_release=0; f->count=9999; f->timestamp=0; return HD_ERR_NG; }
    assert(f->count==1 && f->timestamp==101); return HD_OK;
}
int main(void) {
    VIDEO_LIVEVIEW state={0}; HD_VIDEO_FRAME input={0}, output={0}; pthread_t worker;
    UINT32 slot;
    uint16_t pixels[2][4]={{1,2,3,4},{0}};
    state.raw_input_slots[0].va=(UINTPTR)pixels[0];
    state.raw_input_slots[1].va=(UINTPTR)pixels[1];
    assert(raw_input_begin(&state,0,&input)==HD_ERR_NG); /* no completion identity */
    assert(!raw_input_pending_locked(&state));
    input.timestamp=12345; input.count=77;
    assert(raw_input_prepare(&state,&slot)==HD_OK && slot==0);
    assert(raw_input_begin(&state,slot,&input)==HD_OK);
    assert(raw_input_prepare(&state,&slot)==HD_OK && slot==1);
    /* Prepare N+1 before N completes without writing N's owned buffer. */
    memcpy((void *)state.raw_input_slots[slot].va,(uint16_t[]){5,6,7,8},sizeof(pixels[1]));
    assert(!memcmp(pixels[0],(uint16_t[]){1,2,3,4},sizeof(pixels[0])));
    assert(raw_input_begin(&state,slot,&input)==HD_ERR_NG); /* bounded submitted depth */
    raw_input_cancel(&state,slot); /* rejected slot must not retire N */
    assert(state.raw_input_slots[0].pending);
    state.raw_input_next_slot=0;
    assert(raw_input_prepare(&state,&slot)==HD_ERR_NG); /* cannot overwrite pending slot */
    state.raw_input_next_slot=1;
    assert(pthread_create(&worker,NULL,complete_later,&state)==0);
    assert(raw_input_wait(&state)==HD_OK);
    pthread_join(worker,NULL);
    /* Completion can arrive before the caller starts waiting. */
    assert(raw_input_begin(&state,1,&input)==HD_OK); raw_input_complete(&state,&input);
    assert(raw_input_wait(&state)==HD_OK);
    input.timestamp=0; input.count=88;
    assert(raw_input_begin(&state,0,&input)==HD_OK); output.count=87;
    raw_input_complete(&state,&output); assert(state.raw_input_slots[0].pending);
    output.count=88; raw_input_complete(&state,&output);
    assert(raw_input_wait(&state)==HD_OK);
    input.count=89;
    assert(raw_input_begin(&state,1,&input)==HD_OK);
    raw_input_complete(&state,&output); /* stale completion for prior slot */
    assert(state.raw_input_slots[1].pending);
    assert(raw_input_wait(&state)==HD_ERR_NG && state.raw_input_slots[1].pending);
    assert(raw_input_drain(&state)==HD_ERR_NG && fault_stops==1);
    assert(state.raw_input_slots[1].pending); /* timeout/fault never retires hardware input */
    assert(raw_input_wait(&state)==HD_ERR_NG);
    assert(raw_input_prepare(&state,&slot)==HD_ERR_NG);
    raw_input_reset_after_stop(&state); /* simulated successful backend stop */
    assert(!raw_input_pending_locked(&state));
    state.cap_exit=0;
    assert(raw_input_prepare(&state,&slot)==HD_OK && slot==0);
    assert(raw_input_begin(&state,0,&input)==HD_OK);
    raw_input_cancel(&state,0); /* rejected backend push */
    assert(raw_input_wait(&state)==HD_OK);
    FRAME_LEASE lease={0}; HD_VIDEO_FRAME frame={0};
    assert(frame_lease_pull(&lease,mock_pull,1,&frame,100)==HD_OK);
    assert(frame_lease_pull(&lease,mock_pull,1,&frame,100)==HD_ERR_NG && pulls==1);
    fail_release=1;
    assert(frame_lease_release(&lease,mock_release,1)==HD_ERR_NG);
    assert(lease.held && lease.frame.count==1 && lease.frame.timestamp==101 && lease.release_errors==1);
    assert(frame_lease_release(&lease,mock_release,1)==HD_OK);
    assert(!lease.held && lease.pulled==lease.released);
    assert(frame_lease_release(&lease,mock_release,1)==HD_OK && lease.released==1);
    UINTPTR va=123; HD_COMMON_MEM_VB_BLK block=456;
    unmap_fail=1;
    assert(release_thermal_frame_buffer(&va,&block,100,"test")==-5);
    assert(va==123 && block==456 && !block_releases);
    unmap_fail=0; block_fail=1;
    assert(release_thermal_frame_buffer(&va,&block,100,"test")==-6);
    assert(!va && block==456);
    block_fail=0;
    assert(release_thermal_frame_buffer(&va,&block,100,"test")==0 && !block);
    AGC_WEIGHTED_WORKSPACE weighted={0}; uint32_t hist_workspace[4096];
    state.agc_weighted_workspace=&weighted;
    state.agc_histogram_p1_p99_workspace=hist_workspace;
    iq_stream=&state;
    assert(agc_mode_set(AGC_MODE_OFF)==0);
    input.timestamp=12345; input.count=77;
    assert(raw_input_begin(&state,0,&input)==HD_OK);
    assert(pthread_create(&worker,NULL,complete_later,&state)==0);
    assert(agc_mode_request(AGC_MODE_WEIGHTED_CPU)==0);
    assert(liveview_apply_agc_request(&state)==HD_OK);
    pthread_join(worker,NULL);
    assert(agc_mode_get()==AGC_MODE_WEIGHTED_CPU && !applied_tone.tone.enable);
    assert(agc_mode_request(AGC_MODE_HISTOGRAM_P1_P99_CPU)==0);
    liveview_apply_agc_request(&state);
    assert(agc_mode_get()==AGC_MODE_HISTOGRAM_P1_P99_CPU && !applied_tone.tone.enable);
    assert(agc_mode_request(AGC_MODE_OFF)==0);
    liveview_apply_agc_request(&state);
    assert(agc_mode_get()==AGC_MODE_OFF && applied_tone.tone.enable);
    fail_tone=1;
    assert(agc_mode_request(AGC_MODE_WEIGHTED_CPU)==0);
    liveview_apply_agc_request(&state); assert(agc_mode_get()==AGC_MODE_OFF);
    fail_tone=0; g_agc_baseline_valid=0;
    assert(agc_mode_request(AGC_MODE_WEIGHTED_CPU)==0);
    liveview_apply_agc_request(&state); assert(agc_mode_get()==AGC_MODE_OFF);
    g_agc_baseline_valid=1; state.agc_histogram_p1_p99_workspace=NULL;
    assert(agc_mode_request(AGC_MODE_HISTOGRAM_P1_P99_CPU)==0);
    liveview_apply_agc_request(&state); assert(agc_mode_get()==AGC_MODE_OFF);
    state.agc_histogram_p1_p99_workspace=hist_workspace;
    /* Both CPU modes restore tone and runtime Off on algorithm failure. */
    for (int mode=AGC_MODE_HISTOGRAM_P1_P99_CPU; mode<=AGC_MODE_WEIGHTED_CPU; ++mode) {
        assert(agc_mode_set((AGC_MODE)mode)==0);
        applied_tone.tone.enable=0;
        assert(raw_input_begin(&state,1,&input)==HD_OK);
        assert(pthread_create(&worker,NULL,complete_later,&state)==0);
        liveview_recover_agc_failure(&state);
        pthread_join(worker,NULL);
        assert(agc_mode_get()==AGC_MODE_OFF && applied_tone.tone.enable);
    }
    assert(agc_mode_set(AGC_MODE_WEIGHTED_CPU)==0);
    applied_tone.tone.enable=0; fail_tone=1;
    liveview_recover_agc_failure(&state);
    assert(agc_mode_get()==AGC_MODE_WEIGHTED_CPU && !applied_tone.tone.enable);
    fail_tone=0; g_agc_baseline_valid=0;
    int before=iq_calls;
    liveview_recover_agc_failure(&state);
    assert(iq_calls==before && agc_mode_get()==AGC_MODE_WEIGHTED_CPU);
    g_agc_baseline_valid=1;
    assert(raw_input_begin(&state,0,&input)==HD_OK);
    state.cap_exit=1;
    liveview_recover_agc_failure(&state);
    assert(iq_calls==before && state.raw_input_slots[0].pending);
    raw_input_reset_after_stop(&state);

    VIDEO_LIVEVIEW display={.proc_enter=1,.proc_path=1};
    display_stream=&display;
    input=(HD_VIDEO_FRAME){101000,101};
    assert(raw_input_begin(&display,0,&input)==HD_OK);
    yuv_statistics_thread(&display);
    assert(display_pulls==3 && display_releases==3 && displayed==3);
    assert(yuv_stats==3 && pseudo_calls==3 && !display.proc_lease.held);
    assert(!raw_input_pending_locked(&display));

    display=(VIDEO_LIVEVIEW){.proc_enter=1,.proc_path=1};
    display_pulls=display_releases=0;
    display_release_failure=1;
    before=fault_stops;
    assert(raw_input_begin(&display,0,&input)==HD_OK);
    yuv_statistics_thread(&display);
    assert(fault_stops==before+1 && display.proc_lease.held);
    assert(display.proc_lease.frame.timestamp==97000 && raw_input_pending_locked(&display));
    assert(display_pulls==1 && display_releases==1 && displayed==4);
    puts("PASS: VideoProc output reaches the encoder; only matching output returns RAW input ownership; failed release retains its lease");
    puts("PASS: real live AGC switch restores ISP tone, resets history and preserves mode on IQ/storage failure");
    puts("PASS: AGC failure restores tone and runtime Off; failed restore/Stop never publishes mismatched state");
    puts("PASS: alternate RAW preparation, matched per-slot completion, early/stale/count/timeout/cancel/stop");
    puts("PASS: original lease survives failed/mutating release; retry and double-release guards");
}
'''


def main():
    cc = shutil.which(os.environ.get("CC", "gcc"))
    assert cc
    env = dict(os.environ)
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env.get("PATH", "")
    source = (ROOT / "Pipeline/liveview.c").read_text(encoding="utf-8")
    a = source.index('static int raw_input_pending_locked(')
    b = source.index('/* Only the RAW worker', a)
    with tempfile.TemporaryDirectory(prefix="raw_completion_") as name:
        tmp = Path(name)
        (tmp / "hdal.h").write_text('''#include <stdint.h>
typedef uint64_t UINT64;
typedef uint32_t UINT32;
typedef uintptr_t UINTPTR;
typedef uintptr_t HD_COMMON_MEM_VB_BLK;
typedef int INT32;
typedef int HD_PATH_ID;
typedef int HD_RESULT;
typedef struct { UINT64 timestamp, count; } HD_VIDEO_FRAME;
#define HD_OK 0
#define HD_ERR_NG (-1)
#define HD_ERR_UNDERRUN (-2)
#define HD_ERR_TIMEDOUT (-3)
''', encoding="utf-8")
        unit = tmp / "completion.c"
        c = source.index('static HD_RESULT liveview_apply_agc_request(')
        d = source.index('typedef struct {\n\tUINT64 next_us;', c)
        e = source.index('static HD_RESULT release_thermal_frame_buffer(')
        f = source.index('static HD_RESULT exit_thermal_frame',e)
        release_start = source.index('static HD_RESULT liveview_proc_release(')
        release_end = source.index('\n}', release_start) + 2
        display_start = source.index('static void *yuv_statistics_thread(void *arg)\n{')
        display_end = source.index('\n}', display_start) + 2
        unit.write_text(PREFIX + source[a:b] + BUFFER_PREFIX + source[e:f] + AGC_PREFIX + source[c:d]
                        + DISPLAY_PREFIX + source[release_start:release_end] + "\n"
                        + source[display_start:display_end] + "\n" + MAIN, encoding="utf-8")
        exe = tmp / "completion.exe"
        subprocess.run([cc, "-std=gnu11", "-D__LINUX", "-O2", "-Wall", "-Wextra", "-Werror", "-I", str(tmp),
                        "-I", str(ROOT), str(unit),
                        str(ROOT / "Enhancement/AGC/agc_mode.c"),
                        str(ROOT / "Enhancement/AGC/agc_histogram_p1_p99.c"),
                        str(ROOT / "Enhancement/AGC/agc_weighted.c"), "-pthread", "-lm", "-o", str(exe)], env=env, check=True)
        subprocess.run([str(exe)], env=env, check=True)


if __name__ == "__main__":
    main()
