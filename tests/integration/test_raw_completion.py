"""Host completion/ownership regressions using actual fence and lease functions."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]

PREFIX = r'''
#include <assert.h>
#include <inttypes.h>
#include <pthread.h>
#include <time.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include "Pipeline/Buffer/frame_lease.h"
#include "Pipeline/liveview.h"
#include "Pipeline/Output/output_route.h"
#include "Enhancement/AGC/agc_mode.h"
#include "Enhancement/AGC/agc_histogram_p1_p99.h"
#include "Enhancement/AGC/agc_weighted.h"
#include "Enhancement/Noise/Temporal_NR/temporal_nr.h"
typedef struct {
    HD_COMMON_MEM_VB_BLK blk;
    UINTPTR pa, va;
} RAW_INPUT_SLOT;
#define RAW_INPUT_SLOT_COUNT 2U
typedef struct {
    RAW_INPUT_SLOT raw_input_slots[RAW_INPUT_SLOT_COUNT];
    UINT32 raw_input_next_slot;
    UINT64 raw_input_timestamp, raw_input_count;
    int stop_requested, uvc_output;
    HD_PATH_ID proc_path;
    FRAME_LEASE proc_lease;
    AGC_WEIGHTED_WORKER *agc_weighted_worker;
    TEMPORAL_NR *temporal_nr;
    UINT64 weighted_tone_revision;
    AGC_WEIGHTED_TONE weighted_tone;
} VIDEO_LIVEVIEW;
static inline int liveview_is_stopping(const VIDEO_LIVEVIEW *s) { return s->stop_requested; }
static pthread_mutex_t g_raw_input_lock=PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_raw_input_cond=PTHREAD_COND_INITIALIZER;
static int deadline_reads;
static int raw_deadline_clock(int clock_id, struct timespec *now)
{
    assert(clock_id == CLOCK_REALTIME);
    ++deadline_reads;
    return clock_gettime(clock_id, now);
}
static int fault_stops;
static void liveview_request_fault_stop(VIDEO_LIVEVIEW *s, int shutter)
{ (void)shutter; ++fault_stops; s->stop_requested=1; }
'''
RAW_COPY_PREFIX = r'''
#define GPIO_SHUTTER_OPEN 1
static int shutter_open, raw_copy_calls;
static int gpio_shutter_get_state(void) { return shutter_open; }
static int copy_active_raw_frame(VIDEO_LIVEVIEW *stream, const HD_VIDEO_FRAME *frame, unsigned char *dest, size_t size, int repair_copy)
{
    assert(stream && size == sizeof(UINT64));
    *(UINT64 *)dest = frame->timestamp + repair_copy;
    ++raw_copy_calls;
    return 0;
}
'''
BUFFER_PREFIX = r'''
static int unmap_fail, block_fail, block_releases;
static int hd_common_mem_munmap(void *p, UINT32 size) { (void)p; (void)size; return unmap_fail ? -5 : 0; }
static int hd_common_mem_release_block(HD_COMMON_MEM_VB_BLK block) {
    assert(block); ++block_releases; return block_fail ? -6 : 0;
}
'''
AGC_PREFIX = r'''
#define IQ_TONE_LEFT_NUM 65
#define IQ_TONE_RIGHT_NUM 17
#define IQ_OP_TYPE_MANUAL 1
typedef struct {
    int id;
    struct {
        unsigned enable, mode;
        uint16_t manual_lut_left[IQ_TONE_LEFT_NUM];
        uint16_t manual_lut_right[IQ_TONE_RIGHT_NUM];
    } tone;
} IQT_TONE_PARAM;
#define IQT_ITEM_TONE_PARAM 1
static pthread_mutex_t g_manual_calibration_lock=PTHREAD_MUTEX_INITIALIZER;
static int g_agc_baseline_valid=1, fail_tone, iq_calls;
static VIDEO_LIVEVIEW *iq_stream;
static IQT_TONE_PARAM g_agc_baseline_tone={.id=2,.tone={.enable=1}}, applied_tone;
static int vendor_isp_set_iq(int key, IQT_TONE_PARAM *tone)
{
    (void)key; ++iq_calls;
    assert(pthread_mutex_trylock(&g_manual_calibration_lock) != 0);
    if (iq_stream) assert(!raw_input_pending_locked(iq_stream));
    if (fail_tone) return -1;
    applied_tone=*tone; return 0;
}
'''

DISPLAY_PREFIX = r'''
#include "Pipeline/Processing/test_pattern.h"
static int g_liveview_mirror;
static VIDEO_LIVEVIEW *display_stream;
static unsigned display_pulls, display_releases, displayed, pseudo_calls;
static int display_release_failure;
static unsigned pseudo_failure_pull, mirror_failure_pull, jpeg_submit_failure_pull;
static unsigned mirror_held, mirror_releases, mirror_overlaps, jpeg_waits, idle_with_jpeg;
static int mirror_uv_alias, jpeg_wait_failure;
static HD_VIDEO_FRAME mirror_frames[2], *jpeg_pending;
static int mirror_reserved[2];
static unsigned host_mask = 7U, host_failure_pull;
static unsigned routes[3], dsi_submits, dsi_fail_pull, last_colored;
static const HD_VIDEO_FRAME *dsi_frame;
static unsigned pattern_mask, pattern_completed, raw_ticket;
unsigned output_mipi_ticket(void) { return raw_ticket ? raw_ticket : MIPI_GENERATION; }
static int pattern_held, pattern_pending;
int display_test_pattern_acquire(HD_VIDEO_FRAME *frame) {
    assert(!pattern_held);
    if (pattern_pending) return DISPLAY_PATTERN_PENDING;
    if (!(pattern_mask & (1U << (display_pulls - 1)))) return 0;
    *frame = (HD_VIDEO_FRAME){.blk=17,.phy_addr={0x5000,0x6000}};
    pattern_held = 1;
    return 7;
}
void display_test_pattern_complete(void) {
    assert(pattern_held);
    pattern_held = 0;
    ++pattern_completed;
}
int output_route_get(void) {
    assert(display_pulls && display_pulls<=3);
    return routes[display_pulls-1];
}
int output_route_push_dsi(const HD_VIDEO_FRAME *frame, unsigned ticket, unsigned pattern) {
    assert(ticket==MIPI_GENERATION && pattern==(pattern_held ? 7U : 0U));
    assert(!jpeg_pending && frame->blk);
    assert(frame->timestamp==(display_pulls==1 ? 97000U : 101000U));
    if (pattern_held) {
        assert(frame->blk==17 && !mirror_held && !display_stream->proc_lease.held);
        assert(frame->count==(display_pulls==1 ? 97U : 101U));
    } else {
        assert(last_colored==display_pulls);
        assert(g_liveview_mirror ? mirror_held != 0 : display_stream->proc_lease.held);
    }
    dsi_frame=frame;
    ++dsi_submits;
    return dsi_fail_pull!=display_pulls;
}
static HD_RESULT uvc_output_host_session(int *output, UINT32 *session) {
    assert(output == &display_stream->uvc_output && display_pulls && display_pulls <= 3);
    assert(raw_input_pending_locked(display_stream) == (display_pulls == 1));
    if (display_pulls == host_failure_pull) return HD_ERR_NG;
    *session = (host_mask & (1U << (display_pulls - 1))) ? 40U + display_pulls : 0U;
    return HD_OK;
}

static HD_RESULT hd_videoproc_pull_out_buf(HD_PATH_ID path, HD_VIDEO_FRAME *out, INT32 wait) {
    static const HD_VIDEO_FRAME frames[] = {
        {.timestamp=97000,.count=97,.blk=1,.phy_addr={0x1000,0x2000}},
        {.timestamp=101000,.count=101,.blk=1,.phy_addr={0x1000,0x2000}},
        {.timestamp=101000,.count=101,.blk=1,.phy_addr={0x1000,0x2000}}
    };
    assert(path==1 && wait==100);
    if (display_pulls == sizeof(frames)/sizeof(frames[0])) {
        if (jpeg_pending) ++idle_with_jpeg;
        else display_stream->stop_requested = 1;
        return HD_ERR_UNDERRUN;
    }
    assert(raw_input_pending_locked(display_stream)==(display_pulls < 2));
    *out=frames[display_pulls++];
    return HD_OK;
}
static HD_RESULT hd_videoproc_release_out_buf(HD_PATH_ID path, HD_VIDEO_FRAME *out) {
    assert(path==1 && display_releases < display_pulls);
    assert(out->count==(display_releases == 0 ? 97U : 101U));
    ++display_releases;
    if (display_release_failure) return HD_ERR_NG;
    return HD_OK;
}
static HD_RESULT vpe_mirror_process(HD_VIDEO_FRAME *in, HD_VIDEO_FRAME **out, int *separate) {
    assert(g_liveview_mirror && mirror_held < 2 && display_stream->proc_lease.held);
    if (display_pulls == mirror_failure_pull) return HD_ERR_NG;
    unsigned slot = mirror_reserved[0] != 0;
    assert(!mirror_reserved[slot] && jpeg_pending != &mirror_frames[slot]);
    if (jpeg_pending) ++mirror_overlaps;
    mirror_frames[slot] = *in;
    mirror_frames[slot].blk = 2 + slot;
    mirror_frames[slot].phy_addr[0] = 0x3000 + slot*0x2000;
    if (!mirror_uv_alias) mirror_frames[slot].phy_addr[1] = 0x4000 + slot*0x2000;
    *out = &mirror_frames[slot];
    *separate = !mirror_uv_alias;
    mirror_reserved[slot] = 1;
    ++mirror_held;
    return HD_OK;
}
static HD_RESULT vpe_mirror_release(HD_VIDEO_FRAME *out) {
    assert(mirror_held && jpeg_pending != out);
    unsigned slot = out == &mirror_frames[0] ? 0 : 1;
    assert(out == &mirror_frames[slot] && mirror_reserved[slot]);
    mirror_reserved[slot] = 0;
    --mirror_held;
    ++mirror_releases;
    return HD_OK;
}
static int PseudoColor_YUV420(const HD_VIDEO_FRAME *out) {
    assert(out != jpeg_pending && out->timestamp==(display_pulls == 1 ? 97000U : 101000U));
    last_colored=display_pulls;
    ++pseudo_calls;
    return display_pulls == pseudo_failure_pull ? -1 : 0;
}
static void expect_jpeg_frame(int *output, const HD_VIDEO_FRAME *out) {
    assert(output==&display_stream->uvc_output && !jpeg_pending);
    if (!raw_ticket && !pattern_pending && output_route_get()==LIVEVIEW_OUTPUT_BOTH) assert(out==dsi_frame);
    assert(out->timestamp==(display_pulls == 1 ? 97000U : 101000U));
    assert(raw_input_pending_locked(display_stream)==(display_pulls == 1));
}
static HD_RESULT uvc_output_push_frame(int *output, HD_VIDEO_FRAME *out, UINT32 session) {
    assert(session == 40U + display_pulls);
    expect_jpeg_frame(output, out);
    if (pattern_held) {
        assert(out->blk==17 && !mirror_held && !display_stream->proc_lease.held);
        assert(out->count==(display_pulls==1 ? 97U : 101U));
        if (display_pulls==jpeg_submit_failure_pull) return HD_ERR_NG;
        ++displayed;
        return HD_OK;
    }
    if (g_liveview_mirror)
        assert(mirror_held == 1 && out->blk == 2 && mirror_uv_alias);
    assert(display_stream->proc_lease.held);
    ++displayed;
    return HD_OK;
}
static HD_RESULT uvc_output_submit_frame(int *output, HD_VIDEO_FRAME *out, UINT32 session) {
    assert(session == 40U + display_pulls);
    expect_jpeg_frame(output, out);
    assert(g_liveview_mirror && !mirror_uv_alias && mirror_held == 1);
    assert(!display_stream->proc_lease.held);
    if (display_pulls == jpeg_submit_failure_pull) return HD_ERR_NG;
    jpeg_pending = out;
    ++displayed;
    return HD_OK;
}
static HD_RESULT uvc_output_wait_frame(int *output) {
    assert(output == &display_stream->uvc_output && jpeg_pending && mirror_held);
    ++jpeg_waits;
    if (jpeg_wait_failure) return HD_ERR_NG;
    jpeg_pending = NULL;
    return HD_OK;
}
static void reset_mirror_test(void) {
    display_pulls=display_releases=mirror_held=mirror_releases=mirror_overlaps=jpeg_waits=idle_with_jpeg=0;
    mirror_reserved[0]=mirror_reserved[1]=0;
    host_mask=7U; host_failure_pull=0;
    memset(routes,0,sizeof(routes));
    dsi_submits=dsi_fail_pull=last_colored=0;
    dsi_frame=NULL;
    pattern_mask=pattern_completed=0;
    pattern_held=0;
    jpeg_pending=NULL;
    display_release_failure=pseudo_failure_pull=mirror_failure_pull=jpeg_submit_failure_pull=jpeg_wait_failure=0;
}
'''

MAIN = r'''
typedef struct { UINT64 pixel; int result, nuc; } RAW_COPY_TEST;
static void *request_raw(void *arg)
{
    RAW_COPY_TEST *capture = arg;
    capture->result = capture->nuc
        ? liveview_copy_next_raw((UINTPTR)&capture->pixel, sizeof(capture->pixel))
        : liveview_request_raw_copy((UINTPTR)&capture->pixel, sizeof(capture->pixel), RAW_COPY_TDC);
    return NULL;
}

static void test_raw_copy_fast_path(void)
{
    VIDEO_LIVEVIEW stream = {0};
    HD_VIDEO_FRAME frame = {.timestamp = 12345};
    pthread_mutex_lock(&g_raw_copy_lock);
    liveview_service_raw_copy(&stream, &frame, 1); /* Idle path does not acquire the held lock. */
    pthread_mutex_unlock(&g_raw_copy_lock);

    for (int scenario = 0; scenario < 3; ++scenario) {
        shutter_open = scenario != 0;
        RAW_COPY_TEST capture = {.nuc = scenario == 2};
        pthread_t worker;
        assert(pthread_create(&worker, NULL, request_raw, &capture) == 0);
        while (!__atomic_load_n(&g_raw_copy_pending, __ATOMIC_ACQUIRE)) {
            struct timespec pause = {.tv_nsec = 1000000L};
            nanosleep(&pause, NULL);
        }
        liveview_service_raw_copy(&stream, &frame, 1);
        pthread_join(worker, NULL);
        assert(capture.result == (shutter_open ? 0 : -1));
        assert(capture.pixel == (shutter_open ? frame.timestamp + !capture.nuc : 0));
        liveview_service_raw_copy(&stream, &frame, 1);
    }
    assert(raw_copy_calls == 2);
    puts("PASS: idle RAW copy bypasses its mutex; TDC keeps shutter/BPR checks, NUC receives unpatched RAW");
}

static void *complete_later(void *arg) {
    VIDEO_LIVEVIEW *s=arg;
    HD_VIDEO_FRAME wrong={0}, matching={0};
    wrong.timestamp=9; wrong.count=77; /* Count must not override a valid timestamp. */
    raw_input_complete(s,&wrong);
    pthread_mutex_lock(&g_raw_input_lock); assert(raw_input_pending_locked(s)); pthread_mutex_unlock(&g_raw_input_lock);
    struct timespec delay={0,10000000}; nanosleep(&delay,NULL);
    matching.timestamp=12345; matching.count=77;
    raw_input_complete(s,&matching);
    return NULL;
}
static int fail_release, pulls, lease_releases;
static HD_RESULT mock_pull(HD_PATH_ID p, HD_VIDEO_FRAME *f, INT32 wait) {
    (void)p; (void)wait; ++pulls; f->count=pulls; f->timestamp=100+pulls; return HD_OK;
}
static HD_RESULT mock_release(HD_PATH_ID p, HD_VIDEO_FRAME *f) {
    (void)p;
    ++lease_releases;
    if (fail_release) { fail_release=0; f->count=9999; f->timestamp=0; return HD_ERR_NG; }
    assert(f->count==1 && f->timestamp==101); return HD_OK;
}
int main(void) {
    VIDEO_LIVEVIEW state={0}; HD_VIDEO_FRAME input={0}, output={0}; pthread_t worker;
    test_raw_copy_fast_path();
    assert(raw_profile_us() != 0);
    UINT64 stamps[] = {1, 3, 6, 10, 15, 21, 28};
    pthread_mutex_lock(&g_raw_profile_lock);
    raw_profile_record(stamps);
    pthread_mutex_unlock(&g_raw_profile_lock);
    assert(!g_raw_profile.count);
    for (unsigned k=0; k<9; ++k) raw_profile_record(stamps);
    assert(g_raw_profile.count==8 && g_raw_profile.next==1);
    for (unsigned k=0; k<6; ++k) assert(g_raw_profile.us[0][k]==k+2);
    stamps[3]=1;
    raw_profile_record(stamps);
    assert(g_raw_profile.next==1);
    raw_profile_print();
    assert(raw_input_wait(&state)==HD_OK && deadline_reads==0);
    uint16_t pixels[2][4]={{1,2,3,4},{0}};
    state.raw_input_slots[0].va=(UINTPTR)pixels[0];
    state.raw_input_slots[1].va=(UINTPTR)pixels[1];
    assert(raw_input_begin(&state,&input)==HD_ERR_NG); /* no completion identity */
    assert(!raw_input_pending_locked(&state) && state.raw_input_next_slot==0);
    input.timestamp=12345; input.count=77;
    assert(raw_input_begin(&state,&input)==HD_OK);
    assert(state.raw_input_next_slot==1 && state.raw_input_timestamp==12345);
    /* Prepare N+1 before N completes without writing N's owned buffer. */
    memcpy((void *)state.raw_input_slots[state.raw_input_next_slot].va,
        (uint16_t[]){5,6,7,8},sizeof(pixels[1]));
    assert(!memcmp(pixels[0],(uint16_t[]){1,2,3,4},sizeof(pixels[0])));
    assert(raw_input_begin(&state,&input)==HD_ERR_NG); /* bounded submitted depth */
    assert(state.raw_input_next_slot==1 && state.raw_input_timestamp==12345);
    assert(pthread_create(&worker,NULL,complete_later,&state)==0);
    assert(raw_input_wait(&state)==HD_OK);
    pthread_join(worker,NULL);
    /* Completion can arrive before the caller starts waiting. */
    assert(raw_input_begin(&state,&input)==HD_OK);
    raw_input_complete(&state,&input);
    assert(!raw_input_pending_locked(&state));
    raw_input_complete(&state,&input); /* A duplicate cannot restore ownership. */
    assert(!raw_input_pending_locked(&state));
    int reads_before_completed = deadline_reads;
    assert(raw_input_wait(&state)==HD_OK && deadline_reads==reads_before_completed);
    input.timestamp=0; input.count=88;
    assert(raw_input_begin(&state,&input)==HD_OK); output.count=87;
    raw_input_complete(&state,&output); assert(raw_input_pending_locked(&state));
    output.count=88; raw_input_complete(&state,&output);
    assert(!raw_input_pending_locked(&state));
    assert(raw_input_wait(&state)==HD_OK);
    input.count=89;
    assert(raw_input_begin(&state,&input)==HD_OK);
    raw_input_complete(&state,&output); /* stale completion for prior slot */
    assert(raw_input_pending_locked(&state));
    assert(raw_input_wait(&state)==HD_ERR_NG && raw_input_pending_locked(&state));
    assert(deadline_reads==reads_before_completed+1);
    assert(raw_input_drain(&state)==HD_ERR_NG && fault_stops==1);
    assert(raw_input_pending_locked(&state)); /* timeout/fault never retires hardware input */
    assert(raw_input_wait(&state)==HD_ERR_NG);
    assert(raw_input_begin(&state,&input)==HD_ERR_NG);
    raw_input_reset_after_stop(&state); /* simulated successful backend stop */
    assert(!raw_input_pending_locked(&state));
    state.stop_requested=0;
    assert(state.raw_input_next_slot==0);
    assert(raw_input_begin(&state,&input)==HD_OK);
    raw_input_cancel(&state); /* rejected backend push */
    assert(raw_input_wait(&state)==HD_OK);
    FRAME_LEASE lease={0}; HD_VIDEO_FRAME frame={0};
    assert(frame_lease_pull(&lease,mock_pull,1,&frame,100)==HD_OK);
    assert(frame_lease_pull(&lease,mock_pull,1,&frame,100)==HD_ERR_NG && pulls==1);
    fail_release=1;
    assert(frame_lease_release(&lease,mock_release,1)==HD_ERR_NG);
    assert(lease.held && lease.frame.count==1 && lease.frame.timestamp==101 && lease_releases==1);
    assert(frame_lease_release(&lease,mock_release,1)==HD_OK);
    assert(!lease.held && lease_releases==2);
    assert(frame_lease_release(&lease,mock_release,1)==HD_OK && lease_releases==2);
    UINTPTR va=123; HD_COMMON_MEM_VB_BLK block=456;
    unmap_fail=1;
    assert(release_thermal_frame_buffer(&va,&block,100,"test")==-5);
    assert(va==123 && block==456 && !block_releases);
    unmap_fail=0; block_fail=1;
    assert(release_thermal_frame_buffer(&va,&block,100,"test")==-6);
    assert(!va && block==456);
    block_fail=0;
    assert(release_thermal_frame_buffer(&va,&block,100,"test")==0 && !block);
    AGC_WEIGHTED_LUT weighted={.revision=1};
    state.temporal_nr=temporal_nr_create(4,4);
    assert(state.temporal_nr);
    state.agc_weighted_worker=agc_weighted_worker_start(4,4);
    assert(state.agc_weighted_worker);
    TEMPORAL_NR_FRAME filter;
    assert(!temporal_nr_begin(state.temporal_nr,4,4,0,&filter) && !filter.valid);
    memset(filter.history,0,16*sizeof(uint16_t));
    assert(state.temporal_nr->valid);
    iq_stream=&state;
    assert(agc_mode_set(AGC_MODE_OFF)==0);
    input.timestamp=12345; input.count=77;
    assert(raw_input_begin(&state,&input)==HD_OK);
    assert(pthread_create(&worker,NULL,complete_later,&state)==0);
    assert(agc_mode_request(AGC_MODE_WEIGHTED)==0);
    assert(liveview_apply_agc_request(&state)==HD_OK);
    pthread_join(worker,NULL);
    assert(agc_mode_get()==AGC_MODE_WEIGHTED && !applied_tone.tone.enable);
    assert(!state.temporal_nr->valid);
    for (unsigned i=0; i<AGC_WEIGHTED_TONE_NODES; ++i)
        weighted.tone.nodes[i]=(uint16_t)(4000U+ i);
    pthread_mutex_lock(&g_manual_calibration_lock);
    assert(liveview_program_weighted_tone(&state,&weighted)==HD_OK);
    assert(applied_tone.tone.enable);
    assert(applied_tone.id==2 && applied_tone.tone.mode==IQ_OP_TYPE_MANUAL);
    for (unsigned i=0; i<IQ_TONE_LEFT_NUM; ++i)
        assert(applied_tone.tone.manual_lut_left[i]==weighted.tone.nodes[i]);
    for (unsigned i=0; i<IQ_TONE_RIGHT_NUM; ++i)
        assert(applied_tone.tone.manual_lut_right[i]==weighted.tone.nodes[IQ_TONE_LEFT_NUM-1U+i]);
    int tone_calls=iq_calls;
    assert(liveview_program_weighted_tone(&state,&weighted)==HD_OK && iq_calls==tone_calls);
    ++weighted.revision;
    weighted.tone.input_offset_dn=2380;
    weighted.tone.input_gain_shift=5;
    assert(liveview_program_weighted_tone(&state,&weighted)==HD_OK && iq_calls==tone_calls);
    assert(state.weighted_tone.input_offset_dn==2380 && state.weighted_tone.input_gain_shift==5);
    weighted.tone.nodes[0]=1000;
    ++weighted.revision;
    assert(liveview_program_weighted_tone(&state,&weighted)==HD_OK && iq_calls==tone_calls+1);
    assert(applied_tone.tone.manual_lut_left[0]==1000);
    assert(liveview_program_weighted_tone(&state,NULL)!=HD_OK && iq_calls==tone_calls+1);
    ++weighted.revision;
    weighted.tone.nodes[0]=999;
    fail_tone=1;
    assert(liveview_program_weighted_tone(&state,&weighted)!=HD_OK);
    assert(!state.weighted_tone_revision);
    assert(applied_tone.tone.enable && applied_tone.tone.manual_lut_left[0]==1000);
    fail_tone=0;
    assert(liveview_program_weighted_tone(&state,&weighted)==HD_OK && applied_tone.tone.enable);
    pthread_mutex_unlock(&g_manual_calibration_lock);
    assert(applied_tone.tone.manual_lut_left[0]==999);
    assert(agc_mode_request(AGC_MODE_HISTOGRAM_P1_P99)==0);
    liveview_apply_agc_request(&state);
    assert(agc_mode_get()==AGC_MODE_HISTOGRAM_P1_P99 && !applied_tone.tone.enable);
    puts("PASS: RAW12 tone nodes, curve reuse, failed update retry and AGC switching");
    assert(agc_mode_request(AGC_MODE_OFF)==0);
    liveview_apply_agc_request(&state);
    assert(agc_mode_get()==AGC_MODE_OFF && applied_tone.tone.enable);
    fail_tone=1;
    assert(agc_mode_request(AGC_MODE_WEIGHTED)==0);
    liveview_apply_agc_request(&state); assert(agc_mode_get()==AGC_MODE_OFF);
    fail_tone=0; g_agc_baseline_valid=0;
    assert(agc_mode_request(AGC_MODE_WEIGHTED)==0);
    liveview_apply_agc_request(&state); assert(agc_mode_get()==AGC_MODE_OFF);
    g_agc_baseline_valid=1;
    AGC_WEIGHTED_WORKER *worker_before_failure=state.agc_weighted_worker;
    state.agc_weighted_worker=NULL;
    assert(agc_mode_request(AGC_MODE_HISTOGRAM_P1_P99)==0);
    liveview_apply_agc_request(&state); assert(agc_mode_get()==AGC_MODE_OFF);
    state.agc_weighted_worker=worker_before_failure;
    /* Both AGC modes restore tone and runtime Off on algorithm failure. */
    for (int mode=AGC_MODE_HISTOGRAM_P1_P99; mode<=AGC_MODE_WEIGHTED; ++mode) {
        assert(agc_mode_set((AGC_MODE)mode)==0);
        applied_tone.tone.enable=0;
        assert(raw_input_begin(&state,&input)==HD_OK);
        assert(pthread_create(&worker,NULL,complete_later,&state)==0);
        liveview_recover_agc_failure(&state);
        pthread_join(worker,NULL);
        assert(agc_mode_get()==AGC_MODE_OFF && applied_tone.tone.enable);
    }
    assert(agc_mode_set(AGC_MODE_WEIGHTED)==0);
    applied_tone.tone.enable=0; fail_tone=1;
    liveview_recover_agc_failure(&state);
    assert(agc_mode_get()==AGC_MODE_WEIGHTED && !applied_tone.tone.enable);
    fail_tone=0; g_agc_baseline_valid=0;
    int before=iq_calls;
    liveview_recover_agc_failure(&state);
    assert(iq_calls==before && agc_mode_get()==AGC_MODE_WEIGHTED);
    g_agc_baseline_valid=1;
    assert(raw_input_begin(&state,&input)==HD_OK);
    state.stop_requested=1;
    liveview_recover_agc_failure(&state);
    assert(iq_calls==before && raw_input_pending_locked(&state));
    raw_input_reset_after_stop(&state);

    agc_weighted_worker_stop(state.agc_weighted_worker);
    temporal_nr_destroy(state.temporal_nr);
    VIDEO_LIVEVIEW display={.proc_path=1};
    display_stream=&display;
    pseudo_failure_pull=2;
    input=(HD_VIDEO_FRAME){.timestamp=101000,.count=101};
    assert(raw_input_begin(&display,&input)==HD_OK);
    display_pipeline_thread(&display);
    assert(display_pulls==3 && display_releases==3 && displayed==2);
    assert(pseudo_calls==3 && !display.proc_lease.held);
    assert(!raw_input_pending_locked(&display));

    display=(VIDEO_LIVEVIEW){.proc_path=1};
    display_pulls=display_releases=0;
    display_release_failure=1;
    before=fault_stops;
    assert(raw_input_begin(&display,&input)==HD_OK);
    display_pipeline_thread(&display);
    assert(fault_stops==before+1 && display.proc_lease.held);
    assert(display.proc_lease.frame.timestamp==97000 && raw_input_pending_locked(&display));
    assert(display_pulls==1 && display_releases==1 && displayed==3);
    puts("PASS: VideoProc output reaches the encoder; only matching output returns RAW input ownership; failed release retains its lease");
    g_liveview_mirror=1;
    for (mirror_uv_alias=0; mirror_uv_alias<=1; ++mirror_uv_alias) {
        display=(VIDEO_LIVEVIEW){.proc_path=1};
        reset_mirror_test();
        const unsigned encoded_before=displayed;
        assert(raw_input_begin(&display,&input)==HD_OK);
        display_pipeline_thread(&display);
        assert(display_pulls==3 && display_releases==3 && mirror_releases==3);
        assert(displayed==encoded_before+3 && !display.proc_lease.held && !mirror_held);
        assert(mirror_overlaps==(mirror_uv_alias ? 0U : 2U));
        assert(jpeg_waits==(mirror_uv_alias ? 0U : 3U));
        assert(idle_with_jpeg==(mirror_uv_alias ? 0U : 1U));
    }
    puts("PASS: VPE prepares N+1 while JPEG owns N and retires the last frame during an underrun; an aliased output stays serial");

    mirror_uv_alias=0;
    for (int mirror=0; mirror<=1; ++mirror) {
        g_liveview_mirror=mirror;
        display=(VIDEO_LIVEVIEW){.proc_path=1};
        reset_mirror_test();
        host_mask=0;
        const unsigned old_displayed=displayed, old_pseudo=pseudo_calls;
        before=fault_stops;
        assert(raw_input_begin(&display,&input)==HD_OK);
        display_pipeline_thread(&display);
        assert(!raw_input_pending_locked(&display) && display_pulls==3 && display_releases==3);
        assert(!display.proc_lease.held && !mirror_held && !mirror_releases && !jpeg_waits);
        assert(displayed==old_displayed && pseudo_calls==old_pseudo && fault_stops==before);
    }
    display=(VIDEO_LIVEVIEW){.proc_path=1};
    reset_mirror_test();
    for (int mirror=0;mirror<=1;++mirror) {
        g_liveview_mirror=mirror;
        for (int mode=LIVEVIEW_OUTPUT_DSI;mode<=LIVEVIEW_OUTPUT_BOTH;++mode) {
            for (unsigned mask=0;mask<=7;mask+=7) {
                display=(VIDEO_LIVEVIEW){.proc_path=1};
                reset_mirror_test();
                routes[0]=routes[1]=routes[2]=mode;
                host_mask=mask;
                dsi_fail_pull=2;
                const unsigned encoded=displayed, colors=pseudo_calls;
                assert(raw_input_begin(&display,&input)==HD_OK);
                display_pipeline_thread(&display);
                assert(display_releases==3 && dsi_submits==3);
                assert(pseudo_calls==colors+3 && !mirror_held && !jpeg_pending);
                assert(displayed==encoded+((mask && mode==LIVEVIEW_OUTPUT_BOTH) ? 3U:0U));
                assert(!raw_input_pending_locked(&display));
            }
        }
    }
    display=(VIDEO_LIVEVIEW){.proc_path=1};
    reset_mirror_test();
    routes[0]=LIVEVIEW_OUTPUT_BOTH; routes[1]=LIVEVIEW_OUTPUT_DSI; routes[2]=LIVEVIEW_OUTPUT_UVC;
    const unsigned encoded_switch=displayed;
    assert(raw_input_begin(&display,&input)==HD_OK);
    display_pipeline_thread(&display);
    assert(dsi_submits==2 && jpeg_waits==2 && displayed==encoded_switch+2);
    assert(!mirror_held && !jpeg_pending && display_releases==3);
    puts("PASS: live UVC/DSI switching, DSI without a host and nonfatal display drops");

    for (int mode=LIVEVIEW_OUTPUT_UVC;mode<=LIVEVIEW_OUTPUT_BOTH;++mode) {
        display=(VIDEO_LIVEVIEW){.proc_path=1};
        reset_mirror_test();
        routes[0]=routes[1]=routes[2]=mode;
        pattern_mask=7U;
        const unsigned encoded=displayed, colors=pseudo_calls;
        assert(raw_input_begin(&display,&input)==HD_OK);
        display_pipeline_thread(&display);
        assert(display_releases==3 && pattern_completed==3 && !pattern_held);
        assert(dsi_submits==(mode == LIVEVIEW_OUTPUT_UVC ? 0U : 3U));
        assert(displayed==encoded+(mode == LIVEVIEW_OUTPUT_DSI ? 0U : 3U));
        assert(pseudo_calls==colors && !mirror_held);
    }
    display=(VIDEO_LIVEVIEW){.proc_path=1};
    reset_mirror_test();
    routes[0]=routes[1]=routes[2]=LIVEVIEW_OUTPUT_BOTH;
    raw_ticket=3;
    pattern_mask=7U;
    const unsigned camera_only=displayed;
    assert(raw_input_begin(&display,&input)==HD_OK);
    display_pipeline_thread(&display);
    assert(!dsi_submits && !pattern_completed && displayed==camera_only+3 && !jpeg_pending);
    raw_ticket=0;
    display=(VIDEO_LIVEVIEW){.proc_path=1};
    reset_mirror_test();
    routes[0]=routes[1]=routes[2]=LIVEVIEW_OUTPUT_BOTH;
    pattern_pending=1;
    assert(raw_input_begin(&display,&input)==HD_OK);
    display_pipeline_thread(&display);
    assert(!dsi_submits && !pattern_completed && displayed==camera_only+6 && !jpeg_pending);
    /* During the same switch, stop processing as soon as there is no
     * destination. The last UVC JPEG must still release its mirror slot. */
    for (int dual=0; dual<2; ++dual) {
        display=(VIDEO_LIVEVIEW){.proc_path=1};
        reset_mirror_test();
        g_liveview_mirror=1;
        routes[0]=routes[1]=routes[2]=dual ? LIVEVIEW_OUTPUT_BOTH : LIVEVIEW_OUTPUT_DSI;
        host_mask=dual ? 1U : 0U;
        const unsigned colors=pseudo_calls, encoded=displayed, expected=dual ? 1U : 0U;
        mirror_failure_pull=expected+1; /* Reaching mirror here would stop Liveview. */
        before=fault_stops;
        assert(raw_input_begin(&display,&input)==HD_OK);
        display_pipeline_thread(&display);
        assert(fault_stops==before && display_releases==3 && !dsi_submits);
        assert(displayed==encoded+expected && pseudo_calls==colors+expected);
        assert(jpeg_waits==expected && mirror_releases==expected && !mirror_held && !jpeg_pending);
    }
    pattern_pending=0;
    display=(VIDEO_LIVEVIEW){.proc_path=1};
    reset_mirror_test();
    routes[0]=routes[1]=routes[2]=LIVEVIEW_OUTPUT_BOTH;
    pattern_mask=2U; /* Camera, test pattern, camera again. */
    const unsigned colors_before=pseudo_calls;
    assert(raw_input_begin(&display,&input)==HD_OK);
    display_pipeline_thread(&display);
    assert(dsi_submits==3 && jpeg_waits==2 && pattern_completed==1);
    assert(pseudo_calls==colors_before+2 && !pattern_held && !jpeg_pending && !mirror_held);

    display=(VIDEO_LIVEVIEW){.proc_path=1};
    reset_mirror_test();
    pattern_mask=1U;
    jpeg_submit_failure_pull=1;
    before=fault_stops;
    assert(raw_input_begin(&display,&input)==HD_OK);
    display_pipeline_thread(&display);
    assert(fault_stops==before+1 && pattern_held && !pattern_completed);
    assert(!display.proc_lease.held && display_releases==1);
    puts("PASS: one pattern for UVC and DSI, clean switching and JPEG failure retains the pattern lease");

    display=(VIDEO_LIVEVIEW){.proc_path=1};
    reset_mirror_test();
    host_mask=5U; /* First and third pulls have a host. The middle pull must retire the first JPEG. */
    const unsigned before_gap=displayed, before_color=pseudo_calls;
    assert(raw_input_begin(&display,&input)==HD_OK);
    display_pipeline_thread(&display);
    assert(!raw_input_pending_locked(&display) && display_releases==3 && !display.proc_lease.held);
    assert(displayed==before_gap+2 && pseudo_calls==before_color+2);
    assert(!mirror_overlaps && mirror_releases==2 && jpeg_waits==2 && !mirror_held && !jpeg_pending);

    display=(VIDEO_LIVEVIEW){.proc_path=1};
    reset_mirror_test();
    host_mask=1U;
    jpeg_wait_failure=1;
    before=fault_stops;
    assert(raw_input_begin(&display,&input)==HD_OK);
    display_pipeline_thread(&display);
    assert(fault_stops==before+1 && display_releases==2 && !display.proc_lease.held);
    assert(!raw_input_pending_locked(&display) && jpeg_waits==1 && mirror_held==1 && jpeg_pending);

    display=(VIDEO_LIVEVIEW){.proc_path=1};
    reset_mirror_test();
    host_mask=0; host_failure_pull=1;
    before=fault_stops;
    assert(raw_input_begin(&display,&input)==HD_OK);
    display_pipeline_thread(&display);
    assert(fault_stops==before+1 && display_pulls==1 && !mirror_held && !jpeg_pending);
    puts("PASS: idle host bypasses VPE/color/JPEG, returns VideoProc frames and still retires pending JPEG or stops on failure");

    display=(VIDEO_LIVEVIEW){.proc_path=1};
    reset_mirror_test();
    pseudo_failure_pull=2;
    unsigned encoded_before=displayed;
    assert(raw_input_begin(&display,&input)==HD_OK);
    display_pipeline_thread(&display);
    assert(displayed==encoded_before+2 && jpeg_waits==2 && mirror_releases==3);
    assert(display_releases==3 && mirror_overlaps==1 && !mirror_held && !jpeg_pending);
    puts("PASS: dropping N+1 during pseudo color releases only safe buffers and continues the JPEG pipeline");

    display=(VIDEO_LIVEVIEW){.proc_path=1};
    reset_mirror_test();
    display_release_failure=1;
    encoded_before=displayed;
    before=fault_stops;
    assert(raw_input_begin(&display,&input)==HD_OK);
    display_pipeline_thread(&display);
    assert(fault_stops==before+1 && display.proc_lease.held && mirror_held);
    assert(display_releases==1 && !mirror_releases && displayed==encoded_before);

    display=(VIDEO_LIVEVIEW){.proc_path=1};
    reset_mirror_test();
    mirror_failure_pull=2;
    before=fault_stops;
    assert(raw_input_begin(&display,&input)==HD_OK);
    display_pipeline_thread(&display);
    assert(fault_stops==before+1 && displayed==encoded_before+1);
    assert(display.proc_lease.held && display_releases==1 && jpeg_pending && mirror_held==1);
    puts("PASS: if VPE fails on N+1, Stop retains its source and the previous pending JPEG input");

    display=(VIDEO_LIVEVIEW){.proc_path=1};
    reset_mirror_test();
    jpeg_wait_failure=1;
    before=fault_stops;
    encoded_before=displayed;
    assert(raw_input_begin(&display,&input)==HD_OK);
    display_pipeline_thread(&display);
    assert(fault_stops==before+1 && displayed==encoded_before+1 && mirror_overlaps==1);
    assert(display_releases==2 && !mirror_releases && jpeg_pending && mirror_held==2);

    display=(VIDEO_LIVEVIEW){.proc_path=1};
    reset_mirror_test();
    jpeg_submit_failure_pull=2;
    before=fault_stops;
    encoded_before=displayed;
    assert(raw_input_begin(&display,&input)==HD_OK);
    display_pipeline_thread(&display);
    assert(fault_stops==before+1 && displayed==encoded_before+1 && mirror_overlaps==1);
    assert(display_releases==2 && mirror_releases==1 && !jpeg_pending && mirror_held==1);
    puts("PASS: JPEG wait and submission failures keep the affected VPE slots reserved for Stop");
    puts("PASS: real live AGC switch restores ISP tone, resets history and preserves mode on IQ/storage failure");
    puts("PASS: AGC failure restores tone and runtime Off; failed restore/Stop never publishes mismatched state");
    puts("PASS: alternate RAW preparation, single matched completion, early/stale/count/timeout/cancel/stop");
    puts("PASS: original lease survives failed/mutating release; retry and double-release guards");
}
'''


def main():
    import firmware as fw
    cc = shutil.which(os.environ.get("CC", "gcc"))
    assert cc
    env = dict(os.environ)
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env.get("PATH", "")
    sync = fw.definitions(fw.pipeline("Buffer/frame_sync.c"), "raw_input_pending_locked", "raw_input_begin",
                          "raw_input_cancel", "raw_input_reset_after_stop", "raw_input_complete", "raw_input_wait",
                          "raw_input_drain")
    with tempfile.TemporaryDirectory(prefix="raw_completion_") as name:
        tmp = Path(name)
        (tmp / "hdal.h").write_text('''#pragma once
#include <stdint.h>
typedef uint64_t UINT64;
typedef uint32_t UINT32;
typedef uintptr_t UINTPTR;
typedef uintptr_t HD_COMMON_MEM_VB_BLK;
typedef int INT32;
typedef int HD_PATH_ID;
typedef int HD_RESULT;
typedef struct { UINT64 timestamp, count; HD_COMMON_MEM_VB_BLK blk; UINTPTR phy_addr[2]; } HD_VIDEO_FRAME;
#define HD_OK 0
#define HD_ERR_NG (-1)
#define HD_ERR_UNDERRUN (-2)
#define HD_ERR_TIMEDOUT (-3)
''', encoding="utf-8")
        unit = tmp / "completion.c"
        cal = fw.pipeline("Calibration/calibration_control.c")
        copy_state = (fw.declarations(fw.pipeline("liveview_internal.h"), "RAW_COPY_SOURCE") +
                      "\n".join(line for line in cal.splitlines() if line.startswith("static ") and
                                " g_raw_copy_" in line) + "\n")
        tone = fw.definitions(fw.pipeline("Processing/tone_control.c"), "liveview_program_weighted_tone",
                              "liveview_commit_agc_mode", "liveview_apply_agc_request", "liveview_recover_agc_failure")
        display = fw.definitions(fw.pipeline("Processing/display_pipeline.c"), "liveview_proc_release",
                                 "liveview_jpeg_failure", "liveview_release_mirrored_frame",
                                 "liveview_retire_mirrored_jpeg", "display_pipeline_thread")
        profile = ('#include "Pipeline/Diagnostics/pipeline_profile.c"\n')
        unit.write_text(PREFIX + "\n#define clock_gettime raw_deadline_clock\n" + sync +
                        "#undef clock_gettime\n" + copy_state + RAW_COPY_PREFIX +
                        fw.definitions(cal, "liveview_request_raw_copy", "liveview_copy_next_raw",
                                       "liveview_service_raw_copy") +
                        BUFFER_PREFIX + fw.definitions(fw.pipeline("Buffer/thermal_buffer.c"),
                                                       "release_thermal_frame_buffer") +
                        AGC_PREFIX + tone + DISPLAY_PREFIX + display + profile + MAIN, encoding="utf-8")
        exe = tmp / "completion.exe"
        subprocess.run([cc, "-std=gnu11", "-D__LINUX", "-O2", "-Wall", "-Wextra", "-Werror", "-I", str(tmp),
                        "-I", str(ROOT), str(unit),
                        str(ROOT / "Enhancement/AGC/agc_mode.c"),
                        str(ROOT / "Control/Menu/menu_input.c"),
                        str(ROOT / "Enhancement/Noise/nr_worker.c"),
                        str(ROOT / "Enhancement/Noise/Temporal_NR/temporal_nr.c"),
                        str(ROOT / "Enhancement/AGC/agc_histogram_p1_p99.c"),
                        str(ROOT / "Enhancement/AGC/agc_weighted.c"),
                        str(ROOT / "Enhancement/AGC/agc_lut_worker.c"),
                        str(ROOT / "Enhancement/AGC/agc_tone_fit.c"),
                        str(ROOT / "Enhancement/Preview/preview_pack.c"), "-pthread", "-lm", "-o", str(exe)], env=env, check=True)
        subprocess.run([str(exe)], env=env, check=True, timeout=10)


if __name__ == "__main__":
    main()
