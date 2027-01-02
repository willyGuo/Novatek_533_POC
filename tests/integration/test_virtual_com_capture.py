"""Run the real capture-copy/RAW writer thread with a controllable PC ACK adapter."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
PREFIX = r'''
#define _GNU_SOURCE
#include <assert.h>
#include <pthread.h>
#include <stdint.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "Control/VirtualCOM/virtual_com.h"
#include "Pipeline/liveview.h"
#include "Device/Shutter/shutter.h"
#include "Enhancement/AGC/agc_mode.h"
typedef uint32_t UINT32;
typedef uint64_t UINT64;
typedef int HD_RESULT;
#define HD_OK 0
#define HD_ERR_NG (-1)
#define RAW_ACTIVE_W 2U
#define RAW_ACTIVE_H 2U
#define RAW_SIZE_W RAW_ACTIVE_W
#define RAW_SIZE_H RAW_ACTIVE_H
#define HD_COMMON_MEM_DMA_FROM_DEVICE 1
#define SNAPSHOT_FRAME_BYTES 8U
typedef struct { unsigned char *data; UINT64 timestamp; } HD_VIDEO_FRAME;
typedef struct {
    int stop_requested;
    int startup_ffc_done;
    UINT64 startup_tdc_next_ms;
    int corrected_q3;
    unsigned cap_snap;
    struct { int held; } cap_lease;
} VIDEO_LIVEVIEW;
static inline int liveview_is_stopping(const VIDEO_LIVEVIEW *s) { return s->stop_requested; }
static UINT64 clock_ms=123;
static void usleep(unsigned delay);
static UINT64 liveview_get_time_ms(void) { return clock_ms; }
static pthread_mutex_t g_shutter_calibration_lock=PTHREAD_MUTEX_INITIALIZER;
static GPIO_SHUTTER_STATE shutter_state=GPIO_SHUTTER_OPEN;
GPIO_SHUTTER_STATE gpio_shutter_get_state(void) { return shutter_state; }
static int copy_active_raw_frame(VIDEO_LIVEVIEW *stream,const HD_VIDEO_FRAME *f,unsigned char *out,size_t n,int repair) { (void)stream; assert(f && n==8 && !repair);memcpy(out,f->data,n);return 0; }
static int snapshot_get_next_id(UINT32 *out) { *out=1;return 0; }
static pthread_mutex_t pc_lock=PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t pc_cond=PTHREAD_COND_INITIALIZER;
static int pc_entered,pc_release,pc_fail,sends,events;
static uint32_t last_event_request;
static int last_event_stopped;
static int retrying, retry_attempts;
static uint64_t retry_index;
static uint32_t retry_session;
static char retry_filename[128];
int virtual_com_raw(uint32_t request,uint32_t session,uint32_t link,const char *kind,const char *stage,
 const char *filename,uint64_t index,uint64_t timestamp,const unsigned char *data,size_t size,unsigned w,unsigned h,int allow_retry)
{
    assert(session && link==5 && timestamp==123456 && size==8 && w==2 && h==2);
    assert(!strcmp(stage,"original") || !strcmp(stage,"corrected") || !strcmp(stage,"agc"));
    unsigned char expected=!strcmp(stage,"original")?0x10:!strcmp(stage,"corrected")?0x20:0x30;
    for(size_t i=0;i<size;++i)assert(data[i]==expected);
    pthread_mutex_lock(&pc_lock); ++sends;pc_entered=1;pthread_cond_broadcast(&pc_cond);
    while(!pc_release)pthread_cond_wait(&pc_cond,&pc_lock);
    int ret=pc_fail?VCOM_RAW_USB_WRITE_FAILED:0;
    if (retrying && (request==300 || (request==301 && !strcmp(stage,"corrected")))) {
        assert(!strcmp(kind,request==300 ? "recording" : "snapshot"));
        if (retry_attempts++ == 0) {
            assert(allow_retry);
            retry_index=index;
            retry_session=session;
            snprintf(retry_filename,sizeof(retry_filename),"%s",filename);
            ret=VCOM_RAW_RETRY;
        } else {
            assert(retry_attempts==2 && !allow_retry);
            assert(index==retry_index && session==retry_session && !strcmp(filename,retry_filename));
        }
    }
    pthread_mutex_unlock(&pc_lock);return ret;
}
void virtual_com_event(uint32_t request,const char *event)
{
    assert(strstr(event,"\"link_session\":5"));
    pthread_mutex_lock(&pc_lock);
    last_event_request=request;
    last_event_stopped=strstr(event,"\"active\":false") && strstr(event,"\"reason\":\"user requested stop\"");
    ++events;pthread_cond_broadcast(&pc_cond);pthread_mutex_unlock(&pc_lock);
}
'''
SCHEDULER = r'''
static struct { int running; VIDEO_LIVEVIEW stream[1]; } g_liveview;
static int link_ready=1, upload_busy;
static AGC_MODE active_agc=AGC_MODE_OFF;
int virtual_com_ready(void) { return link_ready; }
int virtual_com_upload_busy(void) { return upload_busy; }
int liveview_manual_calibration_busy(void) { return 0; }
uint32_t virtual_com_capture_id(void) { return 12; }
uint32_t virtual_com_session(void) { return 5; }
void liveview_control_lock(void) {}
void liveview_control_unlock(void) {}
AGC_MODE agc_mode_get(void) { return active_agc; }
static unsigned g_startup_skip_frames, g_fps=30;
static int g_shutter_calibrating;
static int preview_only, calibrated, resumed, mock_transfer_pending;
static int raw_submit_failure, sleep_calls;
static int request_kind, expected_request, finished_tests, forced_refresh, fail_cycle;
static pthread_mutex_t g_manual_calibration_lock=PTHREAD_MUTEX_INITIALIZER;
static int g_manual_calibration_active;
static int tdc_inits;
static int tdc_update_correction_table(void) { ++tdc_inits; return HD_OK; }
static unsigned tdc_get_interval_sec(void) { return 60; }
static int rawall_pending=1, drain_calls, drain_failure, fault_stops;
static int startup_ffc;
static unsigned skipped;
static int output_waits, abort_outputs, cancel_calibration;
static void skip_vcap_frame(VIDEO_LIVEVIEW *s,unsigned n) {
    (void)s; skipped += n; output_waits=0;
}
static void liveview_wait_for_outputs(VIDEO_LIVEVIEW *s) {
    assert(++output_waits==1 && !resumed);
    if (startup_ffc) assert(skipped==(s->startup_ffc_done ? 0U : 30U) && calibrated==1);
    if (abort_outputs) s->stop_requested=1;
}
static int ffc_is_startup_enabled(void) { return startup_ffc; }
static int liveview_prepare_shutter_interval(UINT64 *next) {
    if (!*next) *next = calibrated ? 10000 : 123;
    return 0;
}
static int liveview_ffc_request_pending(void) { return request_kind != 0; }
static int liveview_take_ffc_test_request(LIVEVIEW_FFC_RAW_CAPTURE **capture) {
    assert(!raw_recording_transfer_pending() && preview_only == 1);
    int kind=request_kind; request_kind=0; *capture=NULL; return kind;
}
static int liveview_poll_corrections(UINT64 *next) {
    (void)next;
    assert(!request_kind);
    return forced_refresh && !calibrated;
}
static void liveview_finish_ffc_test(int result) {
    assert(expected_request && calibrated && !g_shutter_calibrating);
    assert(result == (fail_cycle ? -1 : 0));
    ++finished_tests;
}
static void liveview_set_ffc_test_worker_active(int active) { (void)active; }
static void liveview_request_fault_stop(VIDEO_LIVEVIEW *s,int reason) {
    assert(!reason && (drain_failure || fail_cycle)); ++fault_stops; s->stop_requested=1;
}
static HD_RESULT raw_input_drain(VIDEO_LIVEVIEW *s) {
    /* The real worker must finish the PC file before draining RAWALL, and
       RAWALL completion must precede the physical shutter/calibration. */
    assert(!raw_recording_transfer_pending() && !calibrated && !g_shutter_calibrating);
    ++drain_calls;
    if (drain_failure) {
        liveview_request_fault_stop(s,0);
        return HD_ERR_NG; /* Retain hardware-owned input on timeout. */
    }
    rawall_pending=0;
    return HD_OK;
}
static void usleep(unsigned delay) { assert(delay == 100); ++sleep_calls; }
static int liveview_run_shading_calibration(VIDEO_LIVEVIEW *s,UINT64 *next) {
    (void)s; (void)next;
    assert(expected_request == 2 && g_shutter_calibrating && preview_only == 1);
    assert(!raw_recording_transfer_pending() && drain_calls == 1 && !rawall_pending);
    ++calibrated;
    return fail_cycle ? -1 : 0;
}
static int liveview_run_shutter_calibration_cycle(VIDEO_LIVEVIEW *s,UINT64 *next,int test,int force,
    LIVEVIEW_FFC_RAW_CAPTURE *capture)
{
    (void)s; (void)next;
    assert(test == (expected_request == 1) && force == (forced_refresh || startup_ffc));
    assert(!capture && preview_only == !startup_ffc);
    if (startup_ffc) assert(skipped == 30 && !resumed);
    assert(g_shutter_calibrating && !raw_recording_transfer_pending());
    assert(drain_calls==1 && !rawall_pending);
    ++calibrated;
    if (cancel_calibration) s->stop_requested=1;
    return fail_cycle ? -1 : 0;
}
static void raw_points_cancel(const char *reason) { assert(reason); }
static int liveview_process_live_frame(VIDEO_LIVEVIEW *s,VCAP_RATE_LIMIT *rate,int record_frame)
{
    assert(output_waits==1 && !abort_outputs);
    assert(rate->period_us==33333 && !rate->next_us);
    if (record_frame) {
        assert(calibrated==1 && !g_shutter_calibrating);
        if (raw_submit_failure) {
            raw_submit_failure = 0;
            return 0;
        }
        ++resumed;
        s->stop_requested=1;
    } else {
        assert(!calibrated && raw_recording_transfer_pending() && mock_transfer_pending);
        ++preview_only;
        rate->next_us = 123456; /* FFC must restart the cadence. */
        /* Model the USB worker finishing its current file during preview. */
        pthread_mutex_lock(&g_snapshot_writer.lock);
        g_raw_recording.job=0;
        pthread_mutex_unlock(&g_snapshot_writer.lock);
    }
    return 1;
}
'''
MAIN = r'''
static void submit_recording(HD_VIDEO_FRAME *input, HD_VIDEO_FRAME *corrected, HD_VIDEO_FRAME *agc)
{
    if (raw_recording_reserve(g_raw_recording.bpr_capture))
        raw_recording_queue(&g_liveview.stream[0], input, corrected, agc, 0);
}
static void wait_pc(void)
{
    struct timespec deadline;clock_gettime(CLOCK_REALTIME,&deadline);deadline.tv_sec+=3;
    pthread_mutex_lock(&pc_lock);while(!pc_entered)assert(!pthread_cond_timedwait(&pc_cond,&pc_lock,&deadline));pthread_mutex_unlock(&pc_lock);
}
static void release_pc(int fail)
{pthread_mutex_lock(&pc_lock);pc_fail=fail;pc_release=1;pthread_cond_broadcast(&pc_cond);pthread_mutex_unlock(&pc_lock);}
static void reset_pc(void)
{pthread_mutex_lock(&pc_lock);pc_entered=pc_release=pc_fail=0;pthread_mutex_unlock(&pc_lock);}
static void wait_idle(void)
{
    struct timespec deadline;clock_gettime(CLOCK_REALTIME,&deadline);deadline.tv_sec+=3;
    pthread_mutex_lock(&g_snapshot_writer.lock);
    while(g_snapshot_writer.busy)assert(!pthread_cond_timedwait(&g_snapshot_writer.cond,&g_snapshot_writer.lock,&deadline));
    pthread_mutex_unlock(&g_snapshot_writer.lock);
}
static void test_capture_start_checks(void)
{
    g_liveview.running=1;
    g_snapshot_writer.thread_created=1;
    g_snapshot_writer.exit_requested=0;
    LIVEVIEW_FFC_RAW_CAPTURE owner = {0}, other = {0};
    assert(raw_export_claim_ffc(&owner) == 0 && raw_export_status().capture_busy);
    assert(raw_export_claim_ffc(&other) < 0);
    raw_export_release_ffc(&other);
    assert(liveview_remote_snapshot(-1,1) == LIVEVIEW_RAW_START_BUSY);
    assert(liveview_remote_record_start(0,2,2) == LIVEVIEW_RAW_START_BUSY);
    raw_export_release_ffc(&owner);
    assert(!raw_export_status().capture_busy);
    assert(liveview_remote_record_start(0,0,2)==LIVEVIEW_RAW_START_INVALID);
    assert(liveview_remote_record_start(0,1000001,2)==LIVEVIEW_RAW_START_INVALID);
    assert(liveview_remote_snapshot(2,1)==LIVEVIEW_RAW_START_AGC_DISABLED);
    assert(liveview_remote_record_start(2,30,2)==LIVEVIEW_RAW_START_AGC_DISABLED);
    assert(liveview_remote_snapshot(3,1)==LIVEVIEW_RAW_START_INVALID);
    assert(liveview_remote_record_start(3,30,2)==LIVEVIEW_RAW_START_INVALID);
    assert(!g_snapshot_writer.busy && !g_raw_recording.active && !g_liveview.stream[0].cap_snap);

    assert(liveview_remote_record_start(0,30,2)==LIVEVIEW_RAW_START_OK);
    assert(liveview_remote_snapshot(-1,1)==LIVEVIEW_RAW_START_BUSY);
    /* The writer has been joined, so Stop cannot race ahead of these checks. */
    int before=events;
    liveview_remote_record_stop();
    assert(!g_raw_recording.active && !g_raw_recording.job && !g_snapshot_writer.busy);
    assert(liveview_remote_record_start(1,30,3)==LIVEVIEW_RAW_START_BUSY);
    assert(liveview_remote_bpr_record_start(1,4)==LIVEVIEW_RAW_START_BUSY);
    assert(g_raw_recording.event_pending && g_raw_recording.request_id==2);
    g_snapshot_writer.exit_requested=1;
    snapshot_writer_thread(NULL); /* Drain the pending notification, then exit. */
    g_snapshot_writer.exit_requested=0;
    assert(events==before+1 && last_event_request==2 && last_event_stopped);
    assert(!g_raw_recording.event_pending);
    assert(liveview_remote_record_start(1,30,3)==LIVEVIEW_RAW_START_OK);
    puts("PASS: Stop retains its recording event and request ID until the writer takes it");
    g_raw_recording.active=0;
    assert(liveview_remote_snapshot(-1,1)==LIVEVIEW_RAW_START_OK);
    g_snapshot_writer.busy=g_liveview.stream[0].cap_snap=0;

    active_agc=AGC_MODE_WEIGHTED;
    assert(liveview_remote_record_start(2,30,2)==LIVEVIEW_RAW_START_OK);
    g_raw_recording.active=0;
    assert(liveview_remote_snapshot(2,1)==LIVEVIEW_RAW_START_OK);
    g_snapshot_writer.busy=g_liveview.stream[0].cap_snap=0;
    upload_busy=1;
    assert(liveview_remote_snapshot(-1,402)==LIVEVIEW_RAW_START_BUSY);
    upload_busy=0;
    g_liveview.stream[0].stop_requested=1;
    assert(liveview_remote_record_start(0,30,2)==LIVEVIEW_RAW_START_UNAVAILABLE);
    assert(liveview_remote_snapshot(-1,403)==LIVEVIEW_RAW_START_UNAVAILABLE);
    puts("PASS: actual Snapshot and Recording runtime checks agree for AGC, invalid stages and busy states");
}
static void wait_event(uint32_t request)
{
    struct timespec deadline;clock_gettime(CLOCK_REALTIME,&deadline);deadline.tv_sec+=3;
    pthread_mutex_lock(&pc_lock);
    while(last_event_request!=request)assert(!pthread_cond_timedwait(&pc_cond,&pc_lock,&deadline));
    pthread_mutex_unlock(&pc_lock);
}
static void test_bpr_recording(HD_VIDEO_FRAME *input)
{
    g_liveview.running=1;
    shutter_state=GPIO_SHUTTER_CLOSED;
    assert(liveview_remote_bpr_record_start(1,2)==LIVEVIEW_RAW_START_SHUTTER_CLOSED);
    assert(!g_raw_recording.bpr_capture);
    shutter_state=GPIO_SHUTTER_OPEN;
    wait_event(20);
    assert(liveview_remote_bpr_record_start(1,2)==LIVEVIEW_RAW_START_OK);
    assert(g_raw_recording.bpr_capture);
    assert(liveview_remote_record_start(0,1,3)==LIVEVIEW_RAW_START_BUSY);
    assert(!raw_recording_reserve(0)); /* An already patched frame is ineligible. */
    assert(!raw_recording_transfer_pending());
    reset_pc();
    submit_recording(input,NULL,NULL);wait_pc();
    assert(g_raw_recording.bpr_capture);
    release_pc(0);wait_idle();
    assert(!g_raw_recording.bpr_capture && g_raw_recording.saved==1);
    wait_event(2);

    assert(liveview_remote_bpr_record_start(1,3)==LIVEVIEW_RAW_START_OK);
    liveview_remote_bpr_cancel();
    wait_event(3);
    assert(!g_raw_recording.bpr_capture);

    assert(liveview_remote_bpr_record_start(1,4)==LIVEVIEW_RAW_START_OK);
    reset_pc();submit_recording(input,NULL,NULL);wait_pc();
    release_pc(1);wait_idle();
    assert(!g_raw_recording.bpr_capture && !g_raw_recording.saved);
    wait_event(4);
    assert(events==7);
    puts("PASS: BPR recording accepts only unpatched frames and ends bypass after success, cancel or failure");
}
static void test_recording_retry(HD_VIDEO_FRAME *input)
{
    for (int stop=0; stop<=1; ++stop) {
        reset_pc();
        retrying=1;
        retry_attempts=0;
        assert(liveview_remote_record_start(0,1,300)==LIVEVIEW_RAW_START_OK);
        submit_recording(input,NULL,NULL);
        wait_pc();
        if (stop) {
            pthread_mutex_lock(&g_snapshot_writer.lock);
            raw_recording_stop_locked("user requested stop");
            pthread_mutex_unlock(&g_snapshot_writer.lock);
        }
        release_pc(0);
        wait_idle();
        assert(retry_attempts==(stop ? 1 : 2));
        assert(g_raw_recording.saved==(stop ? 0U : 1U));
        assert(!g_raw_recording.active);
        assert(!strcmp(g_raw_recording.reason,stop ? "user requested stop" : "requested image count reached"));
        retrying=0;
    }
    puts("PASS: recording retries the same frame once; stop suppresses the retry and preserves its reason");
}
static void test_snapshot_retry(HD_VIDEO_FRAME *input,HD_VIDEO_FRAME *corrected,
    HD_VIDEO_FRAME *agc)
{
    reset_pc();
    retrying=1;
    retry_attempts=0;
    int before=sends;
    assert(liveview_remote_snapshot(-1,301)==LIVEVIEW_RAW_START_OK);
    VIDEO_LIVEVIEW *stream = &g_liveview.stream[0];
    stream->cap_lease.held=1;
    assert(stream->cap_snap==7U);
    service_preview_capture(stream,*input,corrected,NULL,1,0);
    assert(stream->cap_snap); /* A late snapshot must wait for an AGC output. */
    service_preview_capture(stream,*input,corrected,agc,1,0);
    assert(!stream->cap_snap);
    wait_pc();
    release_pc(0);
    wait_idle();
    assert(retry_attempts==2 && sends-before==4);
    retrying=0;
    puts("PASS: snapshot resends only the rejected stage and finishes the other stages");
}
static void test_raw_capture_without_agc_output(HD_VIDEO_FRAME *input, HD_VIDEO_FRAME *corrected,
    HD_VIDEO_FRAME *agc)
{
    VIDEO_LIVEVIEW *stream = &g_liveview.stream[0];
    active_agc=AGC_MODE_WEIGHTED;
    for (int stage=0; stage<2; ++stage) {
        unsigned expected_mask=1U << (unsigned)stage;
        reset_pc();
        int before=sends;
        assert(liveview_remote_snapshot(stage,302)==LIVEVIEW_RAW_START_OK);
        assert(stream->cap_snap==expected_mask);
        stream->cap_lease.held=0;
        service_preview_capture(stream,*input,corrected,NULL,1,1);
        assert(stream->cap_snap==expected_mask);
        stream->cap_lease.held=1;
        service_preview_capture(stream,*input,corrected,NULL,1,1);
        assert(!stream->cap_snap);
        wait_pc();release_pc(0);wait_idle();
        assert(sends==before+1);

        reset_pc();
        before=sends;
        assert(liveview_remote_record_start(stage,1,303)==LIVEVIEW_RAW_START_OK);
        assert(!stream->cap_snap);
        assert(raw_recording_reserve(0)==expected_mask);
        raw_recording_cancel_reservation();
        service_preview_capture(stream,*input,corrected,NULL,1,1);
        wait_pc();release_pc(0);wait_idle();
        assert(sends==before+1 && !g_raw_recording.active);
    }
    reset_pc();
    assert(liveview_remote_record_start(2,1,304)==LIVEVIEW_RAW_START_OK);
    /* A request starting after planning waits for the next frame. */
    service_preview_capture(stream,*input,corrected,NULL,1,0);
    assert(g_raw_recording.active && !g_snapshot_writer.busy);
    service_preview_capture(stream,*input,corrected,agc,1,1);
    wait_pc();release_pc(0);wait_idle();
    assert(!g_raw_recording.active);
    assert(liveview_remote_record_start(2,1,305)==LIVEVIEW_RAW_START_OK);
    service_preview_capture(stream,*input,corrected,NULL,0,1);
    assert(!g_raw_recording.active);
    wait_event(305);
    /* STOP while the worker is producing a reserved image cannot let a
       new session take the buffer, or send a stale recording job. */
    assert(liveview_remote_record_start(2,1,307)==LIVEVIEW_RAW_START_OK);
    assert(raw_recording_reserve(0)==4U);
    pthread_mutex_lock(&g_snapshot_writer.lock);
    raw_recording_stop_locked("user requested stop");
    pthread_mutex_unlock(&g_snapshot_writer.lock);
    assert(liveview_remote_snapshot(0,308)==LIVEVIEW_RAW_START_BUSY);
    assert(liveview_remote_record_start(1,1,309)==LIVEVIEW_RAW_START_BUSY);
    raw_recording_queue(stream,input,corrected,agc,0);
    assert(!g_snapshot_writer.busy && !g_raw_recording.job && !g_snapshot_writer.pending);
    active_agc=AGC_MODE_OFF;
    reset_pc();
    int before=sends;
    assert(liveview_remote_snapshot(-1,306)==LIVEVIEW_RAW_START_OK);
    service_preview_capture(stream,*input,corrected,NULL,0,1);
    wait_pc();release_pc(0);wait_idle();
    assert(sends==before+2 && !stream->cap_snap);
    puts("PASS: original and corrected RAW export without AGC output; late AGC export waits");
}
int main(void)
{
    VIDEO_LIVEVIEW *capture_stream = &g_liveview.stream[0];
    capture_stream->cap_lease.held=1;
    /* Idle preview must run even if the capture writer holds its lock. */
    pthread_mutex_lock(&g_snapshot_writer.lock);
    service_preview_capture(capture_stream,(HD_VIDEO_FRAME){0},NULL,NULL,0,1);
    pthread_mutex_unlock(&g_snapshot_writer.lock);
    unsigned char a[8],b[8],c[8],input[8],corrected[8],agc[8];
    memset(input,0x10,8);memset(corrected,0x20,8);memset(agc,0x30,8);
    HD_VIDEO_FRAME in={.data=input,.timestamp=123456},
        cor={.data=corrected,.timestamp=123456},mapped={.data=agc,.timestamp=123456};
    g_snapshot_writer.input_buffer=a;g_snapshot_writer.corrected_buffer=b;
    g_snapshot_writer.agc_output_buffer=c;
    g_snapshot_writer.thread_created=1;
    assert(!pthread_create(&g_snapshot_writer.thread_id,NULL,snapshot_writer_thread,NULL));
    pthread_mutex_lock(&g_snapshot_writer.lock);
    g_raw_recording.active=1;g_raw_recording.type=1;g_raw_recording.target_frames=2;
    g_raw_recording.capture_id=1;g_raw_recording.link_session=5;g_raw_recording.request_id=10;
    pthread_mutex_unlock(&g_snapshot_writer.lock);
    submit_recording(&in,&cor,&mapped);wait_pc();
    submit_recording(&in,&cor,&mapped);
    pthread_mutex_lock(&g_snapshot_writer.lock);
    assert(g_snapshot_writer.busy && !g_raw_recording.saved && g_raw_recording.skipped==1);
    pthread_mutex_unlock(&g_snapshot_writer.lock);
    release_pc(0);wait_idle();
    pthread_mutex_lock(&g_snapshot_writer.lock);assert(g_raw_recording.saved==1 && g_raw_recording.active);pthread_mutex_unlock(&g_snapshot_writer.lock);
    reset_pc();submit_recording(&in,&cor,&mapped);wait_pc();
    pthread_mutex_lock(&g_snapshot_writer.lock);raw_recording_stop_locked("user requested stop");assert(g_raw_recording.saved==1);pthread_mutex_unlock(&g_snapshot_writer.lock);
    release_pc(0);wait_idle();
    pthread_mutex_lock(&g_snapshot_writer.lock);assert(g_raw_recording.saved==2 && !g_raw_recording.active);pthread_mutex_unlock(&g_snapshot_writer.lock);
    RAW_EXPORT_STATUS after_stop = raw_export_status();
    assert(!after_stop.active && after_stop.saved == 2);
    assert(!strcmp(after_stop.reason, "user requested stop"));
    /* A rejected PC write stops recording and cannot increment its count. */
    reset_pc();pthread_mutex_lock(&g_snapshot_writer.lock);g_raw_recording.active=1;g_raw_recording.saved=0;pthread_mutex_unlock(&g_snapshot_writer.lock);
    submit_recording(&in,&cor,&mapped);wait_pc();release_pc(1);wait_idle();
    assert(!raw_recording_transfer_pending());
    RAW_EXPORT_STATUS after_error = raw_export_status();
    assert(!after_error.active && !after_error.saved && !strcmp(after_error.reason, "USB CDC write failed"));
    pthread_mutex_lock(&g_snapshot_writer.lock);
    assert(!g_raw_recording.active && !g_raw_recording.saved && !strcmp(g_raw_recording.reason,"USB CDC write failed"));
    pthread_mutex_unlock(&g_snapshot_writer.lock);
    reset_pc();release_pc(0);
    pthread_mutex_lock(&g_snapshot_writer.lock);
    g_snapshot_writer.busy=1;g_snapshot_writer.request_id=20;g_snapshot_writer.capture_id=2;
    g_snapshot_writer.link_session=5;g_snapshot_writer.stage_mask=7U;
    pthread_mutex_unlock(&g_snapshot_writer.lock);
    assert(!queue_pipeline_snapshot(&g_liveview.stream[0],&in,&cor,&mapped,0));wait_idle();
    pthread_mutex_lock(&pc_lock);assert(sends==6);pthread_mutex_unlock(&pc_lock);
    test_bpr_recording(&in);
    test_recording_retry(&in);
    test_snapshot_retry(&in,&cor,&mapped);
    test_raw_capture_without_agc_output(&in,&cor,&mapped);
    pthread_mutex_lock(&g_snapshot_writer.lock);g_snapshot_writer.exit_requested=1;pthread_cond_broadcast(&g_snapshot_writer.cond);pthread_mutex_unlock(&g_snapshot_writer.lock);
    pthread_join(g_snapshot_writer.thread_id,NULL);
    /* Stop while armed, then restart: no old request may survive or use freed
       RAW buffers. Exercise the real writer allocation/start/stop functions. */
    g_snapshot_writer.thread_created=0;
    assert(!snapshot_writer_start());
    assert(liveview_remote_snapshot(-1,400)==LIVEVIEW_RAW_START_OK);
    snapshot_writer_stop();
    assert(!g_snapshot_writer.busy && !g_snapshot_writer.pending && !g_snapshot_writer.input_buffer);
    assert(!snapshot_writer_start());
    assert(!g_snapshot_writer.busy && !g_snapshot_writer.pending);
    snapshot_writer_stop();
    g_liveview.stream[0].cap_snap=0;
    VIDEO_LIVEVIEW stream={0};
    g_raw_recording.job=mock_transfer_pending=1;
    raw_submit_failure=1;
    raw_pipeline_thread(&stream);
    assert(preview_only==1 && calibrated==1 && resumed==1);
    assert(drain_calls==1 && !rawall_pending && !fault_stops);
    assert(sleep_calls==2); /* One calibration delay and one failed submission. */
    /* An unconfirmed RAWALL input must prevent shutter changes and remain
       pending until the backend is stopped; preview/recording cannot resume. */
    stream=(VIDEO_LIVEVIEW){0};
    preview_only=calibrated=resumed=drain_calls=0;
    rawall_pending=drain_failure=1;
    raw_pipeline_thread(&stream);
    assert(drain_calls==1 && fault_stops==1 && rawall_pending);
    assert(!calibrated && !resumed && !preview_only && !g_shutter_calibrating);
    drain_failure = 0;
    /* Both explicit operations, a rejected request, and a forced refresh
       share the same recording and ISP barriers as periodic FFC. */
    for (int scenario = 0; scenario < 5; ++scenario) {
        stream = (VIDEO_LIVEVIEW){0};
        expected_request = request_kind = scenario < 3 ? (scenario == 1 ? 2 : 1) : 0;
        forced_refresh = scenario >= 3;
        fail_cycle = scenario == 2 || scenario == 4;
        preview_only = calibrated = resumed = drain_calls = finished_tests = fault_stops = 0;
        g_raw_recording.job = mock_transfer_pending = rawall_pending = 1;
        clock_ms = 0; /* No periodic calibration is due. */
        raw_pipeline_thread(&stream);
        assert(preview_only == 1 && calibrated == 1 && drain_calls == 1);
        assert(!g_shutter_calibrating && !request_kind);
        assert(finished_tests == !!expected_request);
        assert(fault_stops == (scenario == 4) && resumed == (scenario != 4));
    }
    puts("PASS: manual FFC, shading and forced refresh share drain gates and preserve failure handling");
    /* No transfer, periodic FFC or refresh is due. Only startup FFC can gate this frame. */
    stream = (VIDEO_LIVEVIEW){0};
    g_raw_recording.job = mock_transfer_pending = forced_refresh = fail_cycle = 0;
    preview_only = calibrated = resumed = drain_calls = fault_stops = 0;
    clock_ms = skipped = 0;
    g_startup_skip_frames = 30;
    rawall_pending = startup_ffc = 1;
    raw_pipeline_thread(&stream);
    assert(skipped == 30 && calibrated == 1 && resumed == 1 && !fault_stops);
    puts("PASS: skipped startup frames and completed startup FFC before first live frame");
    stream=(VIDEO_LIVEVIEW){.startup_ffc_done=1,.startup_tdc_next_ms=60000};
    output_waits=resumed=skipped=tdc_inits=drain_calls=0;
    raw_pipeline_thread(&stream);
    assert(!skipped && !tdc_inits && !drain_calls && calibrated==1 && resumed==1 && output_waits==1);
    puts("PASS: early FFC keeps the TDC bank and does not repeat skip or close the shutter again");
    fail_cycle=1;
    for (cancel_calibration=0; cancel_calibration<=1; ++cancel_calibration) {
        stream=(VIDEO_LIVEVIEW){0};
        skipped=calibrated=resumed=drain_calls=fault_stops=0;
        rawall_pending=1;
        raw_pipeline_thread(&stream);
        assert(skipped==30 && calibrated==1 && !resumed && !output_waits);
        assert(fault_stops==!cancel_calibration);
    }
    cancel_calibration=fail_cycle=0;
    puts("PASS: startup FFC failure stops RAW; cancelled FFC does not request a second Stop");
    stream = (VIDEO_LIVEVIEW){0};
    startup_ffc = calibrated = resumed = skipped = drain_calls = 0;
    abort_outputs = 1;
    raw_pipeline_thread(&stream);
    assert(skipped==30 && output_waits==1 && !calibrated && !resumed && !drain_calls);
    puts("PASS: no first frame on display startup failure with startup FFC off");
    test_capture_start_checks();
    puts("PASS: real RAW writer thread holds copied buffers, skips while busy, and counts only PC-confirmed files");
    puts("PASS: Stop finishes the in-flight file; PC failure stops without counting; all three snapshot stages transmit");
    puts("PASS: due FFC waits for the current file, leaves preview running, then resumes recording");
    puts("PASS: only the failed RAW submission backs off; the successful frame has no fixed delay");
    puts("PASS: FFC drains RAWALL before shutter/calibration; failed drain retains input and prevents calibration");
}
'''


def section(source, start, end):
    a = source.index(start)
    return source[a:source.index(end, a)]


def main():
    import firmware as fw
    compiler = shutil.which(os.environ.get("CC", "gcc"))
    assert compiler
    source = fw.pipeline("Processing/raw_pipeline.c")
    writer = fw.writer_state()
    writer += "static SNAPSHOT_WRITER g_snapshot_writer={.lock=PTHREAD_MUTEX_INITIALIZER,.cond=PTHREAD_COND_INITIALIZER};\n"
    writer += "static LIVEVIEW_FFC_RAW_CAPTURE *g_ffc_raw_owner;\n"
    snap = fw.pipeline("Export/snapshot.c")
    rec = fw.pipeline("Export/recording.c")
    tx = fw.pipeline("Export/raw_transfer.c")
    selected = (fw.declarations(fw.pipeline("Export/export_status.h"), "RAW_EXPORT_STATUS") +
                fw.definitions(tx, "raw_stage_name", "raw_export_status") +
                fw.definitions(snap, "snapshot_write_job") +
                fw.definitions(rec, "raw_recording_stop_locked", "raw_recording_stop", "raw_recording_finish_bpr_locked",
                               "raw_recording_transfer_pending", "raw_recording_reserve",
                               "raw_recording_cancel_reservation", "raw_recording_queue", "record_event_json",
                               "raw_recording_transfer_error", "raw_recording_send") +
                fw.definitions(tx, "snapshot_writer_thread", "snapshot_writer_free_buffers",
                               "snapshot_writer_start", "snapshot_writer_stop") +
                fw.definitions(snap, "snapshot_writer_cancel_request", "queue_pipeline_snapshot") +
                fw.declarations(source, "VCAP_RATE_LIMIT") + fw.definitions(source, "liveview_vcap_rate_init"))
    worker = fw.definitions(source, "raw_pipeline_thread")
    capture_gate = section(source, "/* A request arriving after the source return",
                           "/* A processed frame no longer depends")
    selected += (
        "static void service_preview_capture(VIDEO_LIVEVIEW *p_stream0, HD_VIDEO_FRAME vcap_video_frame,\n"
        "    HD_VIDEO_FRAME *snapshot_final_frame, HD_VIDEO_FRAME *snapshot_agc_output_frame,\n"
        "    int agc_enabled, int record_frame)\n{\n"
        "    const int bpr_bypassed = g_raw_recording.bpr_capture, repair_original = 0;\n"
        "    unsigned record_stages = record_frame ? raw_recording_reserve(bpr_bypassed) : 0;\n"
        + capture_gate + "\n}\n"
    )
    start_checks = (fw.definitions(tx, "raw_capture_start_check_locked", "raw_export_claim_ffc", "raw_export_release_ffc") +
                    fw.definitions(snap, "liveview_remote_snapshot") +
                    fw.definitions(rec, "liveview_record_start", "liveview_remote_record_start",
                                   "liveview_remote_bpr_record_start", "liveview_remote_bpr_cancel",
                                   "liveview_remote_record_stop"))
    env = dict(os.environ)
    env["PATH"] = str(Path(compiler).parent) + os.pathsep + env.get("PATH", "")
    with tempfile.TemporaryDirectory(prefix="vcom_capture_") as name:
        tmp = Path(name)
        unit, exe = tmp / "capture.c", tmp / "capture.exe"
        unit.write_text(PREFIX + writer + selected + SCHEDULER + worker + start_checks + MAIN, encoding="utf-8")
        subprocess.run([compiler, "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror", "-I", str(ROOT), str(unit), "-pthread", "-o", str(exe)], env=env, check=True)
        subprocess.run([str(exe)], env=env, check=True, timeout=10)


if __name__ == "__main__":
    main()
