"""Real UVC send/thread/Stop/Close error paths with host USB/encoder/CDC mocks."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
HDAL = r'''
#ifndef TEST_HDAL
#define TEST_HDAL
#include <stdint.h>
typedef uint32_t UINT32;
typedef uint64_t UINT64;
typedef int HD_RESULT;
typedef int HD_PATH_ID;
typedef struct { UINT64 timestamp; } HD_VIDEO_FRAME;
typedef struct { unsigned pack_num; UINT64 timestamp;
    struct { uintptr_t phy_addr; UINT32 size; } video_pack[4]; } HD_VIDEOENC_BS;
typedef struct { struct { uintptr_t phy_addr; UINT32 buf_size; } buf_info; } HD_VIDEOENC_BUFINFO;
#define HD_OK 0
#define HD_ERR_NG (-1)
#define HD_ERR_UNDERRUN (-2)
#define HD_ERR_TIMEDOUT (-3)
#define HD_VIDEOENC_PARAM_BUFINFO 1
#define HD_COMMON_MEM_MEM_TYPE_CACHE 1
#endif
'''
PREFIX = r'''
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <errno.h>
#include "Pipeline/Output/UVC/uvc_output.h"
#define E_OK 0
typedef int ER;
#define HD_COMMON_MEM_DMA_FROM_DEVICE 1
#define HD_COMMON_MEM_DMA_TO_DEVICE 2
#define UVAC_STRM_VID 0
#define UVAC_VIDEO_FRM_NORMAL 0
#define UVC_FRAME_TIMEOUT_MS 100
#define UVC_JPEG_COMPLETION_TIMEOUT_MS 500U
typedef struct {
    unsigned path; uintptr_t addr, va; UINT32 size;
    unsigned frame_type; UINT64 timestamp;
} UVAC_STRM_FRM;
static UVC_OUTPUT *g_uvc_output;
static pthread_mutex_t g_uvc_transfer_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_uvc_transfer_cond = PTHREAD_COND_INITIALIZER;
static pthread_cond_t g_uvc_jpeg_cond = PTHREAD_COND_INITIALIZER;
static pthread_mutex_t mock_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t mock_cond = PTHREAD_COND_INITIALIZER;
static unsigned char encoded[64], transfer[UVC_TRANSFER_BUFFER_COUNT][64];
static int wait_fail, release_fail, get_fail, map_fail, unmap_fail, enc_close_fail, free_fail;
static int cdc_stop_fail, thread_create_fail, thread_create_calls;
static int enc_stop_fail, cache_fail;
static unsigned encoder_stops, map_calls, unmap_calls;
static unsigned cdc_stopped, cdc_freed, usb_closed, release_calls, free_calls;
static unsigned supplied, pulled, released, usb_started, usb_completed, usb_permits, usb_timeouts;
static UINT64 usb_timestamps[4];
static UVAC_STRM_FRM active_usb;
static int record_copy_sync;
static unsigned copy_sync_calls, copy_sync_sizes[4];
static void *copy_sync_addresses[4];

static void wait_for(const unsigned *value, unsigned target)
{
    struct timespec deadline;
    assert(clock_gettime(CLOCK_REALTIME, &deadline)==0);
    deadline.tv_sec += 3;
    pthread_mutex_lock(&mock_lock);
    while (*value < target)
        assert(pthread_cond_timedwait(&mock_cond,&mock_lock,&deadline)==0);
    pthread_mutex_unlock(&mock_lock);
}
static void fresh(UVC_OUTPUT *o)
{
    memset(o,0,sizeof(*o)); memset(transfer,0,sizeof(transfer));
    o->enc_path=1; o->uvac_opened=o->cdc_prepared=1;
    o->frame_size=64; o->uvac_pa=o->uvac_va=123;
    for (unsigned i=0;i<UVC_TRANSFER_BUFFER_COUNT;++i)
        o->transfer[i].pa=o->transfer[i].va=(uintptr_t)transfer[i];
    o->host_streaming=1; o->host_session=1;
    g_uvc_output=o;
    wait_fail=release_fail=get_fail=map_fail=unmap_fail=enc_close_fail=free_fail=0;
    cdc_stop_fail=thread_create_fail=thread_create_calls=0;
    enc_stop_fail=cache_fail=0; encoder_stops=map_calls=unmap_calls=0;
    cdc_stopped=cdc_freed=usb_closed=release_calls=free_calls=0;
    supplied=pulled=released=usb_started=usb_completed=usb_permits=usb_timeouts=0;
}
static void supply(unsigned count)
{
    pthread_mutex_lock(&mock_lock);
    supplied += count;
    pthread_mutex_unlock(&mock_lock);
}
static void permit_usb(unsigned count)
{
    pthread_mutex_lock(&mock_lock);
    usb_permits += count;
    pthread_cond_broadcast(&mock_cond);
    pthread_mutex_unlock(&mock_lock);
}
static HD_RESULT hd_common_mem_cache_sync(void *p, unsigned n, int direction)
{
    assert(p && n);
    if (cache_fail) { --cache_fail; return -11; }
    if (record_copy_sync) {
        assert(direction == HD_COMMON_MEM_DMA_FROM_DEVICE && copy_sync_calls < 4);
        copy_sync_addresses[copy_sync_calls] = p;
        copy_sync_sizes[copy_sync_calls++] = n;
        return HD_OK;
    }
    if (direction==HD_COMMON_MEM_DMA_TO_DEVICE) {
        assert(n==16 && (p==transfer[0] || p==transfer[1]));
    } else {
        assert(direction==HD_COMMON_MEM_DMA_FROM_DEVICE && n==8);
        assert(p==encoded || p==encoded+24);
    }
    return HD_OK;
}
static void expect_copy(const UVAC_STRM_FRM *f)
{
    assert(f->addr==f->va && (f->va==(uintptr_t)transfer[0] || f->va==(uintptr_t)transfer[1]));
    assert(f->size==16 && f->timestamp%33000==0);
    const unsigned char *p=(const unsigned char *)f->va;
    for (unsigned i=0;i<16;++i)
        assert(p[i]==f->timestamp/33000+(i>=8 ? 100U : 0U));
}
static void UVAC_SetEachStrmInfo(UVAC_STRM_FRM *f)
{
    pthread_mutex_lock(&mock_lock);
    assert(released>=f->timestamp/33000);
    assert(usb_started==usb_completed);
    expect_copy(f);
    active_usb=*f;
    assert(usb_started<4);
    usb_timestamps[usb_started++]=f->timestamp;
    pthread_cond_broadcast(&mock_cond);
    pthread_mutex_unlock(&mock_lock);
}
static int UVAC_WaitStrmDone(int stream)
{
    assert(stream==UVAC_STRM_VID);
    struct timespec deadline;
    assert(clock_gettime(CLOCK_REALTIME,&deadline)==0);
    deadline.tv_sec+=3;
    pthread_mutex_lock(&mock_lock);
    while (usb_completed>=usb_permits && !wait_fail)
        assert(pthread_cond_timedwait(&mock_cond,&mock_lock,&deadline)==0);
    expect_copy(&active_usb); /* Held slot survives a concurrent encoder copy. */
    int ret=wait_fail ? -85 : E_OK; /* NT533 E_TMOUT */
    if (ret) ++usb_timeouts;
    if (!ret) ++usb_completed;
    pthread_cond_broadcast(&mock_cond);
    pthread_mutex_unlock(&mock_lock);
    return ret;
}
static int hd_videoenc_get(int path, int key, HD_VIDEOENC_BUFINFO *b)
{
    assert(path && key==HD_VIDEOENC_PARAM_BUFINFO && g_uvc_output->encoder_started);
    if (get_fail) return -13;
    b->buf_info.phy_addr=(uintptr_t)encoded;
    b->buf_info.buf_size=sizeof(encoded);
    return HD_OK;
}
static void *hd_common_mem_mmap(int type, uintptr_t pa, unsigned size)
{
    assert(type && pa==(uintptr_t)encoded && size==sizeof(encoded));
    ++map_calls;
    if (map_fail==2) return (void *)(uintptr_t)-1;
    return map_fail ? NULL : (void *)pa;
}
static int hd_common_mem_munmap(void *p, unsigned size)
{
    assert(p==encoded && size==sizeof(encoded));
    ++unmap_calls;
    if (unmap_fail) { --unmap_fail; return -5; } return HD_OK;
}
static int hd_videoenc_pull_out_buf(int path, HD_VIDEOENC_BS *b, int timeout)
{
    assert(path && timeout==UVC_FRAME_TIMEOUT_MS);
    pthread_mutex_lock(&mock_lock);
    if (pulled==supplied) {
        pthread_mutex_unlock(&mock_lock);
        const struct timespec delay={0,1000000};
        nanosleep(&delay,NULL);
        return HD_ERR_UNDERRUN;
    }
    ++pulled;
    b->timestamp=33000ULL*pulled;
    memset(encoded,pulled,8); memset(encoded+24,pulled+100,8);
    b->pack_num=2;
    b->video_pack[0].phy_addr=(uintptr_t)encoded; b->video_pack[0].size=8;
    b->video_pack[1].phy_addr=(uintptr_t)(encoded+24); b->video_pack[1].size=8;
    pthread_mutex_unlock(&mock_lock);
#ifndef TEST_JPEG_PUSH
    /* This fixture drives the output workers directly. Simulate the pending
     * input for each encoded result. test_uvc_jpeg_completion uses real pushes. */
    pthread_mutex_lock(&g_uvc_transfer_lock);
    g_uvc_output->jpeg_state=UVC_JPEG_WAITING;
    g_uvc_output->jpeg_timestamp=b->timestamp;
    g_uvc_output->jpeg_host_session=g_uvc_output->host_streaming ? g_uvc_output->host_session : 0;
    pthread_mutex_unlock(&g_uvc_transfer_lock);
#endif
    return HD_OK;
}
static int hd_videoenc_release_out_buf(int path, HD_VIDEOENC_BS *b)
{
    assert(path);
    pthread_mutex_lock(&mock_lock);
    ++release_calls;
    assert(b->timestamp==33000ULL*pulled);
    if (release_fail) {
        --release_fail;
        b->timestamp=0;
        pthread_mutex_unlock(&mock_lock);
        return -7;
    }
    ++released;
    memset(encoded,0xdd,sizeof(encoded)); /* Encoder storage is recycled immediately. */
    pthread_cond_broadcast(&mock_cond);
    pthread_mutex_unlock(&mock_lock);
    return HD_OK;
}
static void virtual_com_link_down(void) {}
static int cdc_stop(void)
{
    if (cdc_stop_fail) { --cdc_stop_fail; return -1; }
    ++cdc_stopped; return 0;
}
static int cdc_release(void) { assert(cdc_stopped && usb_closed); ++cdc_freed; return 0; }
static void UVAC_Close(void) { assert(cdc_stopped); ++usb_closed; }
static int hd_videoenc_start(int path) { assert(path); return HD_OK; }
static int hd_videoenc_stop(int path) {
    assert(path);
    if (enc_stop_fail) { --enc_stop_fail; return -12; }
    ++encoder_stops; return HD_OK;
}
#ifndef TEST_JPEG_PUSH
static int hd_videoenc_push_in_buf(int path, HD_VIDEO_FRAME *frame, void *out, int wait)
{ (void)path; (void)frame; (void)out; (void)wait; return HD_OK; }
#endif
static int hd_videoenc_close(int path)
{ assert(path); if (enc_close_fail) { --enc_close_fail; return -4; } return HD_OK; }
static int hd_common_mem_free(uintptr_t pa, void *va)
{
    assert(pa && va && usb_closed && cdc_freed); ++free_calls;
    if (free_fail) { --free_fail; return -6; } return HD_OK;
}
static int create_worker(pthread_t *id, const pthread_attr_t *attr,
    void *(*fn)(void *), void *arg)
{
    if (++thread_create_calls==thread_create_fail) return -10;
    return pthread_create(id,attr,fn,arg);
}
#define pthread_create create_worker
'''
MAIN = r'''
static void wait_stop_requested(UVC_OUTPUT *o)
{
    const struct timespec delay={0,1000000};
    for (unsigned i=0;i<3000 && !__atomic_load_n(&o->exit_requested,__ATOMIC_RELAXED);++i)
        nanosleep(&delay,NULL);
    assert(__atomic_load_n(&o->exit_requested,__ATOMIC_RELAXED));
}

static void wait_queue(UVC_OUTPUT *o, unsigned count)
{
    const struct timespec delay={0,1000000};
    for (unsigned i=0;i<3000;++i) {
        pthread_mutex_lock(&g_uvc_transfer_lock);
        int ready=o->transfer_count==count;
        pthread_mutex_unlock(&g_uvc_transfer_lock);
        if (ready) return;
        nanosleep(&delay,NULL);
    }
    assert(0 && "transfer queue did not reach expected depth");
}

static void test_jpeg_copy_runs(void)
{
    HD_VIDEOENC_BUFINFO buffer = {.buf_info = {(uintptr_t)encoded, sizeof(encoded)}};
    UVC_TRANSFER_BUFFER slot = {.va = (uintptr_t)transfer[0]};
    HD_VIDEOENC_BS bs = {.pack_num = 4, .timestamp = 123, .video_pack = {
        {(uintptr_t)encoded + 48, 8}, {(uintptr_t)encoded + 64, 0},
        {(uintptr_t)encoded + 56, 8}, {(uintptr_t)encoded, 8}
    }};
    for (unsigned i = 0; i < sizeof(encoded); ++i) encoded[i] = (unsigned char)i;
    record_copy_sync = 1;
    assert(uvc_copy_mjpeg(&slot, 24, &buffer, (uintptr_t)encoded, &bs) == HD_OK);
    assert(copy_sync_calls == 2 && copy_sync_addresses[0] == encoded + 48 && copy_sync_sizes[0] == 16);
    assert(copy_sync_addresses[1] == encoded && copy_sync_sizes[1] == 8);
    assert(slot.size == 24 && slot.timestamp == 123);
    assert(!memcmp(transfer[0], encoded + 48, 16) && !memcmp(transfer[0] + 16, encoded, 8));

    copy_sync_calls = 0;
    bs.pack_num = 3;
    bs.video_pack[0].phy_addr = (uintptr_t)encoded;
    bs.video_pack[1].phy_addr = (uintptr_t)encoded + 16;
    bs.video_pack[1].size = 8;
    bs.video_pack[2].phy_addr = (uintptr_t)encoded + 24;
    assert(uvc_copy_mjpeg(&slot, 24, &buffer, (uintptr_t)encoded, &bs) == HD_OK);
    assert(copy_sync_calls == 2 && copy_sync_addresses[0] == encoded && copy_sync_sizes[0] == 8);
    assert(copy_sync_addresses[1] == encoded + 16 && copy_sync_sizes[1] == 16);
    assert(!memcmp(transfer[0], encoded, 8) && !memcmp(transfer[0] + 8, encoded + 16, 16));

    bs.timestamp = 456;
    copy_sync_calls = 0;
    cache_fail = 1;
    assert(uvc_copy_mjpeg(&slot, 24, &buffer, (uintptr_t)encoded, &bs) == -11);
    assert(!copy_sync_calls && slot.size == 24 && slot.timestamp == 123);
    assert(uvc_copy_mjpeg(&slot, 23, &buffer, (uintptr_t)encoded, &bs) == HD_ERR_NG);
    bs.video_pack[2].phy_addr = (uintptr_t)encoded + 65;
    bs.video_pack[2].size = 0;
    assert(uvc_copy_mjpeg(&slot, 24, &buffer, (uintptr_t)encoded, &bs) == HD_ERR_NG);
    assert(slot.size == 24 && slot.timestamp == 123);
    record_copy_sync = 0;
    puts("PASS: contiguous JPEG packs use one cache sync per run; gaps and ring wrap preserve stream bytes");
}

int main(void)
{
    test_jpeg_copy_runs();
    UVC_OUTPUT o;
    fresh(&o);
    assert(uvc_output_start(&o)==HD_OK);
    supply(1);
    wait_for(&usb_started,1);
    supply(2);
    wait_for(&released,3); /* Encoder releases frame 2 and drops 3 while USB holds frame 1. */
    permit_usb(2);
    wait_for(&usb_completed,2);
    assert(uvc_output_stop(&o)==HD_OK && usb_started==2);
    assert(usb_timestamps[0]==33000 && usb_timestamps[1]==66000);
    assert(uvc_output_close(&o)==HD_OK && free_calls==3 && !o.transfer[0].va);
    puts("PASS: real encoder/USB workers overlap with two independent slots; full queue drops preview without blocking encoder");

    fresh(&o); assert(uvc_output_start(&o)==HD_OK);
    supply(1); wait_for(&usb_started,1);
    supply(1);
    /* Wait for old-session frame 2 to be enqueued behind frame 1. */
    wait_queue(&o,2);
    pthread_mutex_lock(&g_uvc_transfer_lock);
    ++o.host_session;
    pthread_mutex_unlock(&g_uvc_transfer_lock);
    permit_usb(1); wait_queue(&o,0);
    supply(1); permit_usb(1); wait_for(&usb_completed,2);
    assert(uvc_output_stop(&o)==HD_OK && usb_started==2);
    assert(usb_timestamps[1]==99000);
    assert(uvc_output_close(&o)==HD_OK);

    fresh(&o); o.host_streaming=0;
    assert(uvc_output_start(&o)==HD_OK);
    supply(1); wait_for(&released,1);
    assert(uvc_output_close(&o)==HD_OK && !usb_started);
    puts("PASS: a queued frame from the prior host session is discarded; with no host the encoder still drains");

    fresh(&o); wait_fail=1; cdc_stop_fail=1;
    assert(uvc_output_start(&o)==HD_OK); supply(1); wait_for(&usb_timeouts,2);
    UINT32 session=123;
    assert(uvc_output_host_session(&o,&session)==HD_OK && !session && uvc_output_is_idle(&o));
    assert(!o.exit_requested && o.uvac_frame_pending && o.transfer_count==1 && usb_started==1);
    assert(uvc_output_close(&o)!=HD_OK && !usb_closed && !free_calls);
    assert(o.uvac_frame_pending && o.transfer[0].va && o.transfer[1].va);
    assert(uvc_output_close(&o)==HD_OK && usb_closed==1 && cdc_freed==1 && free_calls==3);

    fresh(&o); release_fail=2;
    assert(uvc_output_start(&o)==HD_OK); supply(1); wait_stop_requested(&o);
    assert(uvc_output_close(&o)==-7 && o.bitstream_held && !free_calls && !usb_started);
    assert(o.held_bitstream.timestamp==33000); /* Retry uses the original descriptor. */
    assert(uvc_output_close(&o)==HD_OK && release_calls==3 && free_calls==3);

    fresh(&o); unmap_fail=1;
    assert(uvc_output_start(&o)==HD_OK); supply(1); wait_for(&usb_started,1); permit_usb(1);
    assert(uvc_output_close(&o)==-5 && o.encoder_va && !free_calls);
    assert(uvc_output_close(&o)==HD_OK && free_calls==3);

    fresh(&o); enc_close_fail=1;
    assert(uvc_output_close(&o)==-4 && o.enc_path && o.transfer[0].va && !free_calls);
    assert(uvc_output_close(&o)==HD_OK && free_calls==3);
    fresh(&o); free_fail=1;
    assert(uvc_output_close(&o)==-6 && o.transfer[0].va && !o.enc_path);
    assert(uvc_output_close(&o)==HD_OK && free_calls==4);

    fresh(&o); get_fail=1;
    assert(uvc_output_start(&o)==-13 && !map_calls && !thread_create_calls);
    assert(!o.encoder_started && encoder_stops==1 && !unmap_calls);
    assert(uvc_output_close(&o)==HD_OK && free_calls==3);
    for (int failure=1; failure<=2; ++failure) {
        fresh(&o); map_fail=failure;
        assert(uvc_output_start(&o)==HD_ERR_NG && map_calls==1 && !thread_create_calls);
        assert(!o.encoder_va && !unmap_calls && !o.encoder_started && encoder_stops==1);
        assert(uvc_output_close(&o)==HD_OK && free_calls==3);
    }
    fresh(&o); map_fail=1; enc_stop_fail=1;
    assert(uvc_output_start(&o)==HD_ERR_NG && o.encoder_started && !free_calls);
    assert(uvc_output_start(&o)==HD_ERR_NG && map_calls==1);
    assert(uvc_output_stop(&o)==HD_OK && encoder_stops==1);
    map_fail=0;
    assert(uvc_output_start(&o)==HD_OK && map_calls==2);
    assert(uvc_output_close(&o)==HD_OK && encoder_stops==2 && unmap_calls==1);
    puts("PASS: JPEG get/map failures reject Start before workers and allow cleanup retry");

    for (int failure=1; failure<=2; ++failure) {
        fresh(&o); thread_create_fail=failure;
        assert(uvc_output_start(&o)!=HD_OK && map_calls==1 && unmap_calls==1);
        assert(!o.usb_thread_started && !o.encoder_thread_started && !o.encoder_started && !free_calls);
        assert(uvc_output_close(&o)==HD_OK && free_calls==3 && unmap_calls==1);
    }
    fresh(&o); thread_create_fail=2; unmap_fail=1;
    assert(uvc_output_start(&o)==HD_ERR_NG && o.encoder_va && o.encoder_started && !free_calls);
    assert(uvc_output_close(&o)==HD_OK && unmap_calls==2 && encoder_stops==1 && free_calls==3);
    puts("PASS: USB timeout, CDC stop, encoder release/unmap, close/free and partial worker start can be cleaned up safely");
}
'''

def main():
    cc = shutil.which(os.environ.get("CC", "gcc"))
    assert cc
    env = dict(os.environ)
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env.get("PATH", "")
    source = (ROOT / "Pipeline/Output/UVC/uvc_output.c").read_text(encoding="utf-8")
    a = source.index('static HD_RESULT uvc_copy_jpeg_run')
    b = source.index('HD_RESULT uvc_output_open(', a)
    session = source[source.index('static void uvc_advance_session_locked'):source.index('static UINT32 uvc_start_video_cb')]
    selected = session + source[a:b] + source[source.index('HD_RESULT uvc_output_start'):]
    with tempfile.TemporaryDirectory(prefix="uvc_cleanup_") as name:
        tmp = Path(name)
        (tmp / "hdal.h").write_text(HDAL, encoding="utf-8")
        unit = tmp / "uvc.c"
        unit.write_text(PREFIX + selected + MAIN, encoding="utf-8")
        exe = tmp / "uvc.exe"
        subprocess.run([cc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-I", str(tmp),
                        "-I", str(ROOT), str(unit), "-pthread", "-o", str(exe)], env=env, check=True)
        subprocess.run([str(exe)], env=env, check=True, timeout=15)


if __name__ == "__main__":
    main()
