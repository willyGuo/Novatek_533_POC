"""Exercise actual UVC workers, JPEG submission and output teardown."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

import test_uvc_failure_cleanup as harness

ROOT = Path(__file__).resolve().parents[2]

EXTRA = r'''
typedef unsigned UVAC_VID_DEV_CNT;
typedef struct { UINT32 strmWidth, strmHeight, strmFps, strmCodec; } UVAC_STRM_INFO;
#define UVAC_VIDEO_FORMAT_MJPG 1
#define COMMAND_LINE_MAX 1024
static int link_up, control_calls, control_failure;
static void virtual_com_link_up(void) { ++link_up; }
static int virtual_com_receive(void *ctx, const unsigned char *data, size_t size) {
    (void)ctx; (void)data; (void)size; return 0;
}
static int cdc_start(int (*cb)(void *, const unsigned char *, size_t), void *ctx) {
    assert(link_up && cb==virtual_com_receive && !ctx);
    ++control_calls;
    return control_failure;
}
static unsigned push_calls, deadline_reads;
static int deadline_clock_offset;
static int test_clock(int source, struct timespec *time) {
    assert(source==CLOCK_REALTIME);
    ++deadline_reads;
    int ret=clock_gettime(source, time);
    if (ret==0) time->tv_sec+=deadline_clock_offset;
    return ret;
}
static int push_fail, early_output;
static void reset_submission(void) {
    push_calls=deadline_reads=0;
    push_fail=early_output=deadline_clock_offset=0;
}
static int hd_videoenc_push_in_buf(int path, HD_VIDEO_FRAME *frame, void *out, int timeout) {
    assert(frame && !out && timeout==100);
    assert(path==1);
    pthread_mutex_lock(&mock_lock);
    ++push_calls;
    pthread_cond_broadcast(&mock_cond);
    int fail=push_fail, early=early_output;
    pthread_mutex_unlock(&mock_lock);
    if (fail) return -13;
    if (early) {
        supply(1);
        /* Force completion before the SDK push mock returns. */
        struct timespec deadline;
        assert(clock_gettime(CLOCK_REALTIME,&deadline)==0);
        deadline.tv_sec+=3;
        pthread_mutex_lock(&g_uvc_transfer_lock);
        while (g_uvc_output->jpeg_state == UVC_JPEG_WAITING && !g_uvc_output->exit_requested)
            assert(pthread_cond_timedwait(&g_uvc_jpeg_cond,&g_uvc_transfer_lock,&deadline)==0);
        pthread_mutex_unlock(&g_uvc_transfer_lock);
    }
    return HD_OK;
}
'''

MAIN = r'''
typedef struct { UVC_OUTPUT *output; HD_VIDEO_FRAME frame; int result, done; } SUBMIT;
static void *submit_frame(void *arg) {
    SUBMIT *s=arg;
    UINT32 session;
    assert(uvc_output_host_session(s->output,&session)==HD_OK);
    s->result=uvc_output_push_frame(s->output,&s->frame,session);
    __atomic_store_n(&s->done,1,__ATOMIC_RELEASE);
    return NULL;
}
static pthread_t launch(SUBMIT *s, UVC_OUTPUT *o, UINT64 timestamp) {
    pthread_t worker;
    *s=(SUBMIT){.output=o,.frame={.timestamp=timestamp},.result=99};
    assert(pthread_create(&worker,NULL,submit_frame,s)==0);
    return worker;
}
static void expect_jpeg_state(UVC_OUTPUT *o, UVC_JPEG_STATE state) {
    pthread_mutex_lock(&g_uvc_transfer_lock);
    assert(o->jpeg_state==state);
    pthread_mutex_unlock(&g_uvc_transfer_lock);
}
static void setup(UVC_OUTPUT *o, int streaming) {
    fresh(o); reset_submission(); o->host_streaming=streaming;
    o->width=640; o->height=480; o->fps=30;
    assert(uvc_output_start(o)==HD_OK);
}
static void finish(UVC_OUTPUT *o) {
    assert(uvc_output_close(o)==HD_OK);
    assert(o->jpeg_state==UVC_JPEG_IDLE && !o->encoder_started);
}
static void test_early_enumeration(void) {
    UVC_OUTPUT o={0};
    UINT32 session;
    UVAC_STRM_INFO info={640,480,60,UVAC_VIDEO_FORMAT_MJPG};
    assert(uvc_output_enable_control(&o)==HD_ERR_NG && !link_up);
    fresh(&o);
    o.host_streaming=0; o.width=640; o.height=480; o.fps=60;
    assert(uvc_start_video_cb(0,&info)==E_OK && o.host_streaming);
    UINT32 early_session=o.host_session;
    assert(!control_calls && !link_up && !usb_started);
    assert(uvc_output_host_session(&o,&session)==HD_ERR_NG && !session);
    assert(uvc_output_enable_control(&o)==HD_OK && control_calls==1);
    assert(uvc_output_start(&o)==HD_OK);
    assert(uvc_output_host_session(&o,&session)==HD_OK && session==early_session && session);
    finish(&o);
    fresh(&o); control_failure=-1;
    assert(uvc_output_enable_control(&o)==HD_ERR_NG && !o.encoder_started);
    finish(&o); control_failure=0;
    puts("PASS: early UVC host negotiation survives encoder start; CDC starts separately");
}
static void test_full_queue_and_restart(void) {
    UVC_OUTPUT o;
    HD_VIDEO_FRAME frame={.timestamp=33000};
    setup(&o,1);
    assert(uvc_output_submit_frame(&o,&frame,o.host_session)==HD_OK);
    supply(1);
    assert(uvc_output_wait_frame(&o)==HD_OK);
    wait_for(&usb_started,1);
    frame.timestamp=66000;
    assert(uvc_output_submit_frame(&o,&frame,o.host_session)==HD_OK);
    supply(1);
    assert(uvc_output_wait_frame(&o)==HD_OK);
    wait_queue(&o,2);
    UINT32 session;
    assert(!uvc_output_is_idle(&o));
    assert(uvc_output_host_session(&o,&session)==HD_OK && !session);
    /* Simulate a JPEG whose display-side check preceded the second enqueue. */
    frame.timestamp=99000;
    assert(uvc_output_submit_frame(&o,&frame,o.host_session)==HD_OK);
    supply(1); /* A full USB queue must not prevent YUV release. */
    assert(uvc_output_wait_frame(&o)==HD_OK);
    assert(released==3);
    wait_queue(&o,2);
    permit_usb(1);
    wait_for(&usb_started,2);
    assert(uvc_output_host_session(&o,&session)==HD_OK && session==o.host_session);
    permit_usb(1);
    wait_queue(&o,0);
    assert(usb_started==2 && usb_completed==2);
    assert(uvc_output_start(&o)==HD_OK && map_calls==1 && !unmap_calls);
    assert(uvc_output_stop(&o)==HD_OK && uvc_output_start(&o)==HD_OK);
    assert(map_calls==2 && unmap_calls==1);
    expect_jpeg_state(&o,UVC_JPEG_IDLE);
    wait_queue(&o,0);
    finish(&o);
    assert(unmap_calls==2);
    puts("PASS: full queue releases JPEG without overwriting a USB slot, restart drains cleanly");
}
static void test_host_change(int was_streaming, int before_submit) {
    UVC_OUTPUT o;
    setup(&o,was_streaming);
    UVAC_STRM_INFO info={640,480,30,UVAC_VIDEO_FORMAT_MJPG};
    UINT32 first, current;
    assert(uvc_output_host_session(&o,&first)==HD_OK);
    assert(first==(was_streaming ? 1U : 0U));
    HD_VIDEO_FRAME frame={.timestamp=33000};
    if (!before_submit) {
        assert(uvc_output_submit_frame(&o,&frame,first)==HD_OK);
        expect_jpeg_state(&o,UVC_JPEG_WAITING);
    }
    if (was_streaming) uvc_stop_video_cb(1);
    assert(uvc_output_is_idle(&o));
    assert(uvc_output_host_session(&o,&current)==HD_OK && !current);
    assert(uvc_start_video_cb(0,&info)==E_OK);
    assert(uvc_output_host_session(&o,&current)==HD_OK && current && current!=first);
    assert(!uvc_output_is_idle(&o));
    if (before_submit) {
        /* Reopen raced VPE preparation, before JPEG submission. */
        assert(uvc_output_submit_frame(&o,&frame,first)==HD_OK);
    }
    supply(1);
    assert(uvc_output_wait_frame(&o)==HD_OK && released==1);
    assert(!o.transfer[0].size && !o.transfer[1].size); /* Stale result was never copied. */

    frame.timestamp=66000;
    assert(uvc_output_submit_frame(&o,&frame,current)==HD_OK);
    supply(1);
    assert(uvc_output_wait_frame(&o)==HD_OK && released==2);
    wait_for(&usb_started,1);
    permit_usb(1);
    wait_for(&usb_completed,1);
    finish(&o);
    assert(usb_started==1 && usb_timestamps[0]==66000);
}
static void test_host_stop_with_backlog(void) {
    UVC_OUTPUT o;
    setup(&o,1);
    UINT32 session;
    assert(uvc_output_host_session(&o,&session)==HD_OK && session);
    early_output=1;
    HD_VIDEO_FRAME frame={.timestamp=33000};
    assert(uvc_output_push_frame(&o,&frame,session)==HD_OK);
    wait_for(&usb_started,1);
    frame.timestamp=66000;
    assert(uvc_output_push_frame(&o,&frame,session)==HD_OK);
    wait_queue(&o,2);
    early_output=0;
    frame.timestamp=99000;
    assert(uvc_output_submit_frame(&o,&frame,session)==HD_OK);
    /* One USB transfer, a queued copy and an unfinished JPEG are outstanding. */
    uvc_stop_video_cb(1);
    supply(1); /* Stale host, even though the queue is full. */
    assert(uvc_output_wait_frame(&o)==HD_OK && released==3);
    permit_usb(1);
    wait_for(&usb_completed,1);
    wait_queue(&o,0);
    expect_jpeg_state(&o,UVC_JPEG_IDLE);
    assert(uvc_output_host_session(&o,&session)==HD_OK && !session);
    UVAC_STRM_INFO info={640,480,30,UVAC_VIDEO_FORMAT_MJPG};
    assert(uvc_start_video_cb(0,&info)==E_OK);
    assert(uvc_output_host_session(&o,&session)==HD_OK && session);
    early_output=1;
    frame.timestamp=132000;
    assert(uvc_output_push_frame(&o,&frame,session)==HD_OK);
    permit_usb(1);
    wait_for(&usb_completed,2);
    wait_queue(&o,0);
    finish(&o);
    assert(usb_started==2 && usb_timestamps[0]==33000 && usb_timestamps[1]==132000);
    puts("PASS: host stop drains pending JPEG, drops queued USB and resumes on a fresh session");
}

static void test_usb_stall(int reconnect) {
    UVC_OUTPUT o;
    setup(&o,1);
    UINT32 session;
    assert(uvc_output_host_session(&o,&session)==HD_OK && session);
    const UINT32 old_session=session;
    early_output=1;
    HD_VIDEO_FRAME frame={.timestamp=33000};
    assert(uvc_output_push_frame(&o,&frame,session)==HD_OK);
    wait_for(&usb_started,1);
    frame.timestamp=66000;
    assert(uvc_output_push_frame(&o,&frame,session)==HD_OK);
    wait_queue(&o,2);
    early_output=0;
    frame.timestamp=99000;
    assert(uvc_output_submit_frame(&o,&frame,session)==HD_OK);
    if (reconnect) uvc_stop_video_cb(1);
    pthread_mutex_lock(&mock_lock);
    wait_fail=1;
    pthread_cond_broadcast(&mock_cond);
    pthread_mutex_unlock(&mock_lock);
    wait_for(&usb_timeouts,2);
    if (reconnect) {
        supply(1);
        assert(uvc_output_wait_frame(&o)==HD_OK && released==3);
    }
    assert(uvc_output_is_idle(&o) && !o.exit_requested && !usb_closed);
    assert(uvc_output_host_session(&o,&session)==HD_OK && !session);
    wait_queue(&o,1);
    if (reconnect) {
        UVAC_STRM_INFO info={640,480,30,UVAC_VIDEO_FORMAT_MJPG};
        assert(uvc_start_video_cb(0,&info)==E_OK);
        /* A host callback alone cannot authorize reuse of the held slot. */
        assert(uvc_output_host_session(&o,&session)==HD_OK && !session);
    }
    pthread_mutex_lock(&mock_lock);
    assert(!usb_completed && usb_started==1);
    expect_copy(&active_usb);
    wait_fail=0;
    pthread_mutex_unlock(&mock_lock);
    permit_usb(1); /* Late completion or the SDK clearing its old queue. */
    wait_queue(&o,0);
    assert(uvc_output_host_session(&o,&session)==HD_OK && session && !uvc_output_is_idle(&o));
    assert(session!=old_session);
    if (!reconnect) {
        /* The encoder can finish after USB has recovered without a new start callback. */
        supply(1);
        assert(uvc_output_wait_frame(&o)==HD_OK && released==3);
    }
    early_output=1;
    frame.timestamp=132000;
    assert(uvc_output_push_frame(&o,&frame,session)==HD_OK);
    permit_usb(1);
    wait_for(&usb_completed,2);
    wait_queue(&o,0);
    assert(usb_started==2 && usb_timestamps[0]==33000 && usb_timestamps[1]==132000);
    assert(!usb_closed && !encoder_stops && !o.uvac_frame_pending);
    finish(&o);
}

int main(void) {
    test_early_enumeration();
    test_full_queue_and_restart();
    test_host_stop_with_backlog();
    test_usb_stall(0);
    test_usb_stall(1);
    puts("PASS: USB timeout keeps JPEG and Liveview running, holds DMA buffer and resumes only fresh frames");
    test_host_change(1,0);
    test_host_change(0,0);
    test_host_change(1,1);
    puts("PASS: opening or reopening during JPEG or VPE never forwards an old frame to the new host");
    UVC_OUTPUT o;
    SUBMIT s;
    HD_VIDEO_FRAME next={.timestamp=66000};
    pthread_t worker;
    assert(uvc_output_push_frame(NULL,&next,0)==HD_ERR_NG);
    fresh(&o);
    assert(uvc_output_push_frame(&o,NULL,0)==HD_ERR_NG);
    assert(uvc_output_push_frame(&o,&next,0)==HD_ERR_NG); /* Not started. */
    finish(&o);

    setup(&o,0);
    worker=launch(&s,&o,33000);
    wait_for(&push_calls,1);
    expect_jpeg_state(&o,UVC_JPEG_WAITING);
    assert(!__atomic_load_n(&s.done,__ATOMIC_ACQUIRE));
    assert(uvc_output_push_frame(&o,&next,0)==HD_ERR_NG);
    assert(push_calls==1 && !o.exit_requested);
    pthread_mutex_lock(&g_uvc_transfer_lock);
    pthread_cond_broadcast(&g_uvc_jpeg_cond); /* Spurious wake is not completion. */
    pthread_mutex_unlock(&g_uvc_transfer_lock);
    assert(!__atomic_load_n(&s.done,__ATOMIC_ACQUIRE));
    supply(1);
    pthread_join(worker,NULL);
    assert(s.result==HD_OK && released==1 && !usb_started);
    expect_jpeg_state(&o,UVC_JPEG_IDLE);
    finish(&o);
    puts("PASS: submission blocks for JPEG; concurrent YUV and spurious wake cannot bypass the fence; no-host output still completes");

    setup(&o,0);
    HD_VIDEO_FRAME split={.timestamp=33000};
    assert(uvc_output_wait_frame(&o)==HD_ERR_NG && !o.exit_requested);
    assert(uvc_output_submit_frame(&o,&split,0)==HD_OK && deadline_reads==1);
    expect_jpeg_state(&o,UVC_JPEG_WAITING);
    assert(uvc_output_submit_frame(&o,&next,0)==HD_ERR_NG && push_calls==1);
    supply(1);
    assert(uvc_output_wait_frame(&o)==HD_OK && deadline_reads==1);
    expect_jpeg_state(&o,UVC_JPEG_IDLE);
    finish(&o);

    setup(&o,0);
    deadline_clock_offset=-1;
    assert(uvc_output_submit_frame(&o,&split,0)==HD_OK && deadline_reads==1);
    deadline_clock_offset=0;
    assert(uvc_output_wait_frame(&o)==HD_ERR_NG && deadline_reads==1);
    assert(o.jpeg_state==UVC_JPEG_WAITING && o.exit_requested);
    finish(&o);
    puts("PASS: split submit retains YUV and starts the completion deadline once, at submission");

    setup(&o,0); early_output=1;
    for (unsigned i=1;i<=100;++i) {
        HD_VIDEO_FRAME frame={.timestamp=33000ULL*i};
        assert(uvc_output_push_frame(&o,&frame,o.host_session)==HD_OK);
        assert(o.jpeg_state==UVC_JPEG_IDLE && released==i);
    }
    assert(!o.exit_requested && released==100 && deadline_reads==0);
    finish(&o);
    puts("PASS: 100 early completions before push returns; no lost wakeup or previous-frame completion reuse");

    setup(&o,1);
    worker=launch(&s,&o,66000);
    wait_for(&push_calls,1);
    supply(1); wait_for(&released,1); /* Old JPEG timestamp 33000. */
    pthread_mutex_lock(&g_uvc_transfer_lock);
    assert(o.jpeg_state==UVC_JPEG_WAITING);
    pthread_mutex_unlock(&g_uvc_transfer_lock);
    assert(!__atomic_load_n(&s.done,__ATOMIC_ACQUIRE));
    supply(1);
    pthread_join(worker,NULL);
    assert(s.result==HD_OK && released==2);
    wait_for(&usb_started,1);
    pthread_mutex_lock(&mock_lock);
    assert(usb_timestamps[0]==66000);
    pthread_mutex_unlock(&mock_lock);
    permit_usb(1);
    wait_for(&usb_completed,1);
    wait_queue(&o,0);
    finish(&o);
    assert(usb_started==1);
    puts("PASS: stale JPEG is drained without retiring the current YUV or reaching USB");

    setup(&o,1); early_output=1;
    HD_VIDEO_FRAME frame={.timestamp=33000};
    assert(uvc_output_push_frame(&o,&frame,o.host_session)==HD_OK);
    wait_for(&usb_started,1); /* USB intentionally remains in flight. */
    frame.timestamp=66000;
    assert(uvc_output_push_frame(&o,&frame,o.host_session)==HD_OK);
    wait_queue(&o,2);
    frame.timestamp=99000;
    assert(uvc_output_push_frame(&o,&frame,o.host_session)==HD_OK);
    assert(o.jpeg_state==UVC_JPEG_IDLE && released==3 && !usb_completed);
    wait_queue(&o,2);
    permit_usb(2); wait_for(&usb_completed,2);
    wait_queue(&o,0);
    finish(&o);
    assert(usb_started==2 && usb_timestamps[0]==33000 && usb_timestamps[1]==66000);
    puts("PASS: JPEG completion never waits for USB; queue-full preview drop still completes encoding");

    setup(&o,0);
    frame.timestamp=33000;
    assert(uvc_output_push_frame(&o,&frame,o.host_session)==HD_ERR_NG);
    assert(o.jpeg_state==UVC_JPEG_WAITING && o.exit_requested && deadline_reads==1);
    UINT32 session;
    assert(!uvc_output_is_idle(&o));
    assert(uvc_output_host_session(&o,&session)==HD_ERR_NG);
    assert(uvc_output_push_frame(&o,&frame,o.host_session)==HD_ERR_NG && push_calls==1);
    enc_stop_fail=1;
    assert(uvc_output_stop(&o)==-12 && o.jpeg_state==UVC_JPEG_WAITING && o.encoder_started);
    assert(uvc_output_stop(&o)==HD_OK && o.jpeg_state==UVC_JPEG_IDLE && encoder_stops==1);
    finish(&o);
    puts("PASS: missing JPEG times out, blocks further submission and retains pending ownership until successful encoder stop");

    setup(&o,0);
    worker=launch(&s,&o,33000); wait_for(&push_calls,1);
    uvc_output_request_stop(&o);
    pthread_join(worker,NULL);
    assert(s.result==HD_ERR_NG && o.jpeg_state==UVC_JPEG_WAITING && o.exit_requested);
    finish(&o);
    puts("PASS: normal Stop wakes a pending submit without waiting for timeout or treating cancellation as completion");

    setup(&o,0); push_fail=1;
    assert(uvc_output_push_frame(&o,&frame,o.host_session)==-13 && o.jpeg_state==UVC_JPEG_IDLE && o.exit_requested);
    finish(&o);

    setup(&o,0); release_fail=2;
    worker=launch(&s,&o,33000); wait_for(&push_calls,1);
    supply(1); pthread_join(worker,NULL);
    assert(s.result==HD_ERR_NG && o.jpeg_state==UVC_JPEG_WAITING && o.bitstream_held);
    assert(uvc_output_close(&o)==-7 && o.jpeg_state==UVC_JPEG_WAITING && o.bitstream_held);
    finish(&o);

    setup(&o,1); cache_fail=1;
    worker=launch(&s,&o,33000); wait_for(&push_calls,1);
    supply(1); pthread_join(worker,NULL);
    assert(s.result==HD_ERR_NG && o.jpeg_state==UVC_JPEG_WAITING && !usb_started);
    finish(&o);
    puts("PASS: rejected push, encoder release failure and JPEG copy failure cannot report a successful completion");
}
'''


def function(source, signature):
    start = source.index(signature)
    brace = source.index("{", start)
    depth = 1
    end = brace + 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[start:end] + "\n"


def main():
    import firmware as fw
    cc = shutil.which(os.environ.get("CC", "gcc"))
    assert cc
    env = dict(os.environ)
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env.get("PATH", "")
    source = (ROOT / "Pipeline/Output/UVC/uvc_output.c").read_text(encoding="utf-8")
    start = source.index("static HD_RESULT uvc_copy_jpeg_run")
    end = source.index("HD_RESULT uvc_output_open(", start)
    selected = (function(source, "static void uvc_advance_session_locked(")
                + function(source, "static UINT32 uvc_start_video_cb(")
                + function(source, "static void uvc_stop_video_cb(")
                + source[start:end] + source[source.index("HD_RESULT uvc_output_enable_control"):])
    # Verify failure retains the actual RAWALL/VPE references, and normal Stop
    # cancels submission before joining the display worker that could be waiting.
    live = (ROOT / "Pipeline/liveview.c").read_text(encoding="utf-8")
    retire = fw.definitions(fw.pipeline("Processing/display_pipeline.c"), "liveview_retire_mirrored_jpeg")
    assert retire.index("uvc_output_wait_frame(") < retire.index("liveview_release_mirrored_frame(")
    stop = function(live, "static HD_RESULT liveview_stop_pipeline(LIVEVIEW_CONTEXT *ctx)\n{")
    assert stop.index("uvc_output_request_stop(") < stop.index("pthread_join(")
    assert stop.index("uvc_output_stop(") < stop.index("vpe_mirror_stop(")
    assert stop.index("uvc_output_stop(") < stop.index("frame_lease_release(")
    with tempfile.TemporaryDirectory(prefix="uvc_jpeg_completion_") as name:
        temp = Path(name)
        (temp / "hdal.h").write_text(harness.HDAL, encoding="utf-8")
        unit = temp / "completion.c"
        unit.write_text("#define TEST_JPEG_PUSH\n" + harness.PREFIX + EXTRA
                        + "\n#define clock_gettime test_clock\n" + selected
                        + "\n#undef clock_gettime\n"
                        + function(harness.MAIN, "static void wait_queue(") + MAIN,
                        encoding="utf-8")
        exe = temp / "completion.exe"
        subprocess.run([cc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-I", str(temp), "-I", str(ROOT), str(unit), "-pthread", "-o", str(exe)],
                       env=env, check=True)
        subprocess.run([str(exe)], env=env, check=True, timeout=30)


if __name__ == "__main__":
    main()
