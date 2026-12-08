"""Exercise actual UVC workers, blocking JPEG submission and output dispatch."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

import test_uvc_failure_cleanup as harness

ROOT = Path(__file__).resolve().parents[1]

EXTRA = r'''
static unsigned push_calls, rtsp_push_calls;
static int push_fail, early_output;
static void reset_submission(void) {
    push_calls=rtsp_push_calls=0;
    push_fail=early_output=0;
}
static int hd_videoenc_push_in_buf(int path, HD_VIDEO_FRAME *frame, void *out, int timeout) {
    assert(frame && !out && timeout==100);
    if (path==2) { ++rtsp_push_calls; return 14; }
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
        while (!g_uvc_output->jpeg_done && !g_uvc_output->exit_requested)
            assert(pthread_cond_timedwait(&g_uvc_jpeg_cond,&g_uvc_transfer_lock,&deadline)==0);
        pthread_mutex_unlock(&g_uvc_transfer_lock);
    }
    return HD_OK;
}
enum { VIDEO_OUTPUT_MODE_UVC, VIDEO_OUTPUT_MODE_RTSP };
typedef struct {
    int mode, opened;
    union { UVC_OUTPUT uvc; struct { HD_PATH_ID enc_path; } rtsp; } backend;
} VIDEO_OUTPUT;
'''

MAIN = r'''
typedef struct { UVC_OUTPUT *output; HD_VIDEO_FRAME frame; int result, done; } SUBMIT;
static void *submit_frame(void *arg) {
    SUBMIT *s=arg;
    s->result=uvc_output_push_frame(s->output,&s->frame);
    __atomic_store_n(&s->done,1,__ATOMIC_RELEASE);
    return NULL;
}
static pthread_t launch(SUBMIT *s, UVC_OUTPUT *o, UINT64 timestamp) {
    pthread_t worker;
    *s=(SUBMIT){.output=o,.frame={.timestamp=timestamp},.result=99};
    assert(pthread_create(&worker,NULL,submit_frame,s)==0);
    return worker;
}
static void pending_state(UVC_OUTPUT *o, int pending) {
    pthread_mutex_lock(&g_uvc_transfer_lock);
    assert(o->jpeg_pending==pending);
    pthread_mutex_unlock(&g_uvc_transfer_lock);
}
static void setup(UVC_OUTPUT *o, int streaming) {
    fresh(o); reset_submission(); o->host_streaming=streaming;
    assert(uvc_output_start(o)==HD_OK);
}
static void finish(UVC_OUTPUT *o) {
    assert(uvc_output_close(o)==HD_OK);
    assert(!o->jpeg_pending && !o->encoder_started);
}
int main(void) {
    UVC_OUTPUT o;
    SUBMIT s;
    HD_VIDEO_FRAME next={.timestamp=66000};
    pthread_t worker;
    assert(uvc_output_push_frame(NULL,&next)==HD_ERR_NG);
    fresh(&o);
    assert(uvc_output_push_frame(&o,NULL)==HD_ERR_NG);
    assert(uvc_output_push_frame(&o,&next)==HD_ERR_NG); /* Not started. */
    finish(&o);

    setup(&o,0);
    worker=launch(&s,&o,33000);
    wait_for(&push_calls,1);
    pending_state(&o,1);
    assert(!__atomic_load_n(&s.done,__ATOMIC_ACQUIRE));
    assert(uvc_output_push_frame(&o,&next)==HD_ERR_NG);
    assert(push_calls==1 && !o.failed);
    pthread_mutex_lock(&g_uvc_transfer_lock);
    pthread_cond_broadcast(&g_uvc_jpeg_cond); /* Spurious wake is not completion. */
    pthread_mutex_unlock(&g_uvc_transfer_lock);
    assert(!__atomic_load_n(&s.done,__ATOMIC_ACQUIRE));
    supply(1);
    pthread_join(worker,NULL);
    assert(s.result==HD_OK && o.jpeg_completed==1 && released==1 && !usb_started);
    pending_state(&o,0);
    finish(&o);
    puts("PASS: submission blocks for JPEG; concurrent YUV and spurious wake cannot bypass the fence; no-host output still completes");

    setup(&o,0); early_output=1;
    for (unsigned i=1;i<=100;++i) {
        HD_VIDEO_FRAME frame={.timestamp=33000ULL*i};
        assert(uvc_output_push_frame(&o,&frame)==HD_OK);
        assert(!o.jpeg_pending && o.jpeg_completed==i);
    }
    assert(!o.jpeg_unmatched && !o.jpeg_wait_timeouts && released==100);
    finish(&o);
    puts("PASS: 100 early completions before push returns; no lost wakeup or previous-frame completion reuse");

    setup(&o,1);
    pthread_mutex_lock(&mock_lock);
    snapshot_pending=1;
    pthread_mutex_unlock(&mock_lock);
    worker=launch(&s,&o,66000);
    wait_for(&push_calls,1);
    supply(1); wait_for(&released,1); /* Old JPEG timestamp 33000. */
    pthread_mutex_lock(&g_uvc_transfer_lock);
    assert(o.jpeg_pending && !o.jpeg_done);
    pthread_mutex_unlock(&g_uvc_transfer_lock);
    assert(!__atomic_load_n(&s.done,__ATOMIC_ACQUIRE));
    supply(1);
    pthread_join(worker,NULL);
    assert(s.result==HD_OK && o.jpeg_unmatched==1 && o.jpeg_completed==1);
    wait_for(&usb_started,1);
    pthread_mutex_lock(&mock_lock);
    assert(usb_timestamps[0]==66000);
    assert(snapshots==1 && snapshot_timestamp==66000);
    pthread_mutex_unlock(&mock_lock);
    permit_usb(1);
    wait_for(&usb_completed,1);
    finish(&o);
    assert(usb_started==1);
    puts("PASS: stale JPEG is drained without retiring the current YUV or reaching USB or snapshot");

    setup(&o,1); early_output=1;
    HD_VIDEO_FRAME frame={.timestamp=33000};
    assert(uvc_output_push_frame(&o,&frame)==HD_OK);
    wait_for(&usb_started,1); /* USB intentionally remains in flight. */
    frame.timestamp=66000;
    assert(uvc_output_push_frame(&o,&frame)==HD_OK);
    wait_queue(&o,2);
    frame.timestamp=99000;
    assert(uvc_output_push_frame(&o,&frame)==HD_OK);
    assert(o.jpeg_completed==3 && o.queue_drops==1 && !usb_completed);
    permit_usb(2); wait_for(&usb_completed,2);
    finish(&o);
    puts("PASS: JPEG completion never waits for USB; queue-full preview drop still completes encoding");

    setup(&o,0);
    frame.timestamp=33000;
    assert(uvc_output_push_frame(&o,&frame)==HD_ERR_NG);
    assert(o.jpeg_wait_timeouts==1 && o.jpeg_pending && o.failed);
    assert(uvc_output_push_frame(&o,&frame)==HD_ERR_NG && push_calls==1);
    enc_stop_fail=1;
    assert(uvc_output_stop(&o)==-12 && o.jpeg_pending && o.encoder_started);
    assert(uvc_output_stop(&o)==HD_OK && !o.jpeg_pending && encoder_stops==1);
    finish(&o);
    puts("PASS: missing JPEG times out, blocks further submission and retains pending ownership until successful encoder stop");

    setup(&o,0);
    worker=launch(&s,&o,33000); wait_for(&push_calls,1);
    uvc_output_request_stop(&o);
    pthread_join(worker,NULL);
    assert(s.result==HD_ERR_NG && o.jpeg_pending && !o.jpeg_wait_timeouts && !o.failed);
    finish(&o);
    puts("PASS: normal Stop wakes a pending submit without waiting for timeout or treating cancellation as completion");

    setup(&o,0); push_fail=1;
    assert(uvc_output_push_frame(&o,&frame)==-13 && !o.jpeg_pending && o.failed);
    finish(&o);

    setup(&o,0); release_fail=2;
    worker=launch(&s,&o,33000); wait_for(&push_calls,1);
    supply(1); pthread_join(worker,NULL);
    assert(s.result==HD_ERR_NG && o.jpeg_pending && !o.jpeg_completed && o.bitstream_held);
    assert(uvc_output_close(&o)==-7 && o.jpeg_pending && o.bitstream_held);
    finish(&o);

    setup(&o,1); cache_fail=1;
    worker=launch(&s,&o,33000); wait_for(&push_calls,1);
    supply(1); pthread_join(worker,NULL);
    assert(s.result==HD_ERR_NG && o.jpeg_pending && !o.jpeg_completed && !usb_started);
    finish(&o);
    puts("PASS: rejected push, encoder release failure and JPEG copy failure cannot report a successful completion");

    VIDEO_OUTPUT output={.mode=VIDEO_OUTPUT_MODE_RTSP,.opened=1};
    output.backend.rtsp.enc_path=2;
    assert(video_output_push_frame(&output,&frame)==14 && rtsp_push_calls==1);
    video_output_request_stop(&output); /* RTSP routing remains asynchronous. */
    output.mode=VIDEO_OUTPUT_MODE_UVC;
    setup(&output.backend.uvc,0); early_output=1;
    assert(video_output_push_frame(&output,&frame)==HD_OK);
    video_output_request_stop(&output);
    assert(output.backend.uvc.exit_requested);
    finish(&output.backend.uvc);
    puts("PASS: real VIDEO_OUTPUT dispatch uses JPEG fence for UVC and existing encoder push for RTSP");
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
    cc = shutil.which(os.environ.get("CC", "gcc"))
    assert cc
    env = dict(os.environ)
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env.get("PATH", "")
    source = (ROOT / "Pipeline/UVC/uvc_output.c").read_text(encoding="utf-8")
    start = source.index("static HD_RESULT uvc_copy_mjpeg")
    end = source.index("HD_RESULT uvc_output_request_mjpeg_snapshot", start)
    selected = source[start:end] + source[source.index("HD_RESULT uvc_output_start"):]
    dispatch = (ROOT / "Pipeline/Output/video_output.c").read_text(encoding="utf-8")
    selected += function(dispatch, "void video_output_request_stop(")
    selected += function(dispatch, "HD_RESULT video_output_push_frame(")
    # Verify failure retains the actual RAWALL/VPE references, and normal Stop
    # cancels submission before joining the display worker that could be waiting.
    live = (ROOT / "Pipeline/liveview.c").read_text(encoding="utf-8")
    display = function(live, "static void *yuv_statistics_thread(void *arg)\n{")
    failed = display[display.index("ret = video_output_push_frame("):]
    assert failed.index("break;") < failed.index("vpe_mirror_release(")
    stop = function(live, "static void liveview_stop_pipeline(LIVEVIEW_CONTEXT *ctx)\n{")
    assert stop.index("video_output_request_stop(") < stop.index("pthread_join(")
    assert stop.index("video_output_stop(") < stop.index("vpe_mirror_stop(")
    assert stop.index("video_output_stop(") < stop.index("frame_lease_release(")
    with tempfile.TemporaryDirectory(prefix="uvc_jpeg_completion_") as name:
        temp = Path(name)
        (temp / "hdal.h").write_text(harness.HDAL, encoding="utf-8")
        unit = temp / "completion.c"
        unit.write_text("#define TEST_JPEG_PUSH\n" + harness.PREFIX + EXTRA + selected
                        + function(harness.MAIN, "static void wait_queue(") + MAIN,
                        encoding="utf-8")
        exe = temp / "completion.exe"
        subprocess.run([cc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-I", str(temp), "-I", str(ROOT), str(unit), "-pthread", "-o", str(exe)],
                       env=env, check=True)
        subprocess.run([str(exe)], env=env, check=True, timeout=30)


if __name__ == "__main__":
    main()
