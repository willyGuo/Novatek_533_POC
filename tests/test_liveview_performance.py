"""Exercise the firmware timing accumulators and actual Virtual COM JSON formatter."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
PREFIX = r'''
#include <assert.h>
#include <pthread.h>
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include "Pipeline/liveview_performance.h"
#include "Pipeline/UVC/uvc_output.h"
static LIVEVIEW_PERFORMANCE g_performance;
static pthread_mutex_t g_raw_input_lock = PTHREAD_MUTEX_INITIALIZER;
static struct { int running; struct { UVC_OUTPUT uvc_output; } stream[1]; } g_liveview;
static int locked;
static void liveview_control_lock(void) { assert(!locked); locked=1; }
static void liveview_control_unlock(void) { assert(locked); locked=0; }
void uvc_output_get_stats(UVC_OUTPUT *out, UVC_OUTPUT_STATS *stats)
{
    assert(locked && out == &g_liveview.stream[0].uvc_output);
    assert(pthread_mutex_trylock(&g_raw_input_lock)==0);
    pthread_mutex_unlock(&g_raw_input_lock);
    *stats = out->stats;
}
static const unsigned g_fps=60;
static unsigned liveview_get_runtime_skip_frames(void) { return 0; }
static int agc_mode_get(void) { return 1; }
static const char *agc_mode_name(int mode) { assert(mode==1); return "Weighted Mapping AGC"; }
#define liveview_now_us() UINT64_C(90000321000)
'''
CASES = r'''
int main(void)
{
    char buf[4096];
    assert(liveview_format_performance(NULL, 1)<0 && liveview_format_performance(buf, 0)<0);
    assert(liveview_format_performance(buf, sizeof buf)==0);
    puts(buf);
    g_liveview.running=1;
    g_performance.started_us=UINT64_C(90000000000);
    LIVEVIEW_RAW_STATS *r=&g_performance.raw;
    uint64_t stamps[]={1000,17667,51000,0,99999,123,16790};
    for (unsigned i=0;i<sizeof(stamps)/sizeof(stamps[0]);i++)
        liveview_count_capture(r,stamps[i],60);
    assert(r->captured==7 && r->capture_gaps==1);
    liveview_measure(&r->agc,0,1000);
    liveview_measure(&r->agc,1200,1000);
    liveview_measure(&r->agc,1000,2000);
    liveview_measure(&r->agc,2000,2456);
    liveview_measure(&r->correction,120,2900);
    liveview_measure(&g_performance.isp,3000,5000);
    r->combined_reused=4;
    r->lut_borrowed=2;
    r->submitted=6;
    g_performance.processed=5;
    g_liveview.stream[0].uvc_output.stats=(UVC_OUTPUT_STATS){
        .jpeg_submitted=5,.jpeg_completed=5,.jpeg_us=3000,.jpeg_max_us=1500,
        .jpeg_bytes=UINT64_C(9000000000),.jpeg_max_bytes=170000,.queue_full=1,
        .usb_queued=4,.usb_done=3,.usb_us=15000,.usb_max_us=6400,.usb_errors=0
    };
    assert(liveview_format_performance(buf, 16)<0 && buf[15]==0 && !locked);
    for (int i=0;i<2;i++) {
        assert(liveview_format_performance(buf, sizeof buf)==0 && !locked);
        puts(buf);
    }
    g_liveview.running=0;
    assert(liveview_format_performance(buf,sizeof buf)==0);
    puts(buf);
    return 0;
}
'''


def main():
    src = (ROOT / "Pipeline/liveview.c").read_text(encoding="utf-8")
    formatter = src[src.index("int liveview_format_performance("):src.index("int liveview_remote_status(")]
    cc = shutil.which(os.environ.get("CC", "gcc"))
    assert cc
    env = dict(os.environ)
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env.get("PATH", "")
    with tempfile.TemporaryDirectory(prefix="liveview_perf_") as name:
        tmp = Path(name)
        (tmp / "hdal.h").write_text("""
#include <stdint.h>
typedef uint64_t UINT64;
typedef uint32_t UINT32;
typedef int HD_VIDEO_FRAME, HD_VIDEOENC_BS, HD_RESULT, HD_PATH_ID;
""", encoding="utf-8")
        unit = tmp / "perf.c"
        unit.write_text(PREFIX + formatter + CASES, encoding="utf-8")
        exe = tmp / "perf.exe"
        subprocess.run([cc, "-std=gnu11", "-pthread", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-I", str(tmp), "-I", str(ROOT), str(unit), "-o", str(exe)], env=env, check=True)
        rows = subprocess.check_output([str(exe)], env=env, timeout=10, text=True).splitlines()
    stopped, live, again, final = map(json.loads, rows)
    assert stopped == final and not final["liveview"] and final["usb_done"] == final["elapsed_ms"] == 0
    assert live == again and live["ok"] and live["liveview"] and live["elapsed_ms"] == 321
    assert live["parameter"] == "performance" and live["configured_fps"] == 60
    assert live["captured"] == 7 and live["submitted"] == 6 and live["processed"] == 5
    assert live["combined_reused"] == 4 and live["lut_borrowed"] == 2
    assert live["jpeg_bytes"] == 9_000_000_000 and live["queue_full"] == 1
    times = live["timing_us"]
    assert times["agc"] == {"count": 2, "total": 1456, "max": 1000}
    assert times["correction"]["max"] == 2780 and times["isp"]["total"] == 2000
    assert times["jpeg"] == {"count": 5, "total": 3000, "max": 1500}
    assert times["usb"] == {"count": 3, "total": 15000, "max": 6400}
    print("PASS: 64-bit timing snapshots, clock gaps, read-only queries, lock ordering, stop and truncation")


if __name__ == "__main__":
    main()
