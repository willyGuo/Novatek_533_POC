"""Exercise the actual on-demand RAW service with padded rows and a fake capture worker."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]

CASES = r"""
#include <assert.h>
#include <pthread.h>
#include <string.h>
#include <unistd.h>
#include "Pipeline/liveview.h"
#define PIPELINE_LIVEVIEW_INTERNAL_H
#define PIPELINE_BUFFER_RAW_BUFFER_H
#define NUC_H
#define NUC_OUTPUT_FRAC_BITS 3U
#define RAW_ACTIVE_W 640
#define RAW_ACTIVE_H 480
#define HD_OK 0
typedef struct { int corrected_q3, stopped; } VIDEO_LIVEVIEW;
typedef struct { int dummy; } HD_VIDEO_FRAME;
typedef struct { const uint16_t *data; unsigned stride; } RAW_CPU_READ;
enum { RAW_CPU_READ_DMA, RAW_CPU_AFTER_BPR };
static struct { VIDEO_LIVEVIEW stream[1]; } g_liveview;
static HD_VIDEO_FRAME frame;
static uint16_t plane[480][648];
static int running=1, shutter_busy, manual, bpr, opens, closes, last_mode, fail;
static pthread_mutex_t lifecycle=PTHREAD_MUTEX_INITIALIZER;
void liveview_control_lock(void) { pthread_mutex_lock(&lifecycle); }
void liveview_control_unlock(void) { pthread_mutex_unlock(&lifecycle); }
int liveview_is_running(void) { return running; }
int liveview_is_stopping(VIDEO_LIVEVIEW *s) { return s->stopped; }
int liveview_shutter_calibrating(void) { return shutter_busy; }
int liveview_manual_calibration_busy(void) { return manual; }
int liveview_bpr_capture_active(void) { return bpr; }
static int raw_cpu_open(VIDEO_LIVEVIEW *s,const HD_VIDEO_FRAME *f,RAW_CPU_READ *r,int mode)
{
    assert(s==g_liveview.stream && f==&frame);
    ++opens;
    last_mode=mode;
    *r=(RAW_CPU_READ){&plane[0][0],648};
    return fail==1;
}
static const uint16_t *raw_active_row(const RAW_CPU_READ *r,unsigned y) { return r->data+y*r->stride; }
static int raw_cpu_read_close(VIDEO_LIVEVIEW *s,RAW_CPU_READ *r)
{ assert(s && r->data); ++closes; return fail==2; }
#include "Pipeline/Export/raw_points.c"
static GPIO_SHUTTER_STATE shutter=GPIO_SHUTTER_OPEN;
GPIO_SHUTTER_STATE gpio_shutter_get_state(void) { return shutter; }
static LIVEVIEW_RAW_POINTS result;
static const char *reason;
static void *query(void *unused)
{
    (void)unused;
    reason=liveview_read_raw_points(&result);
    return NULL;
}
static pthread_t client;
static unsigned start(void)
{
    assert(!raw_points_ticket());
    assert(!pthread_create(&client,NULL,query,NULL));
    unsigned token;
    while (!(token=raw_points_ticket())) usleep(100);
    return token;
}
static void serve(unsigned token,int patched)
{
    raw_points_service(token,g_liveview.stream,&frame,patched);
    assert(!pthread_join(client,NULL));
    assert(!raw_points_ticket());
}
int main(void)
{
    LIVEVIEW_RAW_POINTS previous;
    raw_points_service(0,g_liveview.stream,&frame,0);
    assert(!opens);
    running=0;
    assert(!strcmp(liveview_read_raw_points(&result),"LIVEVIEW_REQUIRED"));
    running=1;
    int *guards[]={&shutter_busy,&manual,&bpr};
    for (unsigned i=0;i<3;i++) {
        *guards[i]=1;
        assert(!strcmp(liveview_read_raw_points(&result),"CALIBRATION_BUSY"));
        *guards[i]=0;
    }
    shutter=GPIO_SHUTTER_CLOSED;
    assert(!strcmp(liveview_read_raw_points(&result),"SHUTTER_NOT_OPEN"));
    shutter=GPIO_SHUTTER_OPEN;
    for (unsigned y=0;y<480;y++) {
        for (unsigned x=0;x<640;x++) plane[y][x]=100;
        plane[y][640]=65535; /* Padding must not win either extreme. */
    }
    serve(start(),0);
    assert(!reason && !last_mode && result.counts_per_dn==1);
    assert(!result.minimum.x && !result.minimum.y && !result.maximum.x && !result.maximum.y);
    assert(result.minimum.value==100 && result.maximum.value==100);
    plane[7][33]=plane[7][32]=plane[8][0]=5;
    plane[3][630]=plane[3][632]=plane[4][2]=64001;
    plane[240][320]=19283;
    g_liveview.stream->corrected_q3=1;
    unsigned token=start();
    assert(!strcmp(liveview_read_raw_points(&previous),"RAW_POINTS_BUSY"));
    serve(token,1);
    assert(!reason && result.counts_per_dn==8 && last_mode==RAW_CPU_AFTER_BPR);
    assert(result.minimum.x==32 && result.minimum.y==7 && result.minimum.value==5);
    assert(result.maximum.x==630 && result.maximum.y==3 && result.maximum.value==64001);
    assert(result.center.x==320 && result.center.y==240 && result.center.value==19283);
    assert(opens==2 && closes==2);
    token=start();
    raw_points_cancel("CALIBRATION_BUSY");
    assert(!pthread_join(client,NULL) && !strcmp(reason,"CALIBRATION_BUSY"));
    token=start();
    assert(!pthread_join(client,NULL) && !strcmp(reason,"RAW_POINTS_TIMEOUT"));
    unsigned fresh=start();
    raw_points_service(token,g_liveview.stream,&frame,0);
    assert(opens==2 && raw_points_ticket()==fresh);
    plane[479][639]=65535;
    plane[479][638]=0;
    serve(fresh,0);
    assert(!reason && result.maximum.x==639 && result.maximum.y==479 && result.maximum.value==65535);
    assert(result.minimum.x==638 && result.minimum.y==479 && !result.minimum.value);
    for (fail=1;fail<=2;fail++) {
        serve(start(),0);
        assert(!strcmp(reason,"RAW_POINTS_READ_FAILED"));
    }
    assert(opens==5 && closes==4);
    return 0;
}
"""


def main():
    cc = shutil.which(os.environ.get("CC", "gcc"))
    assert cc
    env = dict(os.environ)
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env.get("PATH", "")
    with tempfile.TemporaryDirectory(prefix="raw_points_") as directory:
        source = Path(directory) / "points.c"
        source.write_text(CASES, encoding="utf-8")
        exe = source.with_suffix(".exe")
        subprocess.run([cc, "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-I", str(ROOT), str(source), "-pthread", "-o", str(exe)], env=env, check=True)
        subprocess.run([str(exe)], env=env, check=True, timeout=10)
    print("PASS: first min/max, center, stride, NUC scaling, calibration and fresh RAW queries")


if __name__ == "__main__":
    main()
