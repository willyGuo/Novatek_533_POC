"""Exercise the real UVC format setup and start callback with host UVAC mocks."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]

PREFIX = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <pthread.h>
typedef unsigned UINT32;
typedef uintptr_t ULONG;
typedef unsigned UVAC_VID_DEV_CNT;
typedef struct { UINT32 width, height, fpsCnt, fps[3]; } UVAC_VID_RESO;
typedef struct { UINT32 aryCnt; UVAC_VID_RESO *pVidResAry; } UVAC_VID_RESO_ARY;
typedef struct { UINT32 strmWidth, strmHeight, strmFps, strmCodec; } UVAC_STRM_INFO;
typedef struct {
    UINT32 width, height, fps, host_session;
    int host_streaming;
} UVC_OUTPUT;
enum { UVAC_VIDEO_FORMAT_H264, UVAC_VIDEO_FORMAT_MJPG, UVAC_VIDEO_FORMAT_YUV };
enum { UVAC_VIDEO_FORMAT_H264_MJPEG, UVAC_VIDEO_FORMAT_H264_ONLY,
       UVAC_VIDEO_FORMAT_MJPEG_ONLY };
enum { UVAC_CONFIG_UVC_H264_FRM_INFO, UVAC_CONFIG_UVC_MJPG_FRM_INFO,
       UVAC_CONFIG_VIDEO_FORMAT_TYPE, UVAC_CONFIG_MAX_FRAME_SIZE };
#define E_OK 0
#define UVC_MJPEG_MAX_FRAME_SIZE (2U * 1024U * 1024U)
static UVC_OUTPUT *g_uvc_output;
static pthread_mutex_t g_uvc_transfer_lock = PTHREAD_MUTEX_INITIALIZER;
static UINT32 advertised_format, mjpg_calls, h264_calls, format_calls, max_size;
static UVAC_VID_RESO advertised_resolution;
static void UVAC_SetConfig(unsigned key, ULONG value)
{
    if (key == UVAC_CONFIG_UVC_MJPG_FRM_INFO || key == UVAC_CONFIG_UVC_H264_FRM_INFO) {
        UVAC_VID_RESO_ARY *array = (UVAC_VID_RESO_ARY *)value;
        assert(array->aryCnt == 1 && array->pVidResAry);
        if (key == UVAC_CONFIG_UVC_H264_FRM_INFO) ++h264_calls;
        else { ++mjpg_calls; advertised_resolution = array->pVidResAry[0]; }
    } else if (key == UVAC_CONFIG_VIDEO_FORMAT_TYPE) {
        ++format_calls; advertised_format = (UINT32)value;
    } else {
        assert(key == UVAC_CONFIG_MAX_FRAME_SIZE);
        max_size = (UINT32)value;
    }
}
'''

MAIN = r'''
int main(void)
{
    UVC_OUTPUT output = {0};
    UVAC_STRM_INFO stream = {640, 480, 30, UVAC_VIDEO_FORMAT_MJPG};
    configure_formats(640, 480, 30);
    assert(advertised_format == UVAC_VIDEO_FORMAT_MJPEG_ONLY);
    assert(mjpg_calls == 1 && !h264_calls && format_calls == 1);
    assert(advertised_resolution.width == 640 && advertised_resolution.height == 480);
    assert(advertised_resolution.fpsCnt == 1 && advertised_resolution.fps[0] == 30);
    assert(max_size == UVC_MJPEG_MAX_FRAME_SIZE);
    /* A restart changes the descriptor to the configured size and frame rate. */
    configure_formats(320, 240, 60);
    assert(advertised_resolution.width == 320 && advertised_resolution.height == 240);
    assert(advertised_resolution.fps[0] == 60 && !h264_calls);

    output.width = 640; output.height = 480; output.fps = 30;
    assert(uvc_start_video_cb(0, &stream) != E_OK); /* no output owner */
    g_uvc_output = &output;
    assert(uvc_start_video_cb(0, NULL) != E_OK);
    stream.strmCodec = UVAC_VIDEO_FORMAT_H264;
    assert(uvc_start_video_cb(0, &stream) != E_OK && !output.host_streaming);
    stream.strmCodec = UVAC_VIDEO_FORMAT_YUV;
    assert(uvc_start_video_cb(0, &stream) != E_OK && !output.host_streaming);
    stream.strmCodec = UVAC_VIDEO_FORMAT_MJPG; stream.strmWidth = 320;
    assert(uvc_start_video_cb(0, &stream) != E_OK && !output.host_streaming);
    stream.strmWidth = 640; stream.strmHeight = 240;
    assert(uvc_start_video_cb(0, &stream) != E_OK && !output.host_streaming);
    stream.strmHeight = 480; stream.strmFps = 15;
    assert(uvc_start_video_cb(0, &stream) != E_OK && !output.host_streaming);
    stream.strmFps = 30;
    assert(uvc_start_video_cb(0, &stream) == E_OK);
    assert(output.host_streaming && output.host_session == 1);

    configure_formats(640, 480, 60);
    assert(advertised_resolution.fpsCnt == 1 && advertised_resolution.fps[0] == 60);
    output.host_streaming = 0;
    output.fps = 60;
    assert(uvc_start_video_cb(0, &stream) != E_OK && !output.host_streaming);
    stream.strmFps = 60;
    assert(uvc_start_video_cb(0, &stream) == E_OK);
    assert(output.host_streaming && output.host_session == 2);
    output.host_session = UINT32_MAX;
    assert(uvc_start_video_cb(0, &stream) == E_OK);
    assert(output.host_streaming && output.host_session == 1); /* Never assign the idle token. */
    puts("PASS: UVC advertises MJPEG only at the configured size/FPS; callback accepts exactly that stream");
    return 0;
}
'''


def main():
    cc = shutil.which(os.environ.get("CC", "gcc"))
    assert cc
    env = dict(os.environ)
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env.get("PATH", "")
    source = (ROOT / "Pipeline/Output/UVC/uvc_output.c").read_text(encoding="utf-8")
    declarations = source[source.index("static UVAC_VID_RESO g_uvc_mjpg_resolution"):
                          source.index("static UINT32 g_uvc_audio_sample_rates")]
    callback = source[source.index("static void uvc_advance_session_locked"):
                      source.index("static void uvc_stop_video_cb")]
    start = source.index("\tg_uvc_mjpg_resolution[0].width = width;")
    end = source.index("\taudio_rate_array.aryCnt", start)
    setup = "static void configure_formats(UINT32 width, UINT32 height, UINT32 fps)\n{\n"
    setup += "    UVAC_VID_RESO_ARY resolution_array = {0};\n" + source[start:end] + "}\n"
    with tempfile.TemporaryDirectory(prefix="uvc_format_") as name:
        tmp = Path(name)
        unit = tmp / "format.c"
        unit.write_text(PREFIX + declarations + callback + setup + MAIN, encoding="utf-8")
        exe = tmp / "format.exe"
        subprocess.run([cc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                        str(unit), "-pthread", "-o", str(exe)], env=env, check=True)
        subprocess.run([str(exe)], env=env, check=True)


if __name__ == "__main__":
    main()
