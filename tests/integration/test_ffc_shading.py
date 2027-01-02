"""NT533 shading table and RAW worker integration with host GFX/capture mocks.

Compiles real FFC code plus the actual acquisition/transition worker functions.
Does not prove target GFX, shutter polarity, FPS or image quality.
"""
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
typedef uint8_t UINT8;
typedef uint16_t UINT16;
typedef int16_t INT16;
typedef uint32_t UINT32;
typedef int32_t INT32;
typedef uint64_t UINT64;
typedef uintptr_t UINTPTR;
typedef uintptr_t HD_COMMON_MEM_VB_BLK;
typedef int HD_RESULT;
typedef struct {
    UINTPTR phy_addr[3], blk;
    UINT64 timestamp;
    UINT32 loff[3], ph[3];
    struct { UINT32 w,h; } dim;
} HD_VIDEO_FRAME;
#define HD_OK 0
#define HD_ERR_NG (-1)
#define HD_ERR_UNDERRUN (-2)
static int fail_cache_after;
static inline int hd_common_mem_flush_cache(void *p, UINT32 n)
{ (void)p; (void)n; return fail_cache_after && --fail_cache_after == 0 ? -7 : 0; }
#endif
'''
GFX = r'''
#include "hdal.h"
typedef struct {
    int command, format;
    struct { int en, id; struct { UINT32 property; } data; } property[1];
    struct { int img_id; UINTPTR dram_addr; UINT32 lineoffset, width, height; } images[3];
} VENDOR_GFX_GRPH_TRIGGER_PARAM;
#define VENDOR_GFX_GRPH_CMD_MINUS_SHF 1
#define VENDOR_GFX_GRPH_CMD_PLUS_SHF 2
#define VENDOR_GFX_GRPH_FORMAT_16BITS 16
#define VENDOR_GFX_GRPH_PROPERTY_ID_NORMAL 0
#define VENDOR_GFX_GRPH_IMG_ID_A 0
#define VENDOR_GFX_GRPH_IMG_ID_B 1
#define VENDOR_GFX_GRPH_IMG_ID_C 2
#define VENDOR_GFX_GRPH_PLUS_PROPTY(s) (s)
int vendor_gfx_grph_trigger(int id, VENDOR_GFX_GRPH_TRIGGER_PARAM *p);
'''


def main():
    import firmware as fw
    cc = shutil.which(os.environ.get("CC", "gcc"))
    assert cc
    env = dict(os.environ)
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env.get("PATH", "")
    with tempfile.TemporaryDirectory(prefix="nt533_ffc_") as name:
        tmp = Path(name)
        (tmp / "hdal.h").write_text(HDAL, encoding="utf-8")
        (tmp / "vendor_gfx.h").write_text(GFX, encoding="utf-8")
        seq = fw.pipeline("Calibration/ffc_sequence.c")
        worker = (fw.definitions(fw.pipeline("Buffer/raw_buffer.c"), "raw_active_row",
                                 "copy_active_rows", "copy_active_raw_frame", "raw_cpu_output_frame") +
                  fw.definitions(seq, "liveview_sync_ffc_upstream", "liveview_poll_corrections",
                                 "liveview_collect_ffc_sum", "liveview_drain_shutter_queue",
                                 "liveview_wait_shutter", "liveview_capture_startup_ffc",
                                 "liveview_ffc_average", "liveview_update_ffc",
                                 "liveview_finish_shutter", "liveview_finish_startup_ffc",
                                 "liveview_run_shading_calibration",
                                 "liveview_run_shutter_calibration_cycle"))
        (tmp / "worker.inc").write_text(worker, encoding="utf-8")
        controller = ("void liveview_control_lock(void) { pthread_mutex_lock(&g_liveview_lifecycle_lock); }\n"
                      "void liveview_control_unlock(void) { pthread_mutex_unlock(&g_liveview_lifecycle_lock); }\n" +
                      fw.definitions(seq, "liveview_finish_ffc_test", "liveview_prepare_shutter_interval",
                                     "liveview_set_ffc_enabled") +
                      fw.definitions(fw.pipeline("Calibration/calibration_control.c"),
                                     "liveview_apply_shutter_close_wait_ms", "liveview_set_shutter_interval_sec"))
        (tmp / "controls.inc").write_text(controller, encoding="utf-8")
        if os.name == "nt":
            compat = '#include <windows.h>\n#include <direct.h>\n#include <io.h>\n#define mkdir(p,m) _mkdir(p)\n#define fsync _commit\n'
        else:
            compat = ''
        (tmp / "compat.h").write_text(compat, encoding="utf-8")
        exe = tmp / "ffc.exe"
        subprocess.run([cc, "-std=gnu11", "-D__LINUX", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-I", str(tmp), "-I", str(ROOT), "-include", str(tmp / "compat.h"),
                        f'-DFFC_SHADING_DIR="{(tmp / "tables").as_posix()}"',
                        f'-DFFC_WORKER_SOURCE="{(tmp / "worker.inc").as_posix()}"',
                        f'-DFFC_CONTROL_SOURCE="{(tmp / "controls.inc").as_posix()}"',
                        str(ROOT / "tests/integration/test_ffc_shading.c"), str(ROOT / "Config/config_file.c"),
                        str(ROOT / "Control/Menu/menu_input.c"), str(ROOT / "Correction/BPR/bpr_cpu.c"),
                        "-pthread", "-o", str(exe)],
                       check=True, env=env)
        subprocess.run([str(exe)], check=True, env=env, timeout=45)


if __name__ == "__main__":
    main()
