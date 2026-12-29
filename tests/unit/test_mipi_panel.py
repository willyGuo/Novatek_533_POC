"""Check the two Linux panel profiles with the matching SDK's T_LCD_PARAM layout."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]

PREAMBLE = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#define __KERNEL__
#define READ_ONCE(x) (x)
#define module_param(a,b,c)
#define MODULE_PARM_DESC(a,b)
typedef unsigned int UINT32;
typedef int BOOL, PINMUX_LCDINIT, PINMUX_LCD_SEL, ICST_TYPE, IDE_DEVICE_TYPE, IDE_PDIR;
typedef int IDE_PORDER, IDE_YCCCLAMP, IDE_DITHER_VBITS, T_LCD_ROT;
enum { FALSE=0, TRUE=1, PINMUX_DSI_4_LANE_VDO_SYNC_PULSE_RGB888, PINMUX_LCD_SEL_GPIO,
       ICST_CCIR601, DISPLAY_DEVICE_MIPIDSI, IDE_PDIR_RGB, IDE_LCD_R, IDE_LCD_G,
       IDE_DITHER_5BITS, IDE_DITHER_6BITS, IDE_YCCCLAMP_NOCLAMP=0 };
"""

CONTROL = r"""
enum { E_OK=0, E_SYS=-1, DISPDEV_IOCTRL_SET_ICST_EN=1, DISPDEV_IOCTRL_SET_GAMMA_EN=2,
       CST_YCBCR2RGB=3 };
typedef struct { union {
    struct { int b_en,select; } SET_ICST_EN;
    struct { int b_en; } SET_GAMMA_EN;
} SEL; } DISPDEV_IOCTRL_PARAM;
static int ops, fail, closed;
static int p_disp_dev_control(int op, DISPDEV_IOCTRL_PARAM *p) {
    if (op==DISPDEV_IOCTRL_SET_ICST_EN)
        assert(p->SEL.SET_ICST_EN.b_en == TRUE && p->SEL.SET_ICST_EN.select==CST_YCBCR2RGB);
    else assert(op==DISPDEV_IOCTRL_SET_GAMMA_EN && !p->SEL.SET_GAMMA_EN.b_en);
    ops |= op;
    return fail==op ? E_SYS : E_OK;
}
static void dsi_close(void) { ++closed; }
static int configure(T_LCD_PARAM *p_mode) {
    /* RAW overrides */
    return E_OK;
}
int main(void) {
    UINT32 count=0;
    /* panel init */
    for (int i=0;i<3;++i) {
        raw_mode=(i==1);
        T_LCD_PARAM *profile=dispdev_get_config_mode_dsi(&count);
        T_PANEL_PARAM *p=&profile->panel;
        unsigned w=1280, h=480;
        assert(!p->b_ycbcr_format && profile->ide.icst==ICST_CCIR601);
        assert(!profile->ide.dithering[0] && !profile->ide.hlpf);
        assert(profile->ide.ctrst==0x40 && profile->ide.brt==0 && profile->ide.cmults==0x40);
        assert(count==1 && p->lcd_mode==PINMUX_DSI_4_LANE_VDO_SYNC_PULSE_RGB888);
        assert(p->fd_clk==66666668 && !profile->p_cmd_queue && !profile->n_cmd);
        assert(p->ui_buffer_width==w && p->ui_buffer_height==h);
        assert(p->ui_window_width==w && p->ui_window_height==h);
        assert(p->ui_hsync_active_period==w && p->ui_vsync_active_period==h);
        assert(p->ui_hsync_total_period==w+258 && p->ui_vsync_total_period==h+32);
        fail=ops=0;
        assert(!configure(profile) && ops==(raw_mode?3:0));
        if (raw_mode) {
            assert(profile->ide.clamp==IDE_YCCCLAMP_NOCLAMP);
            for (fail=1;fail<=2;++fail) {
                ops=0;
                assert(configure(profile)==E_SYS && closed==fail);
                assert(ops==(fail==DISPDEV_IOCTRL_SET_ICST_EN ? 1 : 3));
            }
        }
    }
    return 0;
}
"""


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--sdk", type=Path, default=ROOT / "../../../../01_original_SDK_File/ns2501_linux_sdk-atto640_parallel_pega")
    sdk = parser.parse_args().sdk
    header = (sdk / "code/hdal/ext_devices/panel/display_panel/include/dispdev_panlcomn.h").read_text()
    types = header[header.index("typedef struct {"):header.index("} T_LCD_PARAM;") + len("} T_LCD_PARAM;")]
    panel = (ROOT / "Driver/Display/panel.c").read_text(encoding="utf-8")
    dsi = (ROOT / "Driver/Display/dispdev_ifdsi.c").read_text(encoding="utf-8")
    profiles = panel[panel.index("#ifdef __KERNEL__"):panel.index("void dispdev_set_dsi_config(")]
    profiles = profiles.replace("#include <linux/moduleparam.h>", "")
    init = panel[panel.index("nt35510_raw_panel = t_mode_dsi"):panel.index("panel = of_find_node_by_name")]
    start = dsi.index("if (p_mode == &nt35510_raw_panel)")
    override = dsi[start:dsi.index("#endif", start)]
    code = PREAMBLE + types + "\n" + profiles + CONTROL.replace("/* RAW overrides */", override).replace("/* panel init */", init)
    cc = shutil.which(os.environ.get("CC", "gcc"))
    assert cc
    env = dict(os.environ)
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env.get("PATH", "")
    with tempfile.TemporaryDirectory(prefix="nt35510_") as tmp:
        src = Path(tmp) / "profile.c"
        exe = src.with_suffix(".exe")
        src.write_text(code, encoding="utf-8")
        subprocess.run([cc, "-std=c11", "-Wall", "-Wextra", "-Werror", str(src), "-o", str(exe)], env=env, check=True)
        subprocess.run([str(exe)], check=True, env=env, timeout=10)
    print("PASS: SDK panel struct, fixed 1280x480 video > RAW > video, RAW ICST on, gamma off, control failures")


if __name__ == "__main__":
    main()
