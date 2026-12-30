"""Check the shared RGB888 panel setup against the matching SDK's T_LCD_PARAM."""
import argparse
import os
import re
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
#define WRITE_ONCE(x, v) ((x) = (v))
#define module_param(a,b,c)
#define MODULE_PARM_DESC(a,b)
typedef unsigned int UINT32;
typedef int BOOL, PINMUX_LCDINIT, PINMUX_LCD_SEL, ICST_TYPE, IDE_DEVICE_TYPE, IDE_PDIR;
typedef int IDE_PORDER, IDE_YCCCLAMP, IDE_DITHER_VBITS, T_LCD_ROT;
enum { FALSE=0, TRUE=1, PINMUX_LCD_SEL_GPIO,
       ICST_CCIR601, DISPLAY_DEVICE_MIPIDSI, IDE_PDIR_RGB, IDE_LCD_R, IDE_LCD_G,
       IDE_DITHER_5BITS, IDE_DITHER_6BITS, IDE_YCCCLAMP_NOCLAMP=0 };
"""

CONTROL = r"""
enum { E_OK=0, E_SYS=-1, DISPDEV_IOCTRL_SET_ICST_EN=1, DISPDEV_IOCTRL_SET_CLAMP=2,
       DISPDEV_IOCTRL_SET_GAMMA_EN=4,
       CST_YCBCR2RGB=3 };
typedef struct { union {
    struct { int b_en,select; } SET_ICST_EN;
    struct { int ui_clamp; } SET_CLAMP;
    struct { int b_en; } SET_GAMMA_EN;
} SEL; } DISPDEV_IOCTRL_PARAM;
typedef int ER;
typedef ER (*DISPDEV_IOCTRL)(int, DISPDEV_IOCTRL_PARAM *);
/* range controls */
static int ops, fail, closed;
static int p_disp_dev_control_impl(int op, DISPDEV_IOCTRL_PARAM *p) {
    if (op==DISPDEV_IOCTRL_SET_ICST_EN)
        assert(p->SEL.SET_ICST_EN.b_en == TRUE && p->SEL.SET_ICST_EN.select==CST_YCBCR2RGB);
    else if (op==DISPDEV_IOCTRL_SET_CLAMP)
        assert(p->SEL.SET_CLAMP.ui_clamp==IDE_YCCCLAMP_NOCLAMP);
    else assert(op==DISPDEV_IOCTRL_SET_GAMMA_EN && !p->SEL.SET_GAMMA_EN.b_en);
    ops |= op;
    return fail==op ? E_SYS : E_OK;
}
static int dsi_close(void) { ++closed; return E_OK; }
#define __KERNEL__
#define E_PAR -2
#define E_NOSPT -3
#define ENABLE 1
enum {DATA_TYPE_LONG_WRITE=1,DCS_CMD_MEMORY_WRITE,DCS_CMD_MEMORY_WRITE_CONT};
static int b_te_on, b_te_ext_pin;
#define DISABLE 0
#define dispanl_debug(...)
#define DBG_ERR(...)
#define DSI_CFG_MSG(...)
#define DSI_ERR_MSG(...)
#define PORCH_ALIGN 20
#define PINMUX_FUNC_ID_LCD 1
#define p_ifdsi_io_control1 p_disp_dev_control_impl
#define dispdev_set_display(ctrl, kind, mode, pin) ((void)(pin), checked_call())
#define disp_device_init(x) checked_call()
typedef int DSI_CONFIG_ID,PINMUX_FUNC_ID,DSI_PIXEL_FORMATSEL,DSI_VIDEOPKT_TYPESEL,DSI_PIXPKT_MODESEL;
static int call_number, fail_at, enabled, timings;
static int checked_call(void) {
    assert(!full_range);
    return ++call_number == fail_at ? E_SYS : E_OK;
}
static int dsi_open(void) { return checked_call(); }
static int dsi_is_running(void){return 0;}
static int dsi_is_opened(void){return 0;}
static int dsi_get_config(int sel){(void)sel; return 0;}
static int dsi_set_config(int item,unsigned value){
    if (item==DSI_CONFIG_ID_FREQ) { assert(value==400000000); timings|=1; }
    if (item==DSI_CONFIG_ID_VTOTAL) { assert(value==512); timings|=2; }
    if (item==DSI_CONFIG_ID_HACT) timings|=4;
    if (item==DSI_CONFIG_ID_MODE && value==DSI_MODE_AUTO_MODE2) timings|=8;
    return checked_call();
}
static int dsi_set_tx_en(int on, int wait){
    (void)wait;
    if (on && checked_call()!=E_OK) return E_SYS;
    enabled=on; return E_OK;
}
/* driver */
int main(void) {
    UINT32 count=0;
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
    assert(profile->ide.clamp==IDE_YCCCLAMP_NOCLAMP);
    assert(!dispdev_open_if_dsi() && ops==7 && full_range && enabled && !closed);
    assert(timings==15);
    int calls=call_number;
    for (fail=1;fail<=4;fail*=2) {
        ops=closed=enabled=0;
        full_range=true;
        assert(dispdev_open_if_dsi()==E_SYS && closed==1 && !full_range && !enabled);
        assert(ops==2*fail-1);
    }
    fail=0;
    /* Fail every step, including repeated writes of the same register. */
    for (fail_at=1; fail_at<=calls; ++fail_at) {
        call_number=enabled=closed=0;
        full_range=true;
        assert(dispdev_open_if_dsi()==E_SYS && call_number==fail_at && !full_range && !enabled);
        assert(closed==(fail_at!=1));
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
    profile = panel[panel.index("#define PANEL_WIDTH"):panel.index("#if defined __FREERTOS", panel.index("ER nt35510_configure_dsi("))]
    flags = dsi[dsi.index("static bool full_range;"):dsi.index("static DEFINE_SPINLOCK")]
    assert "module_param(full_range, bool, 0444)" in flags
    start = dsi.index("static ER configure_full_range")
    controls = flags + dsi[start:dsi.index("#endif", start)]
    method = dsi[dsi.index("#define SET_DSI_OR_FAIL"):dsi.index("#undef SET_DSI_OR_FAIL")]
    assert "WRITE_ONCE(full_range, false)" in dsi[dsi.index("static ER dispdev_close_if_dsi(void)\n{"):]
    include = sdk / "code/hdal/drivers/k_driver/include/rtos_ns02501"
    top = (include / "top.h").read_text(errors="replace")
    pins = re.findall(r"(PINMUX_DSI_[A-Z0-9_]+)\s*=\s*([0-9 +]+),", top)
    constants = set(re.findall(r"\b(?:DSI_CONFIG_ID_|DSI_PIXEL_|DSI_PIXMODE_|DSI_MODE_|DSI_DRV_CHIPVER_|"
                               r"DSI_DATA_LANE_|DSI_VIDEOPKT_TYPE_|DATA_TYPE_PACKET_STREAM_)\w+", method + profile))
    constants.remove("DSI_PIXEL_FORMATSEL")
    sdk_names = set(re.findall(r"\b\w+\b", (include / "dsi.h").read_text(errors="replace")))
    assert not constants - sdk_names, constants - sdk_names
    defs = "enum { " + ", ".join(k + "=" + v for k, v in pins) + " };\n"
    defs += "enum { ID_DUMMY=0, " + ", ".join(sorted(constants)) + " };\n"
    code = PREAMBLE + types + defs + CONTROL.replace("/* range controls */", controls).replace(
        "/* driver */", profile + method)
    cc = shutil.which(os.environ.get("CC", "gcc"))
    assert cc
    env = dict(os.environ)
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env.get("PATH", "")
    # Compile the real application calls against HDAL as well as the mock tests.
    hdal = sdk / "code/hdal"
    subprocess.run([cc, "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-fsyntax-only",
                    "-I", str(hdal / "include"), "-I", str(hdal / "vendor/media/include"),
                    str(ROOT / "Pipeline/Output/DSI/dsi_output.c")], env=env, check=True)
    with tempfile.TemporaryDirectory(prefix="nt35510_") as tmp:
        src = Path(tmp) / "profile.c"
        exe = src.with_suffix(".exe")
        src.write_text(code, encoding="utf-8")
        subprocess.run([cc, "-std=c11", "-Wall", "-Wextra", "-Werror", str(src), "-o", str(exe)], env=env, check=True)
        subprocess.run([str(exe)], check=True, env=env, timeout=10)
    print("PASS: SDK FB0 API, shared 1280x480 RGB profile, range, clock, timing and TX failure handling")


if __name__ == "__main__":
    main()
