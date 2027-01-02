"""Run the ATTO640 mode callbacks with SDK types and in-memory I2C on the host."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import tempfile


# The SDK exposes these interfaces only to kernel builds.
KERNEL_STUBS = r"""
#define __init
#define __exit
#define module_init(...)
#define module_exit(...)
#define MODULE_AUTHOR(...)
#define MODULE_DESCRIPTION(...)
#define MODULE_LICENSE(...)
extern char *sen_cfg_path;
extern void gpio_direction_output(unsigned, unsigned);
extern void gpio_set_value(unsigned, unsigned);
struct device_node;
typedef struct {
    CTL_SEN_CMDIF_TYPE type;
    union { CTL_SENDRV_I2C i2c; } info;
} CTL_SENDRV_GET_ATTR_CMDIF_PARAM;
struct i2c_msg { unsigned addr, flags, len; unsigned char *buf; };
extern int sen_i2c_transfer(unsigned, struct i2c_msg *, int);
extern int sen_i2c_init_driver(unsigned, void *);
extern void sen_i2c_remove_driver(unsigned);
"""

TEST = r"""
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "kwrap/util.h"
#include "kflow_videocapture/ctl_sen.h"
#include "sen_common.h"
#undef DBG_WRN
#undef DBG_ERR
#define DBG_WRN(...) ((void)0)
#define DBG_ERR(...) ((void)0)
static int fail_write, fail_read, writes, reads;
static unsigned delay_us, delay_count;
static const struct { int after_writes; unsigned ms; } waits[] = {
    {0, 10}, {6, 110}, {7, 20}, {9, 20}, {11, 190}, {21, 10}
};
static void record_delay(unsigned us)
{
    assert(delay_count < sizeof(waits) / sizeof(waits[0]));
    assert(reads == 0 && writes == waits[delay_count].after_writes);
    assert(us == waits[delay_count].ms * 1000);
    ++delay_count;
    delay_us += us;
}
#define vos_util_delay_us_polling(us) record_delay(us)
#define vos_util_delay_ms(ms) record_delay((ms) * 1000)
#include "sen_atto640.c"

static unsigned char regs[65536];

static void reset_trace(void)
{
    reads = writes = 0;
    delay_us = delay_count = 0;
}

int sen_i2c_transfer(unsigned id, struct i2c_msg *msgs, int n)
{
    unsigned addr = msgs[0].buf[0] * 256u + msgs[0].buf[1];
    assert(id == 0);
    if (n == 2) {
        assert(msgs[0].len == 2 && msgs[1].len == 1);
        assert(addr == 0x63);
        ++reads;
        if (fail_read) return -1;
        msgs[1].buf[0] = regs[addr];
    } else {
        assert(n == 1 && msgs[0].len == 3);
        if (fail_write) return -1;
        ++writes;
        regs[addr] = msgs[0].buf[2];
    }
    return 0;
}

static void check_mode(CTL_SEN_MODE mode, UINT32 rate, UINT32 mclk, UINT32 pclk)
{
    CTL_SENDRV_GET_MODESEL_PARAM sel = {.frame_num = 1, .frame_rate = rate};
    CTL_SENDRV_GET_MODE_BASIC_PARAM basic = {.mode = mode};
    CTL_SENDRV_GET_SPEED_PARAM speed = {.mode = mode};
    CTL_SENDRV_GET_THERMAL_PARAM thermal = {.mode = mode};
    CTL_SENDRV_GET_MODE_PARA_PARAM para = {.mode = mode};
    CTL_SENDRV_CHGMODE_OBJ change = {.mode = mode, .frame_rate = rate};
    CTL_SENDRV_GET_FPS_PARAM fps = {0};
    CTL_SENDRV_GET_MODE_ROWTIME_PARAM timing = {.mode = mode};
    sen_get_rowtime_atto640(0, &timing);
    assert(timing.row_time_step == 1 && timing.row_time == 10000 / (pclk / 100000));
    assert(sen_get_info_atto640(0, CTL_SENDRV_CFGID_GET_MODESEL, &sel) == E_OK && sel.mode == mode);
    sen_get_mode_basic_atto640(&basic);
    sen_get_speed_atto640(0, &speed);
    sen_get_thermal_para_atto640(&thermal);
    sen_get_mode_para_atto640(&para);
    assert(basic.mode == mode && basic.dft_fps == rate && basic.frame_num == 1);
    assert(basic.if_type == CTL_SEN_IF_TYPE_PARALLEL && basic.mode_type == CTL_SEN_MODE_THERMAL);
    /* Both rates must include all eight VTEMP_D clocks without a module option. */
    assert(basic.valid_size.w == 648 && basic.valid_size.h == 480);
    assert(basic.act_size[0].w == 648 && basic.act_size[0].h == 480);
    assert(basic.crp_size.w == 648 && basic.crp_size.h == 480);
    assert(speed.mode == mode && speed.mclk == mclk && speed.pclk == pclk);
    assert(para.mode == mode && thermal.mode == mode && thermal.two_byte_r_shift == 1);
    assert(thermal.rx_mode == CTL_SEN_THERMAL_RX_DECODE_MODE_DVP_14BIT);
    memset(regs, 0, sizeof(regs));
    regs[0x56] = regs[0x62] = 0xff;
    reset_trace();
    assert(sen_chg_mode_atto640(0, change) == E_OK);
    assert(writes == 21 && reads == 1 && delay_us == 360000);
    assert(delay_count == sizeof(waits) / sizeof(waits[0]));
    assert(regs[0x56] == 0x00);
    assert(regs[0x62] == 0x00);
    assert(regs[0x40] == 0x57 && regs[0x4c] == 1 && regs[0x4d] == 0x67);
    sen_get_fps_atto640(0, &fps);
    assert(fps.cur_fps == rate && fps.chg_fps == rate);
    assert(sen_chg_fps_atto640(0, rate) == E_OK);
    assert(sen_chg_fps_atto640(0, 4500) != E_OK);
}

int main(void)
{
    CTL_SENDRV_GET_ATTR_BASIC_PARAM attr;
    CTL_SENDRV_GET_MODESEL_PARAM sel = {.frame_num = 1, .frame_rate = 4500};
    CTL_SENDRV_CHGMODE_OBJ change = {.mode = CTL_SEN_MODE_1, .frame_rate = 6000};
    sen_get_attr_basic_atto640(&attr);
    assert(attr.max_senmode == 2 && CTL_SEN_MODE_1 == 0 && CTL_SEN_MODE_2 == 1);
    i2c_valid[0] = TRUE;
    assert(sen_get_info_atto640(0, CTL_SENDRV_CFGID_GET_MODESEL, &sel) != E_OK);
    assert(sen_chg_mode_atto640(0, change) != E_OK && writes == 0);
    change.mode = CTL_SEN_MODE_2;
    assert(sen_chg_mode_atto640(CTL_SEN_ID_MAX, change) != E_OK);
    check_mode(CTL_SEN_MODE_1, 3000, 38383838, 9595960);
    reset_trace();
    fail_write = 1;
    assert(sen_chg_mode_atto640(0, change) != E_OK);
    assert(delay_count == 1 && writes == 0 && reads == 0);
    CTL_SENDRV_GET_FPS_PARAM fps;
    sen_get_fps_atto640(0, &fps);
    assert(fps.cur_fps == 3000 && fps.chg_fps == 3000 && cur_sen_mode[0] == CTL_SEN_MODE_1);
    fail_write = 0;
    reset_trace();
    fail_read = 1;
    assert(sen_chg_mode_atto640(0, change) != E_OK);
    sen_get_fps_atto640(0, &fps);
    assert(fps.cur_fps == 3000 && fps.chg_fps == 3000 && cur_sen_mode[0] == CTL_SEN_MODE_1);
    fail_read = 0;
    check_mode(CTL_SEN_MODE_2, 6000, 76767676, 19191919);
    CTL_SENDRV_GET_SPEED_PARAM power = {.mode = CTL_SEN_MODE_PWR};
    sen_get_speed_atto640(0, &power);
    assert(power.mode == CTL_SEN_MODE_1 && power.mclk == 38383838);
    check_mode(CTL_SEN_MODE_1, 3000, 38383838, 9595960);
    puts("PASS: ATTO640 648x480 RX at 30/60/30 fps, 360 ms init timing, clocks, Gain/GSK and failed I2C transition");
}
"""


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--sdk", type=Path, required=True, help="matching SDK root")
    sdk = parser.parse_args().sdk.resolve() / "code"
    cc = shutil.which("gcc")
    if not cc:
        raise RuntimeError("gcc required")
    env = os.environ.copy()
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env["PATH"]
    includes = ["vos/drivers/include", "vos/include", "hdal/drivers/k_driver/include",
                "hdal/drivers/k_flow/include", "hdal/ext_devices/sensor/include",
                "hdal/ext_devices/sensor/sen_common", "hdal/ext_devices/sensor/sen_atto640",
                "hdal/include"]
    with tempfile.TemporaryDirectory(prefix="atto640_modes_") as directory:
        tmp = Path(directory)
        for name, content in (("linux/gpio.h", KERNEL_STUBS), ("plat/gpio.h", ""),
                              ("isp_api.h", ""), ("sen_i2c.c", ""), ("test.c", TEST)):
            path = tmp / name
            path.parent.mkdir(exist_ok=True)
            path.write_text(content, encoding="utf-8")
        exe = tmp / "test.exe"
        subprocess.run([cc, "-std=gnu11", "-O2", "-D__LINUX_USER__", "-D__LINUX", "-D__linux__",
                        "-D_VOS_LIBC_STDIO_H_", "-I" + str(tmp), "-I" + str(Path(__file__).resolve().parents[2] / "Driver/Sensor/ATTO640"),
                        *["-I" + str(sdk / item) for item in includes],
                        str(tmp / "test.c"), "-o", str(exe)], check=True, env=env)
        subprocess.run([str(exe)], check=True, env=env)


if __name__ == "__main__":
    main()
