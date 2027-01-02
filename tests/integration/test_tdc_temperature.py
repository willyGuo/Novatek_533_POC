"""Exercise temperature reads and startup sensor overrides with simulated sysfs and Linux I2C."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

from test_pipeline_initialization import extract_function

ROOT = Path(__file__).resolve().parents[2]
TEST = r'''
#include <assert.h>
#include <stdint.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <linux/i2c-dev.h>
#include "Device/SensorTemp/sensor_temp.h"
#include "Driver/I2C/i2c.h"
#include "Device/Sensor/ATTO640/atto640_register.h"
#include "Pipeline/liveview.h"

static const char *adc = "1500\n";
static int i2c_completed = 2;
static uint8_t tmp102[] = {0x26, 0x50};
static uint8_t regs[256] = {[0x40]=0x57, [0x4B]=0xAE, [0x4C]=2, [0x4F]=2, [0x50]=0x73, [0x5C]=5};
static unsigned gsk_reads, gsk_writes, fail_gsk_write, sensor_writes;
static int fail_gsk_read, fail_once = -1, drop_once = -1, fail_release;
static int overrides[ATTO_SENSOR_COUNT] = {-1, -1, -1, -1};
static int app_config_startup_sensor(ATTO_SENSOR_FIELD field) { return overrides[field]; }

/* Startup sensor implementation */

int mock_open(const char *path, int flags, ...)
{
    (void)flags;
    return strcmp(path, "/dev/i2c-0") ? 20 : 30;
}

int mock_close(int fd)
{
    assert(fd == 20 || fd == 30);
    return 0;
}

#ifdef _WIN32
int mock_read(int fd, void *buf, unsigned int count)
#else
ssize_t mock_read(int fd, void *buf, size_t count)
#endif
{
    assert(fd == 20);
    size_t available = strlen(adc);
    if (available > count) available = count;
    memcpy(buf, adc, available);
    return available;
}

int mock_ioctl(int fd, unsigned long request, ...)
{
    assert(fd == 30 && request == I2C_RDWR);
    va_list args;
    va_start(args, request);
    struct i2c_rdwr_ioctl_data *transfer = va_arg(args, struct i2c_rdwr_ioctl_data *);
    va_end(args);
    const struct i2c_msg *messages = transfer->msgs;
    if (messages[0].addr == 0x13) {
        assert(messages[0].flags == 0 && messages[0].len >= 2 && messages[0].buf[0] == 0);
        unsigned reg = messages[0].buf[1];
        int is_gsk = reg == 0x4C || reg == 0x4D;
        assert(is_gsk || reg==0x40 || reg==0x4B || reg==0x4F || reg==0x50 || reg==0x5C || reg==0x62);
        if (transfer->nmsgs == 1) {
            assert(messages[0].len == 3 && reg != 0x62);
            ++sensor_writes;
            if (is_gsk && ++gsk_writes == fail_gsk_write) return 0;
            if (reg == 0x4F || reg == 0x50) assert(!(regs[0x5C] & 1));
            if (reg == 0x5C) assert((messages[0].buf[2] & 0xFE) == (regs[reg] & 0xFE));
            if (reg == 0x5C && (messages[0].buf[2] & 1) && fail_release) { --fail_release; return 0; }
            if ((int)reg == fail_once) { fail_once = -1; return 0; }
            if ((int)reg == drop_once) { drop_once = -1; return 1; }
            regs[reg] = messages[0].buf[2];
            return 1;
        }
        assert(transfer->nmsgs == 2 && messages[0].len == 2 && messages[1].addr == 0x13);
        assert(messages[1].flags == I2C_M_RD && messages[1].len == 1);
        if (is_gsk) {
            ++gsk_reads;
            if (fail_gsk_read) return 1;
        }
        messages[1].buf[0] = regs[reg];
        return 2;
    }
    assert(transfer->nmsgs == 2);
    assert(messages[0].addr == 0x48 && messages[1].addr == 0x48);
    assert(messages[0].flags == 0 && messages[0].len == 1 && messages[0].buf[0] == 0);
    assert(messages[1].flags == I2C_M_RD && messages[1].len == 2);
    if (i2c_completed == 2) memcpy(messages[1].buf, tmp102, 2);
    return i2c_completed;
}

int main(void)
{
    float value = 0;
    assert(sensor_temp_read(&value) == 0 && value > 37.75f && value < 37.77f);
    const char *bad_adc[] = {"", "error", "1500mV", "-1", "99999999999999999999999"};
    for (size_t i = 0; i < sizeof(bad_adc) / sizeof(bad_adc[0]); ++i) {
        adc = bad_adc[i];
        value = 99;
        assert(sensor_temp_read(&value) != 0 && value == 99);
    }
    assert(I2C_0_Init() == 0);
    assert(lens_temp_read(&value) == 0 && value == 38.3125f);
    tmp102[0] = 0xff;
    tmp102[1] = 0x80;
    assert(lens_temp_read(&value) == 0 && value == -0.5f);
    for (i2c_completed = 0; i2c_completed < 2; ++i2c_completed) {
        value = 99;
        assert(lens_temp_read(&value) != 0 && value == 99);
    }
    liveview_apply_startup_sensor(NULL);
    assert(!gsk_reads && !sensor_writes);
    overrides[ATTO_GSK] = 0x016d;
    liveview_apply_startup_sensor(overrides);
    assert(regs[0x4C] == 0x01 && regs[0x4D] == 0x6d && gsk_reads == 4 && gsk_writes == 2);
    overrides[ATTO_GSK] = 0;
    fail_gsk_write = gsk_writes + 2;
    liveview_apply_startup_sensor(NULL);
    assert(regs[0x4C] == 0x01 && regs[0x4D] == 0x6d && gsk_writes == 6);
    fail_gsk_read = 1;
    liveview_apply_startup_sensor(NULL);
    assert(gsk_writes == 6);
    fail_gsk_read = 0;
    liveview_apply_startup_sensor(NULL);
    assert(regs[0x4C] == 0 && regs[0x4D] == 0 && gsk_writes == 8);
    overrides[ATTO_GSK]=-1;
    overrides[ATTO_GFID]=0x91;
    overrides[ATTO_TINT]=0x0123;
    overrides[ATTO_CINT]=2;
    liveview_apply_startup_sensor(NULL);
    assert(regs[0x4B]==0x91 && regs[0x4F]==1 && regs[0x50]==0x23 && regs[0x5C]==5);
    assert(regs[0x40]==0x27 && gsk_writes==8);
    uint16_t field;
    assert(!atto_sensor_read(ATTO_TINT,&field) && field==0x123);
    assert(!atto_sensor_read(ATTO_CINT,&field) && field==2);
    assert(!atto_sensor_read(ATTO_GFID,&field) && field==0x91);
    for (unsigned code=0; code<=5; ++code) {
        regs[0x40]=0xD3;
        assert(!atto_sensor_write(ATTO_CINT,code,30) && regs[0x40]==(0x83 | (code<<4)));
    }
    fail_once=0x50;
    overrides[ATTO_TINT]=0x0273;
    overrides[ATTO_CINT]=0;
    liveview_apply_startup_sensor(NULL);
    assert(regs[0x4F]==1 && regs[0x50]==0x23 && regs[0x5C]==5 && regs[0x40]==0x83);
    overrides[ATTO_TINT]=0x05D6;
    liveview_apply_startup_sensor(NULL);
    assert(regs[0x4F]==5 && regs[0x50]==0xD6 && regs[0x5C]==5);
    assert(!atto_sensor_write(ATTO_TINT,0x2D6,30));
    assert(!atto_sensor_write(ATTO_TINT,0x5D6,60));
    assert(!atto_sensor_write(ATTO_TINT,10,60));
    assert(regs[0x4F]==0 && regs[0x50]==10 && regs[0x5C]==5);
    unsigned before = sensor_writes;
    assert(atto_sensor_write(ATTO_TINT,9,30) && atto_sensor_write(ATTO_TINT,0x2D7,30));
    assert(atto_sensor_write(ATTO_TINT,0x5D7,60) && atto_sensor_write(ATTO_CINT,6,30));
    assert(atto_sensor_write(ATTO_GFID,0x17,30) && atto_sensor_write(ATTO_GFID,0xDE,30));
    regs[0x62]=1;
    assert(atto_sensor_write(ATTO_TINT,0x2D6,30));
    regs[0x62]=0;
    assert(before==sensor_writes);
    drop_once=0x4B;
    assert(atto_sensor_write(ATTO_GFID,0xAE,30));
    drop_once=0x40;
    assert(atto_sensor_write(ATTO_CINT,5,30));
    drop_once=0x50;
    liveview_apply_startup_sensor(NULL);
    assert(regs[0x4F]==0 && regs[0x50]==10 && regs[0x5C]==5);
    drop_once=0x5C;
    assert(atto_sensor_write(ATTO_TINT,0x123,30) && regs[0x5C]==5 && regs[0x50]==10);
    fail_release=1;
    assert(!atto_sensor_write(ATTO_TINT,0x123,30) && regs[0x5C]==5);
    fail_release=2;
    assert(atto_sensor_write(ATTO_TINT,0x273,30)==ATTO_RESTORE_FAILED);
    puts("PASS: GFID/TINT/CINT addresses, readback, shared bits, timing, partial-write rollback");
    I2C_0_Deinit();
    puts("PASS: valid Sensor ADC, malformed ADC, signed TMP102 and incomplete I2C transfer");
    puts("PASS: startup GSK off, verified write, partial-write rollback and valid zero");
}
'''


def main():
    cc = shutil.which(os.environ.get("CC", "gcc"))
    assert cc
    env = dict(os.environ)
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env.get("PATH", "")
    with tempfile.TemporaryDirectory(prefix="temperature_") as directory:
        tmp = Path(directory)
        (tmp / "linux").mkdir()
        (tmp / "sys").mkdir()
        (tmp / "linux/i2c.h").write_text(
            "#pragma once\n#include <stdint.h>\n#define I2C_M_RD 1\n"
            "struct i2c_msg {uint16_t addr, flags, len; uint8_t *buf;};\n",
            encoding="utf-8",
        )
        (tmp / "linux/i2c-dev.h").write_text(
            "#include <linux/i2c.h>\n#define I2C_RDWR 0x0707\n"
            "struct i2c_rdwr_ioctl_data {struct i2c_msg *msgs; uint32_t nmsgs;};\n",
            encoding="utf-8",
        )
        (tmp / "sys/ioctl.h").write_text("int ioctl(int, unsigned long, ...);\n", encoding="utf-8")
        unit, exe = tmp / "temperature.c", tmp / "temperature.exe"
        liveview = (ROOT / "Pipeline/liveview.c").read_text(encoding="utf-8")
        startup = extract_function(liveview, "liveview_start_pipeline", "int")
        sensor = extract_function(liveview, "liveview_start_capture", "HD_RESULT")
        assert sensor.index("hd_videocap_start(") < sensor.index("ctx->cap_started = 1;") < sensor.index("liveview_apply_startup_sensor(")
        display = startup.index("pthread_create(&stream[0].proc_thread_id")
        capture = startup.index("pthread_create(&stream[0].cap_thread_id")
        assert startup.index("liveview_start_capture(ctx, startup.sensor)") < startup.index("skip_vcap_frame(")
        assert startup.index("liveview_start_capture(ctx, NULL)") < startup.index("uvc_output_start(")
        assert startup.index("uvc_output_start(") < capture < startup.index("output_route_set(")
        assert startup.index("output_route_set(") < display < startup.index("liveview_signal_outputs(")
        overrides = extract_function(liveview, "liveview_apply_startup_sensor", "void")
        unit.write_text(TEST.replace("/* Startup sensor implementation */", overrides), encoding="utf-8")
        sources = [ROOT / "Device/SensorTemp/sensor_temp.c", ROOT / "Driver/I2C/i2c.c",
                   ROOT / "Device/Sensor/ATTO640/atto640_register.c"]
        subprocess.run(
            [cc, "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-I", str(tmp), "-I", str(ROOT),
             "-Dopen=mock_open", "-Dclose=mock_close", "-Dread=mock_read", "-Dioctl=mock_ioctl",
             str(unit), *(str(source) for source in sources), "-o", str(exe)],
            check=True, env=env,
        )
        subprocess.run([str(exe)], check=True, env=env)


if __name__ == "__main__":
    main()
