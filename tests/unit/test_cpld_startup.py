"""Check active-low CPLD reset ownership across real app init and cleanup."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]

CASES = r"""
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "app.h"
#include "Device/CPLD/cpld.h"
#include "Driver/GPIO/gpio_control.h"

enum { OK, NUC, I2C, LIVEVIEW, COM, START };
static int failure, missing, attempts, held, i2c, liveview, com, level;

int gpio_open_output(unsigned line, int value) {
    assert(line==163 && value==0 && !held);
    ++attempts;
    if (missing) return -1;
    held=1;
    return 17;
}
int gpio_set_value(int fd, int value) {
    assert(held && fd==17);
    level=value;
    return 0;
}
void gpio_close(int fd) {
    assert(held && fd==17 && !liveview && !com && !level);
    held=0;
}
int nuc_recover_pending_tables(void) {
    assert(attempts==1 && held==!missing);
    return failure==NUC;
}
int I2C_0_Init(void) { i2c=failure!=I2C; return !i2c; }
void I2C_0_Deinit(void) { assert(i2c && !liveview); i2c=0; }
int liveview_init(void) { assert(i2c); liveview=failure!=LIVEVIEW; return !liveview; }
void liveview_deinit(void) { assert(liveview && !com); liveview=0; }
int virtual_com_start(void) { assert(liveview); com=failure!=COM; return !com; }
void virtual_com_stop(void) { assert(com); com=0; }
int liveview_start(void) { assert(com); return failure==START; }
int menu_run(void) { return 0; }

int main(void) {
    for (failure=NUC; failure<=START; ++failure) {
        attempts=0;
        assert(app_init()<0 && !held && !com && !liveview && !i2c);
    }
    failure=OK;
    attempts=0;
    assert(!app_init() && held && attempts==1);
    CPLD_STATUS status;
    assert(!cpld_control("HIGH",&status) && level);
    app_deinit();
    assert(!held && !com && !liveview && !i2c && !level);

    /* UVC remains available. The first DSI start retries the missing line. */
    attempts=0;
    missing=1;
    assert(!app_init() && !held && com);
    assert(!cpld_control(NULL,&status) && !strcmp(status.mode,"AUTO") && !strcmp(status.level,"UNKNOWN"));
    missing=0;
    assert(!cpld_dsi_start() && held && attempts==2);
    cpld_frame_submitted();
    app_deinit();
    assert(!held && !com && !liveview && !i2c);
    puts("PASS: CPLD Low before startup, cleanup on all init errors and retry after UVC-only boot");
    return 0;
}
"""


def main():
    compiler = shutil.which(os.environ.get("CC", "gcc"))
    assert compiler, "gcc is required"
    with tempfile.TemporaryDirectory(prefix="cpld_startup_") as folder:
        unit = Path(folder) / "startup.c"
        exe = Path(folder) / "startup.exe"
        unit.write_text(CASES, encoding="utf-8")
        subprocess.run([compiler, "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-pthread",
                        "-I", str(ROOT), str(unit), "app.c", "Device/CPLD/cpld.c", "-o", str(exe)],
                       cwd=ROOT, check=True)
        subprocess.run([str(exe)], cwd=folder, check=True, timeout=5)


if __name__ == "__main__":
    main()
