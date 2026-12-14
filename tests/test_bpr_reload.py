"""Exercise the firmware DPC reload transaction with a simulated ISP."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]

STUBS = r'''
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include "Correction/BPR/bpr_table.h"
#define VENDOR_DPC_BIN_PATH "table.bin"
#define IQT_ITEM_DPC_PARAM 37
typedef struct {
    unsigned id;
    struct { int enable, def_same_ch_only_en; uint32_t table[4096]; } dpc;
} IQT_DPC_PARAM;
static const unsigned g_thermal_pipeline_id = 2;
static int g_bpr_enabled;
static IQT_DPC_PARAM hardware, previous, writes[5];
static unsigned get_count, set_count, waits, fail_get, fail_set, mismatch, bad_field, rollback_fail;
static void usleep(unsigned us) { assert(us == 100000); ++waits; }
static int vendor_isp_get_iq(int item, IQT_DPC_PARAM *p)
{
    assert(item == IQT_ITEM_DPC_PARAM && p->id == g_thermal_pipeline_id);
    if (++get_count == fail_get) return -11;
    *p = hardware;
    if (get_count == mismatch) {
        if (bad_field == 0) p->dpc.table[1] ^= 1U;
        else if (bad_field == 1) p->dpc.enable ^= 1;
        else p->dpc.def_same_ch_only_en ^= 1;
    }
    return 0;
}
static int vendor_isp_set_iq(int item, IQT_DPC_PARAM *p)
{
    assert(item == IQT_ITEM_DPC_PARAM && p->id == g_thermal_pipeline_id && set_count < 5);
    assert(p->dpc.def_same_ch_only_en == 1);
    writes[set_count++] = *p;
    if (set_count == rollback_fail) return -44;
    /* Model a backend reporting failure after changing state. */
    hardware = *p;
    return set_count == fail_set ? -22 : 0;
}
static int same(const IQT_DPC_PARAM *a, const IQT_DPC_PARAM *b)
{
    return a->id == b->id && a->dpc.enable == b->dpc.enable &&
        a->dpc.def_same_ch_only_en == b->dpc.def_same_ch_only_en &&
        !memcmp(a->dpc.table, b->dpc.table, sizeof(a->dpc.table));
}
static void reset(int enabled)
{
    get_count = set_count = waits = fail_get = fail_set = mismatch = rollback_fail = 0;
    previous = (IQT_DPC_PARAM){.id=g_thermal_pipeline_id,
        .dpc={.enable=enabled, .def_same_ch_only_en=1, .table={0x00038002,0xffff}}};
    previous.dpc.table[4095] = 0xaabbccdd;
    hardware = previous;
}
static void save(const void *table, size_t size)
{
    FILE *fp = fopen(VENDOR_DPC_BIN_PATH, "wb");
    assert(fp && fwrite(table,1,size,fp)==size && !fclose(fp));
}
'''

MAIN = r'''
int main(void)
{
    unsigned char candidate[BPR_DPC_TABLE_BYTES+1] = {2,0x80,7,0,0xff,0xff};
    reset(1);
    assert(bpr_load_table()<0 && !get_count && !set_count);
    /* First boot without a calibration file keeps the ISP table and applies CFG. */
    for (int requested=0; requested<=1; ++requested) {
        reset(!requested);
        g_bpr_enabled = !requested;
        IQT_DPC_PARAM expected = previous;
        expected.dpc.enable = requested;
        assert(!bpr_apply_startup(requested) && same(&hardware,&expected));
        assert(g_bpr_enabled==requested && set_count==1 && get_count==2);
    }
    reset(1);
    save(candidate,sizeof(candidate));
    assert(bpr_load_table()<0 && !get_count && !set_count);
    save(candidate,BPR_DPC_TABLE_BYTES-1);
    assert(bpr_load_table()<0 && !get_count && !set_count);
    save(candidate+1,BPR_DPC_TABLE_BYTES);
    assert(bpr_load_table()<0 && !get_count && !set_count);
    assert(!bpr_apply_startup(0) && !hardware.dpc.enable && !g_bpr_enabled);
    assert(!memcmp(hardware.dpc.table,previous.dpc.table,BPR_DPC_TABLE_BYTES));
    save(candidate,BPR_DPC_TABLE_BYTES);
    /* Model capture initialization replacing the table and resetting the switch. */
    for (int on=0; on<=1; ++on) {
        for (int requested=0; requested<=1; ++requested) {
            reset(on);
            hardware.dpc.table[0] = 0xffff;
            g_bpr_enabled = !requested;
            IQT_DPC_PARAM expected = hardware;
            expected.dpc.enable = requested;
            memcpy(expected.dpc.table,candidate,BPR_DPC_TABLE_BYTES);
            assert(!bpr_apply_startup(requested) && same(&hardware,&expected));
            assert(g_bpr_enabled==requested && set_count==1U+on+requested);
            assert(get_count==2U+requested && !writes[on].dpc.enable);
            assert(!memcmp(writes[on].dpc.table,candidate,BPR_DPC_TABLE_BYTES));
            reset(on);
            mismatch=2U+requested;
            bad_field=1;
            g_bpr_enabled = !on;
            assert(bpr_apply_startup(requested)<0 && same(&hardware,&previous));
            assert(g_bpr_enabled==on);
        }
    }
    for (int on=0; on<=1; ++on) {
        reset(on);
        IQT_DPC_PARAM expected=previous;
        memcpy(expected.dpc.table,candidate,BPR_DPC_TABLE_BYTES);
        assert(!bpr_load_table() && same(&hardware,&expected));
        unsigned good_sets = on ? 3 : 1, good_gets = on ? 3 : 2;
        assert(set_count==good_sets && get_count==good_gets && waits==good_sets);
        if (on) {
            assert(!writes[0].dpc.enable && !writes[1].dpc.enable);
            assert(!memcmp(writes[0].dpc.table,previous.dpc.table,BPR_DPC_TABLE_BYTES));
            assert(!memcmp(writes[1].dpc.table,candidate,BPR_DPC_TABLE_BYTES));
        }
        for (unsigned step=1; step<=good_sets; ++step) {
            reset(on); fail_set=step;
            assert(bpr_load_table()==-22 && same(&hardware,&previous));
            assert(set_count==step+1 && same(&writes[set_count-1],&previous));
            if (on && step==1)
                assert(!memcmp(writes[0].dpc.table,previous.dpc.table,BPR_DPC_TABLE_BYTES));
        }
        for (unsigned step=1; step<=good_gets; ++step) {
            reset(on); fail_get=step;
            assert(bpr_load_table()==-11 && same(&hardware,&previous));
            if (step==1) assert(!set_count && !waits);
            else {
                assert(same(&writes[set_count-1],&previous));
                for (bad_field=0; bad_field<3; ++bad_field) {
                    reset(on); mismatch=step;
                    assert(bpr_load_table()<0 && same(&hardware,&previous));
                }
            }
        }
    }
    reset(1); fail_get=2; rollback_fail=3;
    assert(bpr_load_table()==-44 && same(&writes[2],&previous));
    puts("PASS: startup DPC after reset, CFG on/off, ISP fallback and final read-back");
    puts("PASS: DPC validation, enabled/disabled SET/GET counts, full rollback and rollback failure");
    return 0;
}
'''


def main():
    cc = shutil.which(os.environ.get("CC", "gcc"))
    assert cc
    env = dict(os.environ)
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env.get("PATH", "")
    source = (ROOT / "Correction/BPR/bpr.c").read_text(encoding="utf-8")
    liveview = (ROOT / "Pipeline/liveview.c").read_text(encoding="utf-8")
    start = liveview.index("static int liveview_start_pipeline(LIVEVIEW_CONTEXT *ctx)\n{")
    startup = liveview[start:liveview.index("static HD_RESULT liveview_stop_pipeline(", start)]
    assert "bpr_load_table(" not in startup and startup.count("bpr_apply_startup(") == 1
    assert (startup.index("ctx->cap_started = 1;") < startup.index("ctx->proc_started = 1;")
            < startup.index('app_config_get_int("bpr_correction", &bpr_enabled)')
            < startup.index("bpr_apply_startup(bpr_enabled)") < startup.index("uvc_output_start(")
            < startup.index("pthread_create(&stream[0].cap_thread_id"))
    start = source.index("static int dpc_write_verified(")
    end = source.index("static int dpc_make_output_dir(", start)
    with tempfile.TemporaryDirectory(prefix="bpr_reload_") as directory:
        tmp = Path(directory)
        unit = tmp / "reload.c"
        unit.write_text(STUBS + source[start:end] + MAIN, encoding="utf-8")
        exe = tmp / ("reload.exe" if os.name == "nt" else "reload")
        subprocess.run([cc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-I", str(ROOT), str(unit), "-o", str(exe)], env=env, check=True)
        subprocess.run([str(exe)], cwd=tmp, env=env, check=True)


if __name__ == "__main__":
    main()
