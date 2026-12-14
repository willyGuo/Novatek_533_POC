"""Run the CPU repair plan and VCAP mapping with simulated ISP and DMA."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

from test_raw_capture_pipeline import PREFIX, ROOT, section

ISP = r"""
#include "Correction/BPR/bpr.h"
#define IQT_ITEM_DPC_PARAM 37
typedef struct {
    unsigned id;
    struct { int enable; unsigned table[4096]; } dpc;
} IQT_DPC_PARAM;
static const unsigned g_thermal_pipeline_id = 2;
static int isp, writes, fail_get, fail_set, ignore_set;
static int vendor_isp_get_iq(int item, IQT_DPC_PARAM *p)
{
    assert(item == IQT_ITEM_DPC_PARAM && p->id == 2);
    p->dpc.enable = isp;
    return fail_get ? -1 : 0;
}
static int vendor_isp_set_iq(int item, IQT_DPC_PARAM *p)
{
    assert(item == IQT_ITEM_DPC_PARAM && p->id == 2 && !p->dpc.enable);
    ++writes;
    if (!ignore_set) isp = 0;
    return fail_set ? -1 : 0;
}
"""

MAIN = r"""
static void save(const void *table, size_t size)
{
    FILE *fp = fopen(BPR_DPC_PATH, "wb");
    assert(fp && fwrite(table,1,size,fp)==size && !fclose(fp));
}

static uint16_t table[BPR_DPC_TABLE_BYTES/2+1] = {
    0x8000,0,1, 0x8001,0,1, 0x8005,5,6, 0x8073,180, 0x81df,639, 0xffff
};
static uint16_t image[480][644];
static uint16_t packed[480][640];

int main(void)
{
    assert(!bpr_disable_isp() && !writes);
    isp=1; fail_get=1; assert(bpr_disable_isp()<0 && !writes);
    fail_get=0; ignore_set=1; assert(bpr_disable_isp()<0);
    ignore_set=0; fail_set=1; assert(bpr_disable_isp()<0);
    fail_set=0; isp=1; assert(!bpr_disable_isp() && !isp);
    int initial_writes=writes;
    assert(bpr_load_table()<0 && !bpr_cpu_active());
    save(table,sizeof(table)); assert(bpr_load_table()<0);
    save(table,12); assert(bpr_load_table()<0);
    save(table,BPR_DPC_TABLE_BYTES);
    assert(!bpr_load_table() && bpr_cpu_active());
    assert(!bpr_set_enabled(0) && !bpr_cpu_active());
    assert(!bpr_set_enabled(1) && bpr_cpu_active());
    for (unsigned i=0;i<3;i++) {
        uint16_t invalid[BPR_DPC_TABLE_BYTES/2] = {0x8000,1,1,0xffff};
        if (i==1) { invalid[0]=0x81e0; invalid[2]=0xffff; }
        if (i==2) { invalid[1]=640; invalid[2]=0xffff; }
        save(invalid,sizeof(invalid));
        assert(bpr_load_table()<0 && bpr_cpu_active()); /* old plan still valid */
    }
    for (unsigned y=0;y<480;y++)
        for (unsigned x=0;x<644;x++) image[y][x]=x<640?1200:0xaaaa;
    image[115][179]=1000; image[115][181]=1003;
    image[115][180]=image[479][639]=4095;
    image[0][0]=image[0][1]=image[1][0]=image[1][1]=4095;
    image[5][5]=image[5][6]=4095;
    image[4][5]=1100;
    VIDEO_LIVEVIEW stream={0};
    HD_VIDEO_FRAME frame={0};
    frame.dim.w=640; frame.dim.h=480; frame.loff[0]=sizeof(image[0]);
    frame.phy_addr[0]=(UINTPTR)image; frame.blk=frame.phy_addr[0];
    fail_map=1;
    assert(liveview_apply_bpr(&stream,&frame)!=HD_OK && image[115][180]==4095);
    fail_map=0;
    assert(liveview_apply_bpr(&stream,&frame)==HD_OK);
    assert(!stream.raw_read_map_va && unmaps==1 && !from_device && !to_device);
    assert(image[115][180]==1002 && image[479][639]==1200);
    assert(image[0][0]==1200 && image[0][1]==1200 && image[1][0]==1200 && image[1][1]==1200);
    assert(image[5][5]==1150 && image[5][6]==1200);
    for (unsigned y=0;y<480;y++)
        for (unsigned x=640;x<644;x++) assert(image[y][x]==0xaaaa);
    assert(!copy_active_raw_frame(&stream,&frame,(unsigned char*)packed,sizeof(packed)));
    assert(packed[115][180]==1002 && from_device==1);
    frame.loff[0]=100;
    assert(liveview_apply_bpr(&stream,&frame)!=HD_OK);
    frame.loff[0]=644;
    fail_unmap=1;
    assert(liveview_apply_bpr(&stream,&frame)!=HD_OK && stream.raw_read_map_va);
    fail_unmap=0;
    assert(!raw_cpu_unmap(&stream));
    /* Maximum supported cluster. All sources must be outside the mask. */
    unsigned n=0;
    for (unsigned y=0;y<7;y++) {
        table[n++]=0x8000|y;
        for (unsigned x=0;x<585;x++) {
            table[n++]=x;
            image[y][x]=4095;
        }
    }
    table[n++]=0xffff; table[n]=0;
    save(table,BPR_DPC_TABLE_BYTES);
    assert(!bpr_load_table() && !liveview_apply_bpr(&stream,&frame));
    for (unsigned y=0;y<7;y++)
        for (unsigned x=0;x<585;x++) assert(image[y][x]==1200);
    table[0]=0xffff; table[1]=0;
    save(table,BPR_DPC_TABLE_BYTES);
    assert(!bpr_load_table() && !bpr_cpu_active());
    bpr_clear_table();
    assert(!isp && writes==initial_writes);
    puts("PASS: CPU DPC, ISP bypass, bounds, reload, padded RAW, isolated and clustered points");
    return 0;
}
"""


def main():
    cc = shutil.which(os.environ.get("CC", "gcc"))
    assert cc
    env = dict(os.environ)
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env.get("PATH", "")
    source = (ROOT / "Correction/BPR/bpr.c").read_text(encoding="utf-8")
    live = (ROOT / "Pipeline/liveview.c").read_text(encoding="utf-8")
    startup = section(live, "static int liveview_start_pipeline(LIVEVIEW_CONTEXT *ctx)\n{",
                      "static HD_RESULT liveview_stop_pipeline(")
    assert (startup.index("IQT_ITEM_RLD_CONFIG") < startup.index("bpr_disable_isp()")
            < startup.index("bpr_load_table()") < startup.index("app_config_load(")
            < startup.index("hd_videocap_start(") < startup.index("hd_videoproc_start(")
            < startup.rindex("bpr_disable_isp()") < startup.index("uvc_output_start("))
    preview = live[live.index("/* Returns whether this frame was submitted"):]
    assert (preview.index("liveview_apply_bpr(") < preview.index("liveview_service_raw_copy(")
            < preview.index("tdc_apply(") < preview.index("nuc_apply("))
    ffc = live[live.index("/* Caller holds correction lock so both sets"):]
    assert ffc.index("liveview_apply_bpr(") < ffc.index("tdc_apply(") < ffc.index("nuc_apply(")
    prefix = PREFIX[:PREFIX.index("static int to_device, fault_stops;")]
    prefix += "static int to_device; static void *to_device_buffer;\n"
    prefix += section(PREFIX,"static UINTPTR hd_common_mem_blk2pa(", "static void liveview_request_fault_stop(")
    prefix += section(PREFIX,"static int hd_common_mem_munmap(", "static UINT64 liveview_get_time_ms(")
    prefix = prefix.replace("RAW_SIZE_W 7U", "RAW_SIZE_W 640U").replace("RAW_SIZE_H 5U", "RAW_SIZE_H 480U")
    prefix = prefix.replace("(void)type;", "assert(type==(maps==2 ? HD_COMMON_MEM_MEM_TYPE_CACHE : HD_COMMON_MEM_MEM_TYPE_NONCACHE));")
    driver = section(source, "int bpr_disable_isp(", "static int dpc_make_output_dir(")
    mapping = section(live, "typedef struct {\n\tconst uint16_t *data;", "static int snapshot_get_next_id(")
    with tempfile.TemporaryDirectory(prefix="bpr_reload_") as directory:
        tmp = Path(directory)
        unit = tmp / "reload.c"
        unit.write_text(prefix + ISP + driver + mapping + MAIN, encoding="utf-8")
        exe = tmp / ("reload.exe" if os.name == "nt" else "reload")
        subprocess.run([cc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-pthread",
                        '-DBPR_DPC_PATH="table.bin"', "-I", str(ROOT), str(unit), str(ROOT/"Correction/BPR/bpr_cpu.c"),
                        "-o", str(exe)], env=env, check=True)
        subprocess.run([str(exe)], cwd=tmp, env=env, check=True, timeout=10)


if __name__ == "__main__":
    main()
