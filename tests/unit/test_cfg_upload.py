"""Actual staged CFG receiver and atomic storage, using a temp target and APP adapter."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
HARNESS = r'''
#define _GNU_SOURCE
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include "Control/VirtualCOM/cfg_upload.h"
#include "Control/VirtualCOM/vcom_protocol.h"
#include "Config/config_file.h"
#include "Config/hardware_config.h"
#include "Correction/BPR/bpr.h"
#include "Correction/FFC/ffc_files.h"
#include "Correction/NUC/nuc_files.h"
#include "Correction/TDC/tdc_files.h"
static const char *app_target;
static unsigned nuc_calls;
const char *app_config_path(void) {return app_target;}
int app_config_install_file(const char *temporary) {return config_file_commit(temporary,app_target);}
const char *liveview_install_tdc_table(const char *temporary, int sensor)
{ return config_file_commit(temporary, sensor ? TDC_FILE_DCC : TDC_FILE_LC) ? "TDC_SAVE_FAILED" : NULL; }
static void chunks(const char *data,uint32_t size,uint32_t id)
{
    char hex[CFG_UPLOAD_CHUNK*2+1];uint32_t sequence=0;
    for(uint32_t offset=0;offset<size;) {
        uint32_t n=size-offset;if(n>CFG_UPLOAD_CHUNK)n=CFG_UPLOAD_CHUNK;
        for(uint32_t i=0;i<n;++i)snprintf(hex+i*2,3,"%02x",(unsigned char)data[offset+i]);
        assert(!cfg_upload_data(id,sequence++,hex,7));offset+=n;
    }
}
static void equals(const char *path,const char *text,size_t size)
{
    FILE *file=fopen(path,"rb");assert(file);char buffer[BPR_DPC_TABLE_BYTES];
    assert(size<=sizeof(buffer));
    assert(fread(buffer,1,size,file)==size && fgetc(file)==EOF && !ferror(file));
    fclose(file);assert(!memcmp(buffer,text,size));
}
static void check_download(const char *kind, const char *expected, uint32_t size)
{
    assert(!file_download_begin(kind,7,40));
    assert(cfg_upload_info()->downloading && cfg_upload_info()->size==size);
    char hex[2U*FILE_DOWNLOAD_CHUNK+1U];
    const char digits[]="0123456789abcdef";
    for (uint32_t offset=0,sequence=0; offset<size; ++sequence) {
        uint32_t n=size-offset;
        if (n>FILE_DOWNLOAD_CHUNK) n=FILE_DOWNLOAD_CHUNK;
        assert(!file_download_read(40,sequence,7,hex));
        assert(strlen(hex)==2U*n);
        for (uint32_t i=0;i<n;++i) {
            unsigned char byte=(unsigned char)expected[offset+i];
            assert(hex[2U*i]==digits[byte>>4] && hex[2U*i+1U]==digits[byte&15U]);
        }
        offset+=n;
    }
    assert(cfg_upload_info()->crc==vcom_crc32(0,expected,size));
    assert(!file_download_end(40,7) && !cfg_upload_active());
}
const char *ffc_install_shading_file(const char *path)
{ return config_file_commit(path, FFC_SHADING_PATH) ? "FFC_SHADING_SAVE_FAILED" : NULL; }
static int phase;
int nuc_calibration_phase(void) { return phase; }
const char *nuc_install_calibration_bundle(const char *path)
{
    (void)path;
    assert(0 && "corrupt or cancelled joint upload must not reach installation");
    return NULL;
}
const char *nuc_install_table_pair(const char *path, int activate)
{
    assert(!activate);
    FILE *file=fopen(path,"rb");assert(file);
    assert(fgetc(file)==128 && fgetc(file)==0);
    assert(fseek(file,NUC_TABLE_BYTES,SEEK_SET)==0);
    assert(fgetc(file)==0xff && fgetc(file)==0xff);
    assert(fseek(file,0,SEEK_END)==0 && ftell(file)==2U*NUC_TABLE_BYTES);
    fclose(file);++nuc_calls;
    return NULL;
}
int main(int argc,char **argv)
{
    assert(argc==2);app_target=argv[1];
    const char old[]="\xef\xbb\xbf[INFO]\r\nsensor=atto640\r\n";
    char legacy[512];
    snprintf(legacy,sizeof(legacy),"%s.legacy",THERMAL_ISP_CONFIG_PATH);
    assert(config_file_copy_if_missing(legacy,THERMAL_ISP_CONFIG_PATH)==0);
    FILE *f=fopen(legacy,"wb");assert(f);fwrite(old,1,sizeof(old)-1,f);fclose(f);
    assert(config_file_copy_if_missing(legacy,THERMAL_ISP_CONFIG_PATH)==1);
    equals(THERMAL_ISP_CONFIG_PATH,old,sizeof(old)-1);
    check_download("isp_cfg",old,sizeof(old)-1);
    char data[1300]="\xef\xbb\xbf[INFO]\r\nsensor=atto640\r\n[GAMMA]\r\nenable=0\r\n# ";
    size_t prefix=strlen(data);memset(data+prefix,'x',sizeof(data)-prefix-2);data[sizeof(data)-2]='\n';data[sizeof(data)-1]=0;
    uint32_t size=(uint32_t)strlen(data),crc=vcom_crc32(0,data,size);
    assert(cfg_upload_begin("../escape",size,crc,7,1));
    assert(cfg_upload_begin("isp_cfg",CFG_UPLOAD_MAX+1,0,7,1));
    assert(!cfg_upload_begin("isp_cfg",size,crc,7,1));
    assert(cfg_upload_begin("app_cfg",size,crc,7,2));
    chunks(data,size,1);assert(cfg_upload_info()->received==size);
    assert(!cfg_upload_end(1,7,0) && !cfg_upload_active());equals(THERMAL_ISP_CONFIG_PATH,data,size);
    char backup[512];snprintf(backup,sizeof(backup),"%s.bak",THERMAL_ISP_CONFIG_PATH);equals(backup,old,sizeof(old)-1);
    assert(!cfg_upload_begin("isp_cfg",size,crc^1U,7,2));chunks(data,size,2);
    assert(cfg_upload_end(2,7,0) && !cfg_upload_active());equals(THERMAL_ISP_CONFIG_PATH,data,size);
    assert(!cfg_upload_begin("isp_cfg",size,crc,7,3));assert(cfg_upload_end(3,7,0) && !cfg_upload_active());
    assert(!cfg_upload_begin("isp_cfg",size,crc,7,4));assert(cfg_upload_data(4,1,"6162",7) && !cfg_upload_active());
    assert(!cfg_upload_begin("isp_cfg",size,crc,7,5));assert(cfg_upload_data(5,0,"zz",7) && !cfg_upload_active());
    assert(!cfg_upload_begin("isp_cfg",size,crc,7,6));assert(!cfg_upload_data(6,0,"610062",7));
    assert(cfg_upload_end(6,7,0) && !cfg_upload_active()); /* Incomplete length, regardless of byte values. */
    assert(!cfg_upload_begin("isp_cfg",size,crc,7,7));assert(cfg_upload_data(8,0,"6162",7));assert(cfg_upload_active());
    assert(cfg_upload_expire(8) && !cfg_upload_active());
    assert(!cfg_upload_begin("isp_cfg",size,crc,7,8));cfg_upload_abort();assert(!cfg_upload_active());
    assert(!cfg_upload_begin("isp_cfg",size,crc,7,10));
    struct timespec pause={1,200000000};nanosleep(&pause,NULL);
    assert(cfg_upload_expire(7) && !cfg_upload_active());
    assert(config_file_copy_if_missing(legacy,THERMAL_ISP_CONFIG_PATH)==0);
    equals(THERMAL_ISP_CONFIG_PATH,data,size);equals(backup,old,sizeof(old)-1);
    equals(legacy,old,sizeof(old)-1);
    const char opaque[]={0,'\r','\n',1,(char)0xfe};
    assert(!cfg_upload_begin("isp_cfg",sizeof(opaque),vcom_crc32(0,opaque,sizeof(opaque)),7,11));
    chunks(opaque,sizeof(opaque),11);assert(!cfg_upload_end(11,7,0));
    equals(THERMAL_ISP_CONFIG_PATH,opaque,sizeof(opaque));equals(backup,data,size);
    char dpc[BPR_DPC_TABLE_BYTES]={2,(char)0x80,3,0,5,0,(char)0xff,(char)0xff};
    char previous[BPR_DPC_TABLE_BYTES]={(char)0xff,(char)0xff};
    f=fopen(BPR_DPC_PATH,"wb");assert(f);assert(fwrite(previous,1,sizeof(previous),f)==sizeof(previous));fclose(f);
    snprintf(backup,sizeof(backup),"%s.bak",BPR_DPC_PATH);
    assert(!strcmp(cfg_upload_begin("dpc",sizeof(dpc)-1,0,7,12),"UPLOAD_SIZE_REJECTED"));
    assert(!cfg_upload_begin("dpc",sizeof(dpc),vcom_crc32(0,dpc,sizeof(dpc)),7,12));
    chunks(dpc,sizeof(dpc),12);assert(!cfg_upload_end(12,7,0));
    equals(BPR_DPC_PATH,dpc,sizeof(dpc));equals(backup,previous,sizeof(previous));
    static char pair[2U*NUC_TABLE_BYTES];
    pair[0]=(char)128;pair[NUC_TABLE_BYTES]=pair[NUC_TABLE_BYTES+1]=(char)0xff;
    assert(!strcmp(cfg_upload_begin("nuc_kb",sizeof(pair),0,7,14),"UNSUPPORTED_FILE_TYPE"));
    assert(!strcmp(cfg_upload_begin("nuc_kb_x8",NUC_TABLE_BYTES,0,7,14),"UPLOAD_SIZE_REJECTED"));
    assert(!cfg_upload_begin("nuc_kb_x8",sizeof(pair),vcom_crc32(0,pair,sizeof(pair)),7,14));
    chunks(pair,sizeof(pair),14);assert(!cfg_upload_end(14,7,0) && nuc_calls==1);
    assert(!cfg_upload_begin("nuc_kb_x8",sizeof(pair),0,7,15));
    assert(cfg_upload_end(15,7,0) && nuc_calls==1);
    f=fopen(app_target,"wb");assert(f);fwrite(opaque,1,sizeof(opaque),f);fclose(f);
    check_download("app_cfg",opaque,sizeof(opaque));
    check_download("isp_cfg",opaque,sizeof(opaque));
    check_download("dpc",dpc,sizeof(dpc));
    assert(!strcmp(file_download_begin("nuc_kb_x8",7,41),"DOWNLOAD_FILE_MISSING_OR_UNREADABLE"));
    f=fopen(NUC_DIR "/K_q7.bin","wb");assert(f);fwrite(pair,1,NUC_TABLE_BYTES,f);fclose(f);
    f=fopen(NUC_DIR "/B_x8.bin","wb");assert(f);fwrite(pair+NUC_TABLE_BYTES,1,NUC_TABLE_BYTES,f);fclose(f);
    check_download("nuc_kb_x8",pair,sizeof(pair));
    static char bundle[2U*NUC_TABLE_BYTES+BPR_DPC_TABLE_BYTES];
    memcpy(bundle,pair,sizeof(pair));
    memcpy(bundle+sizeof(pair),dpc,sizeof(dpc));
    assert(!strcmp(file_download_begin("nuc_kb_bpr",7,51),"UNSUPPORTED_FILE_TYPE"));
    assert(!strcmp(cfg_upload_begin("nuc_kb_bpr",sizeof(bundle),0,7,51),"NUC_WRONG_PHASE"));
    phase=NUC_WAIT_PAIR;
    assert(!strcmp(cfg_upload_begin("nuc_kb_bpr",sizeof(pair),0,7,51),"UPLOAD_SIZE_REJECTED"));
    assert(!cfg_upload_begin("nuc_kb_bpr",sizeof(bundle),vcom_crc32(0,bundle,sizeof(bundle))^1U,7,51));
    chunks(bundle,sizeof(bundle),51);
    assert(!strcmp(cfg_upload_end(51,7,1),"UPLOAD_LENGTH_OR_CRC"));
    assert(!cfg_upload_begin("nuc_kb_bpr",sizeof(bundle),0,7,52));
    chunks(bundle,256,52);
    cfg_upload_abort();
    assert(!cfg_upload_active());
    check_download("nuc_kb_x8",pair,sizeof(pair));
    equals(BPR_DPC_PATH,dpc,sizeof(dpc));
    phase=NUC_IDLE;
    puts("PASS: joint calibration rejects wrong phase, short payload, CRC damage and abort");
    static char shading[FFC_SHADING_FILE_BYTES] = {'F','F','C','S'};
    assert(!strcmp(cfg_upload_begin("ffc_shading",sizeof(shading)-1,0,7,46),"UPLOAD_SIZE_REJECTED"));
    assert(!cfg_upload_begin("ffc_shading",sizeof(shading),vcom_crc32(0,shading,sizeof(shading)),7,46));
    chunks(shading,sizeof(shading),46);
    assert(!cfg_upload_end(46,7,0));
    check_download("ffc_shading",shading,sizeof(shading));
    static char slopes[TDC_TABLE_BYTES];
    slopes[2]=(char)0x80;slopes[3]=0x3f;
    assert(!strcmp(cfg_upload_begin("tdc_lens",sizeof(slopes)-1,0,7,47),"UPLOAD_SIZE_REJECTED"));
    assert(!cfg_upload_begin("tdc_sensor",sizeof(slopes),vcom_crc32(0,slopes,sizeof(slopes)),7,47));
    chunks(slopes,sizeof(slopes),47);
    assert(!cfg_upload_end(47,7,0));
    check_download("tdc_sensor",slopes,sizeof(slopes));
    assert(!file_download_begin("dpc",7,42));
    assert(cfg_upload_begin("dpc",sizeof(dpc),0,7,43));
    assert(cfg_upload_end(42,7,0));
    char block[2U*FILE_DOWNLOAD_CHUNK+1U];
    assert(!strcmp(file_download_read(42,1,7,block),"DOWNLOAD_SEQUENCE_OR_SIZE"));
    assert(!cfg_upload_active());
    assert(!file_download_begin("dpc",7,43));
    assert(cfg_upload_expire(8) && !cfg_upload_active());
    equals(BPR_DPC_PATH,dpc,sizeof(dpc));
    char malformed[BPR_DPC_TABLE_BYTES];memcpy(malformed,dpc,sizeof(dpc));malformed[4]=3;
    assert(!cfg_upload_begin("dpc",sizeof(malformed),vcom_crc32(0,malformed,sizeof(malformed)),7,13));
    chunks(malformed,sizeof(malformed),13);
    assert(!strcmp(cfg_upload_end(13,7,0),"DPC_FORMAT_REJECTED") && !cfg_upload_active());
    equals(BPR_DPC_PATH,dpc,sizeof(dpc));equals(backup,previous,sizeof(previous));
    puts("PASS: ISP legacy migration, byte-exact download and updated target takes precedence");
    puts("PASS: ISP multi-chunk/BOM/CRLF byte parity and previous CFG backup");
    puts("PASS: byte-transparent payload, size/type/CRC/sequence/session checks and abort/idle cleanup");
    puts("PASS: DPC size, byte-for-byte upload, backup and rejection of malformed SIE");
    puts("PASS: complete K/B payload required before committing NUC tables");
    puts("PASS: byte-exact transfers of CFG, DPC, NUC K/B, FFC Shading and TDC");
}
'''


def main():
    compiler = shutil.which(os.environ.get("CC", "gcc"))
    assert compiler
    env = dict(os.environ)
    env["PATH"] = str(Path(compiler).parent) + os.pathsep + env.get("PATH", "")
    with tempfile.TemporaryDirectory(prefix="cfg_upload_") as name:
        tmp = Path(name)
        unit, exe = tmp / "test.c", tmp / "test.exe"
        unit.write_text(HARNESS, encoding="utf-8")
        subprocess.run([compiler, "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror", "-DCFG_UPLOAD_TIMEOUT_SEC=1",
                        f'-DTHERMAL_ISP_CONFIG_PATH="{tmp.as_posix()}/isp.cfg"',
                        f'-DBPR_DPC_PATH="{tmp.as_posix()}/dpc_table.bin"',
                        f'-DFFC_SHADING_DIR="{tmp.as_posix()}"',
                        f'-DNUC_DIR="{tmp.as_posix()}/nuc"', f'-DTDC_DIR="{tmp.as_posix()}"',
                        "-I", str(ROOT), str(unit),
                        str(ROOT / "Control/VirtualCOM/cfg_upload.c"), str(ROOT / "Control/VirtualCOM/vcom_protocol.c"),
                        str(ROOT / "Config/config_file.c"), "-o", str(exe)], env=env, check=True)
        subprocess.run([str(exe), (tmp / "app.cfg").as_posix()], env=env, check=True, timeout=10)
        assert not list(tmp.glob("*.upload.*"))
        assert not list(tmp.glob("*.bak.new"))


if __name__ == "__main__":
    main()
