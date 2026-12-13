"""Exercise the complete palette module with page-aligned HDAL and synchronous IVE mocks."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]

STUBS = r'''
#include <assert.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>
#ifdef _WIN32
#define sysconf(key) 4096L
#endif
typedef uint8_t UINT8;
typedef uint32_t UINT32;
typedef int32_t INT32;
typedef uintptr_t UINTPTR, HD_COMMON_MEM_VB_BLK;
typedef int HD_RESULT;
#define HD_OK 0
#define HD_ERR_NG (-1)
#define HD_COMMON_MEM_VB_INVALID_BLK UINTPTR_MAX
#define HD_COMMON_MEM_COMMON_POOL 3
#define HD_COMMON_MEM_MEM_TYPE_CACHE 1
#define HD_VIDEO_PXLFMT_YUV420 15
#define DDR_ID0 0
#define LIB_IVE_OK 0
#define LIB_IVE_DATA_TYPE_U8C1 8
#define IVE_MAP_WIDTH_MIN 32
#define IVE_MAP_WIDTH_MAX 16383
#define IVE_MAP_HEIGHT_MIN 32
#define IVE_MAP_HEIGHT_MAX 8191
typedef struct {
    UINTPTR blk, phy_addr[2];
    UINT32 loff[2], pxlfmt;
    struct { UINT32 w,h; } dim;
} HD_VIDEO_FRAME;
typedef struct {
    UINT32 enDataType, u32Width, u32Height, u32Stride;
    UINTPTR u64Pa, u64Va;
} IVE_SRC_IMAGE_S, IVE_DST_IMAGE_S;
enum { W=640, H=480, PAGE=4096, AREA=W*H, YS=W+16, UVS=W+32,
       CHROMA=YS*H+320, SPLIT=CHROMA+PAGE*3, BYTES=SPLIT+UVS*(H/2)+PAGE };
static UINT8 pixels[BYTES], original[BYTES], expected[BYTES], table[256], y_out[AREA];
static UINTPTR base = 0x200000;
static int maps, unmaps, frame_syncs, lut_syncs, out_syncs, runs, releases;
static int fail_map, fail_unmap, fail_lut, fail_output, fail_frame_sync, fail_ive;
static void *mapped[2];
static unsigned lengths[2];
static UINTPTR hd_common_mem_get_block(int pool,UINT32 n,int ddr) {
    assert(pool==3 && ddr==0 && (n==256 || n==AREA));
    return n==256 ? (UINTPTR)table : (UINTPTR)y_out;
}
static UINTPTR hd_common_mem_blk2pa(UINTPTR block) {return block;}
static int hd_common_mem_release_block(UINTPTR block) {assert(block); ++releases; return 0;}
static void *hd_common_mem_mmap(int type,UINTPTR pa,UINT32 n) {
    assert(type==1 && n);
    if (pa==(UINTPTR)table || pa==(UINTPTR)y_out) return (void *)pa;
    assert(pa>=base && pa%PAGE==0 && pa-base+n<=BYTES && maps<2);
    lengths[maps]=n;
    mapped[maps]=pixels+(pa-base);
    if (++maps==fail_map) return (void *)-1;
    return mapped[maps-1];
}
static int hd_common_mem_munmap(void *va,UINT32 n) {
    if (va==table || va==y_out) return 0;
    int i=maps-unmaps-1-(maps==fail_map);
    assert(i>=0 && mapped[i]==va && n==lengths[i]);
    return ++unmaps==fail_unmap ? -1 : 0;
}
static int hd_common_mem_flush_cache(void *va,UINT32 n) {
    if (va==table) {
        assert(n==256); ++lut_syncs;
        if (fail_lut>0) { --fail_lut; return -7; }
        return 0;
    }
    if (va==y_out) { assert(n==AREA); ++out_syncs; return fail_output ? -7 : 0; }
    int i=va==mapped[0] ? 0 : 1;
    assert(i<maps && va==mapped[i] && n==lengths[i]);
    return ++frame_syncs==fail_frame_sync ? -7 : 0;
}
static int vendor_ive_init(void) {return 0;}
static int vendor_ive_uninit(void) {return 0;}
static int NVT_IVE_Map(UINT32 *handle,IVE_SRC_IMAGE_S *src,IVE_SRC_IMAGE_S *lut,
                       IVE_DST_IMAGE_S *dst,int sync) {
    assert(handle && sync && frame_syncs==maps && !unmaps);
    assert(src->u64Va==(UINTPTR)(pixels+(src->u64Pa-base)));
    assert(src->u32Width==W && src->u32Height==H && dst->u32Stride==W);
    assert((void *)lut->u64Va==table && (void *)dst->u64Va==y_out);
    ++runs;
    if (fail_ive) return -13;
    for (unsigned y=0;y<H;++y)
        for (unsigned x=0;x<W;++x)
            y_out[y*W+x]=table[((UINT8 *)src->u64Va)[y*src->u32Stride+x]];
    return 0;
}
#include "ISP/Pseudo/pseudo.c"
'''

MAIN = r'''
static HD_VIDEO_FRAME setup(unsigned y_off,unsigned uv_off,unsigned ys,unsigned uvs) {
    maps=unmaps=frame_syncs=out_syncs=lut_syncs=runs=0;
    fail_map=fail_unmap=fail_frame_sync=fail_output=fail_ive=fail_lut=0;
    memset(pixels,0xae,sizeof(pixels));
    for (unsigned y=0;y<H;++y)
        for (unsigned x=0;x<W;++x)
            pixels[y_off+y*ys+x]=(UINT8)(y*7+x);
    memcpy(original,pixels,sizeof(pixels));
    return (HD_VIDEO_FRAME){.blk=base,.phy_addr={base+y_off,base+uv_off},
        .loff={ys,uvs},.pxlfmt=HD_VIDEO_PXLFMT_YUV420,.dim={W,H}};
}
static void check(HD_VIDEO_FRAME frame,int count) {
    assert(PseudoColor_YUV420(&frame)==0);
    assert(maps==count && unmaps==count && frame_syncs==2*count && out_syncs==1 && runs==1);
    memcpy(expected,original,sizeof(expected));
    for (unsigned y=0;y<H;++y)
        for (unsigned x=0;x<W;++x) {
            unsigned pos=frame.phy_addr[0]-base+y*frame.loff[0]+x;
            UINT8 v=original[pos];
            expected[pos]=table[v];
            if (!((x|y)&1)) {
                unsigned uv=frame.phy_addr[1]-base+y/2*frame.loff[1]+x;
                expected[uv]=pseudo_u[v];
                expected[uv+1]=pseudo_v[v];
            }
        }
    assert(!memcmp(pixels,expected,sizeof(expected)));
}
int main(void) {
    assert(Pseudo_Init(AREA)==0 && !PseudoColor_YUV420(NULL) && !maps && !lut_syncs);
    assert(!pseudo_request_mode(PSEUDO_TYPE_RAINBOW));
    HD_VIDEO_FRAME f=setup(0,AREA,W,W);
    assert(!PseudoColor_YUV420(&f) && maps==1 && unmaps==1 && lengths[0]==AREA*3/2);
    assert(lut_syncs==1 && out_syncs==2 && frame_syncs==2 && runs==1);
    f=setup(64,CHROMA,YS,UVS); check(f,1);
    assert(!lut_syncs && lengths[0]==CHROMA+UVS*(H/2));
    assert(!pseudo_request_mode(PSEUDO_TYPE_HOT_IRON));
    f=setup(64,SPLIT,YS,UVS); f.blk=0; check(f,2);
    assert(lut_syncs==1 && pseudo_get_mode()==PSEUDO_TYPE_HOT_IRON);
    f=setup(AREA/2,0,W,W); check(f,1);
    for (int n=1;n<=2;++n) {
        f=setup(64,SPLIT,YS,UVS); fail_map=n;
        assert(PseudoColor_YUV420(&f)<0 && maps==n && unmaps==n-1 && !runs);
        f=setup(64,SPLIT,YS,UVS); fail_unmap=n;
        assert(PseudoColor_YUV420(&f)<0 && unmaps==2);
    }
    for (int n=1;n<=4;++n) {
        f=setup(64,SPLIT,YS,UVS); fail_frame_sync=n;
        assert(PseudoColor_YUV420(&f)<0 && maps==unmaps && runs==(n>2));
        if (n>2) assert(frame_syncs==4);
    }
    f=setup(64,CHROMA,YS,UVS); fail_ive=1;
    assert(PseudoColor_YUV420(&f)<0 && unmaps==1 && !memcmp(original,pixels,sizeof(pixels)));
    f=setup(64,CHROMA,YS,UVS); fail_output=1;
    assert(PseudoColor_YUV420(&f)<0 && unmaps==1 && !memcmp(original,pixels,sizeof(pixels)));
    f=setup(64,CHROMA,YS,UVS); f.loff[0]=UINT32_MAX;
    assert(PseudoColor_YUV420(&f)<0 && !maps);
    f.loff[0]=YS; f.loff[1]=UINT32_MAX;
    assert(PseudoColor_YUV420(&f)<0 && !maps);
    f.loff[1]=UVS; f.phy_addr[1]=UINTPTR_MAX-1;
    assert(PseudoColor_YUV420(&f)<0 && !maps);
    f.phy_addr[1]=f.phy_addr[0]+1;
    assert(PseudoColor_YUV420(&f)<0 && !maps);
    UINT8 saved[256]; memcpy(saved,table,sizeof(table));
    f=setup(64,CHROMA,YS,UVS); fail_lut=1;
    assert(!pseudo_request_mode(PSEUDO_TYPE_REVERSE));
    assert(PseudoColor_YUV420(&f)<0 && lut_syncs==2 && !maps && !memcmp(saved,table,sizeof(saved)));
    assert(pseudo_get_mode()==PSEUDO_TYPE_HOT_IRON);
    f=setup(64,CHROMA,YS,UVS); fail_lut=2;
    assert(!pseudo_request_mode(PSEUDO_TYPE_REVERSE));
    assert(PseudoColor_YUV420(&f)<0 && lut_syncs==2 && pseudo_get_mode()==PSEUDO_TYPE_NORMAL);
    assert(!PseudoColor_YUV420(&f) && !maps && !Pseudo_Uninit() && releases==2);
    puts("PASS: 640x480 YUV420 contiguous, padded, split and reversed planes, one LUT sync per build");
    puts("PASS: map, cache, IVE and unmap failures, overflow guards and palette rollback");
    return 0;
}
'''


def main():
    cc = shutil.which(os.environ.get("CC", "gcc"))
    assert cc
    env = dict(os.environ)
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env.get("PATH", "")
    with tempfile.TemporaryDirectory(prefix="pseudo_color_") as directory:
        tmp = Path(directory)
        (tmp / "libive").mkdir()
        (tmp / "libive/libive.h").touch()
        (tmp / "hdal.h").touch()
        unit = tmp / "pseudo_test.c"
        unit.write_text(STUBS + MAIN, encoding="utf-8")
        exe = tmp / ("pseudo.exe" if os.name == "nt" else "pseudo")
        subprocess.run([cc, "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror", "-pthread",
                        "-I", str(tmp), "-I", str(ROOT), str(unit), "-o", str(exe)], env=env, check=True)
        subprocess.run([str(exe)], cwd=tmp, env=env, check=True)


if __name__ == "__main__":
    main()
