"""Verify the two mirror buffers, their SDK leases and Stop retries."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
HDAL = r"""
#ifndef VPE_TEST_HDAL
#define VPE_TEST_HDAL
#include <stdint.h>
typedef unsigned UINT32;
typedef unsigned HD_PATH_ID;
typedef unsigned HD_COMMON_MEM_VB_BLK;
typedef int INT32;
typedef int HD_RESULT;
typedef struct {
    UINT32 sign, blk, reserved[2];
    uintptr_t phy_addr[2];
    uint64_t timestamp;
} HD_VIDEO_FRAME;
#define HD_OK 0
#define HD_ERR_NG (-1)
#define HD_COMMON_MEM_COMMON_POOL 1U
#define HD_COMMON_MEM_VB_INVALID_BLK UINT32_MAX
#define DDR_ID0 0U
#define MAKEFOURCC(a,b,c,d) ((a)|((b)<<8)|((c)<<16)|((d)<<24))
#endif
"""

SDK_MOCK = r"""
#include <assert.h>
#include <stdio.h>
#include "ISP/VPE/vpe_mirror.h"
#include "Pipeline/Buffer/frame_lease.h"

static unsigned borrowed, returned, allocated;
static HD_VIDEO_FRAME vpe_descriptor;
static HD_COMMON_MEM_VB_BLK jpeg_block;
static int vpe_owns;
static int push_error, pull_error, release_error, stop_error, close_error, pool_release_error;
static int alias_output;

static HD_COMMON_MEM_VB_BLK hd_common_mem_get_block(unsigned pool, unsigned size, unsigned ddr)
{
    assert(pool == HD_COMMON_MEM_COMMON_POOL && size == 64 && ddr == DDR_ID0);
    unsigned index = allocated & 1U;
    assert(!(allocated & (1U << index)));
    allocated |= 1U << index;
    ++borrowed;
    return 9U + index;
}
static HD_RESULT hd_common_mem_release_block(HD_COMMON_MEM_VB_BLK block)
{
    assert(block == 9 || block == 10);
    assert(!vpe_owns && jpeg_block != block && (allocated & (1U << (block-9))));
    if (pool_release_error) return pool_release_error;
    allocated &= ~(1U << (block-9));
    ++returned;
    return HD_OK;
}
static HD_RESULT hd_videoproc_push_in_buf(HD_PATH_ID path, HD_VIDEO_FRAME *in,
    HD_VIDEO_FRAME *out, int wait_ms)
{
    assert(path == 1 && in && out->reserved[0] == 64 && !wait_ms);
    assert((out->blk == 9 || out->blk == 10) && jpeg_block != out->blk && !vpe_owns);
    vpe_descriptor = *in;
    if (!alias_output) {
        vpe_descriptor.blk = out->blk;
        vpe_descriptor.phy_addr[0] = 1000U * out->blk;
        vpe_descriptor.phy_addr[1] = 1000U * out->blk + 64;
    }
    /* A failed call can still leave a VPE operation to stop. */
    vpe_owns = 1;
    return push_error;
}
static HD_RESULT hd_videoproc_pull_out_buf(HD_PATH_ID path, HD_VIDEO_FRAME *out, INT32 timeout)
{
    assert(path == 1 && timeout == 1000 && vpe_owns);
    if (pull_error) return pull_error;
    *out = vpe_descriptor;
    return HD_OK;
}
static HD_RESULT hd_videoproc_release_out_buf(HD_PATH_ID path, HD_VIDEO_FRAME *out)
{
    assert(path == 1 && vpe_owns && jpeg_block != out->blk);
    assert(out->blk == vpe_descriptor.blk && out->timestamp == vpe_descriptor.timestamp);
    assert(out->phy_addr[0] == vpe_descriptor.phy_addr[0]);
    if (release_error) {
        out->blk = 0;
        out->timestamp = 0;
        return release_error;
    }
    vpe_owns = 0;
    return HD_OK;
}
static HD_RESULT hd_videoproc_stop(HD_PATH_ID path)
{
    assert(path == 1 && !jpeg_block);
    if (stop_error) return stop_error;
    vpe_owns = 0;
    return HD_OK;
}
static HD_RESULT hd_videoproc_close(HD_PATH_ID path)
{
    assert((path == 1 || path == 2) && !vpe_owns);
    return close_error;
}
static HD_RESULT vendor_vpe_uninit(void) { return HD_OK; }
"""

CASES = r"""
static void open_session(void)
{
    assert(!allocated && borrowed == returned && !jpeg_block);
    for (unsigned i = 0; i < VPE_MIRROR_BUFFER_COUNT; ++i)
        assert(!output_slots[i].reserved && !output_slots[i].block);
    path = 1;
    control = 2;
    vendor_ready = started = 1;
    output_size = 64;
}

int main(void)
{
    HD_VIDEO_FRAME in = {.blk=1, .phy_addr={64,128}};
    HD_VIDEO_FRAME *pending = NULL, *out;
    int separate;
    open_session();
    for (unsigned i = 0; i < 200; ++i) {
        in.timestamp = i + 1U;
        assert(vpe_mirror_process(&in, &out, &separate) == HD_OK && separate && !vpe_owns);
        assert(out->timestamp == in.timestamp && (allocated & (1U << (out->blk-9))));
        if (pending) {
            HD_VIDEO_FRAME *unexpected;
            assert(pending != out && jpeg_block == pending->blk && pending->timestamp == i);
            assert(vpe_mirror_process(&in, &unexpected, &separate) == HD_ERR_NG);
            jpeg_block = 0;
            assert(vpe_mirror_release(pending) == HD_OK);
        }
        pending = out;
        jpeg_block = out->blk;
    }
    jpeg_block = 0;
    assert(vpe_mirror_release(pending) == HD_OK);
    assert(borrowed == 2 && returned == 0);
    assert(vpe_mirror_stop() == HD_OK && returned == 2);
    puts("PASS: 200 overlapping frames use two app blocks and return each VPE descriptor before JPEG");

    open_session();
    alias_output = 1;
    assert(vpe_mirror_process(&in, &out, &separate) == HD_OK && !separate && vpe_owns);
    assert(vpe_mirror_process(&in, &pending, &separate) == HD_ERR_NG);
    assert(vpe_mirror_release(out) == HD_OK && !vpe_owns);
    assert(vpe_mirror_stop() == HD_OK && returned == 3);
    alias_output = 0;
    puts("PASS: an aliased VPE output keeps its SDK descriptor until the caller releases it");

    open_session();
    assert(vpe_mirror_process(&in, &out, &separate) == HD_OK && separate);
    jpeg_block = out->blk;
    push_error = -9;
    assert(vpe_mirror_process(&in, &pending, &separate) == -9 && vpe_owns);
    assert(vpe_mirror_process(&in, &pending, &separate) == HD_ERR_NG);
    assert(allocated == 3 && returned == 3);
    jpeg_block = 0; /* Simulate confirmed encoder Stop. */
    assert(vpe_mirror_stop() == HD_OK && returned == 5);
    push_error = 0;
    puts("PASS: a failed second VPE push retains both blocks until Stop");

    open_session();
    pull_error = -8;
    assert(vpe_mirror_process(&in, &out, &separate) == -8 && vpe_owns);
    assert(vpe_mirror_process(&in, &out, &separate) == HD_ERR_NG);
    stop_error = -6;
    assert(vpe_mirror_stop() == -6 && allocated && returned == 5);
    stop_error = pull_error = 0;
    close_error = -4;
    assert(vpe_mirror_stop() == -4 && !started && path && allocated);
    close_error = 0;
    pool_release_error = -5;
    assert(vpe_mirror_stop() == -5 && !vpe_owns && !path && allocated);
    pool_release_error = 0;
    assert(vpe_mirror_stop() == HD_OK && returned == 6 && !allocated);

    open_session();
    release_error = -7;
    assert(vpe_mirror_process(&in, &out, &separate) == -7);
    assert(vpe_mirror_process(&in, &out, &separate) == HD_ERR_NG);
    assert(vpe_owns && allocated);
    release_error = 0;
    assert(vpe_mirror_stop() == HD_OK && returned == 7 && borrowed == returned);
    puts("PASS: failed pull, descriptor release, path stop/close and pool return preserve ownership for retry");
    open_session();
    assert(vpe_mirror_process(&in, &out, &separate) == HD_OK && separate);
    jpeg_block = out->blk;
    assert(allocated && borrowed == returned + 1);
    jpeg_block = 0;
    assert(vpe_mirror_release(out)==HD_OK && allocated && borrowed==returned+1);
    assert(vpe_mirror_process(&in, &out, &separate) == HD_OK && separate);
    assert(vpe_mirror_release(out)==HD_OK && allocated && borrowed==returned+1);
    pool_release_error=-5;
    assert(vpe_mirror_stop()==-5 && allocated);
    pool_release_error=0;
    assert(vpe_mirror_stop()==HD_OK && !allocated && borrowed==returned);
    puts("PASS: mirror slots are reusable after JPEG and released on Stop, including retry");
}
"""


def main():
    gcc = shutil.which(os.environ.get("CC", "gcc"))
    assert gcc
    env = dict(os.environ)
    env["PATH"] = str(Path(gcc).parent) + os.pathsep + env.get("PATH", "")
    source = (ROOT / "ISP/VPE/vpe_mirror.c").read_text(encoding="utf-8")
    state_and_stop = source[source.index("#define MIRROR_VPE_ID"):
                            source.index("HD_RESULT vpe_mirror_start(")]
    process_and_release = source[source.index("HD_RESULT vpe_mirror_process("):]
    with tempfile.TemporaryDirectory(prefix="nt533_vpe_") as directory:
        temp = Path(directory)
        (temp / "hdal.h").write_text(HDAL, encoding="utf-8")
        unit = temp / "mirror.c"
        exe = unit.with_suffix(".exe")
        unit.write_text(SDK_MOCK + state_and_stop + process_and_release + CASES, encoding="utf-8")
        subprocess.run([gcc, "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-I", str(temp), "-I", str(ROOT), str(unit), "-o", str(exe)],
                       env=env, check=True)
        subprocess.run([str(exe)], env=env, check=True, timeout=10)


if __name__ == "__main__":
    main()
