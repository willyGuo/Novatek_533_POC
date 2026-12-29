"""Check little-endian RAW16 bytes in the headerless 1280x480 VideoOut surface."""
import os
from pathlib import Path
import shutil
import struct
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[2]
PROGRAM = r"""
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "Pipeline/Output/DSI/mipi_format.h"
static uint16_t words[MIPI_Y_BYTES / 2];
static uint8_t nv12[MIPI_NV12_BYTES];

int main(void) {
    for (unsigned i=0;i<MIPI_Y_BYTES/2;++i) words[i]=(uint16_t)(0x1234U + i*197U);
    memset(nv12,0xa5,sizeof(nv12));
    mipi_pack_raw16(nv12,words);
    assert(memcmp(nv12, words, sizeof(words)) == 0);
    FILE *f=fopen("frame.nv12","wb");
    assert(f && fwrite(nv12,1,sizeof(nv12),f)==sizeof(nv12) && !fclose(f));
    return 0;
}
"""


def build_and_pack(tmp):
    cc = shutil.which(os.environ.get("CC", "gcc"))
    assert cc, "gcc is required"
    env = dict(os.environ)
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env.get("PATH", "")
    code = tmp / "main.c"
    code.write_text(PROGRAM, encoding="utf-8")
    exe = tmp / "pack.exe"
    subprocess.run([cc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-I", str(ROOT),
                    str(code), "-o", str(exe)], check=True, env=env)
    subprocess.run([str(exe)], cwd=tmp, check=True, env=env, timeout=10)


def main():
    expected = b"".join(struct.pack("<H", (0x1234 + i*197) & 65535) for i in range(640*480))
    with tempfile.TemporaryDirectory(prefix="mipi_raw_") as folder:
        tmp = Path(folder)
        build_and_pack(tmp)
        frame = (tmp / "frame.nv12").read_bytes()
        assert len(frame) == 921600
        assert frame[:2] == b"\x34\x12"
        assert frame[:614400] == expected
        assert frame[614400:] == b"\x80" * 307200
        for y in range(480):
            row = frame[y*1280:(y+1)*1280]
            assert row[:2] == struct.pack("<H", (0x1234 + y*640*197) & 65535)
            assert row[-2:] == struct.pack("<H", (0x1234 + (y*640+639)*197) & 65535)
    print("PASS: all 307200 low-byte-first RAW16 words, every row edge, neutral UV, fixed 1280x480")


if __name__ == "__main__":
    main()
