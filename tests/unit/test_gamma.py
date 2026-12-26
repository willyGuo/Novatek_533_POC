"""Compile the actual Gamma module, profile editor and atomic CFG replacement."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]


def lut(value):
    return b",".join(str(round(1023 * (i / 128) ** (1 / value))).encode() for i in range(129))


def main():
    cc = shutil.which(os.environ.get("CC", "gcc"))
    assert cc
    env = dict(os.environ, PATH=str(Path(cc).parent) + os.pathsep + os.environ["PATH"])
    with tempfile.TemporaryDirectory(prefix="gamma_") as name:
        tmp = Path(name)
        exe = tmp / "gamma.exe"
        cfg = tmp / "isp.cfg"
        backup = tmp / "isp.cfg.bak"
        pending = tmp / "isp.cfg.bak.new"
        subprocess.run([cc, "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-I.", "-Itests/mocks", f'-DTHERMAL_ISP_CONFIG_PATH="{cfg.as_posix()}"',
                        "tests/unit/test_gamma.c", "tests/mocks/isp_gamma.c",
                        "Enhancement/Gamma/gamma.c", "Enhancement/Gamma/gamma_profile.c",
                        "Config/config_file.c", "-lm", "-o", str(exe)], cwd=ROOT, env=env, check=True)

        def check(test, source, expected=None):
            cfg.write_bytes(source)
            if backup.exists():
                backup.unlink()
            if test in ("fail_commit", "fail_restore"):
                pending.mkdir()
            subprocess.run([str(exe), test], cwd=tmp, env=env, check=True, timeout=10)
            assert cfg.read_bytes() == (expected if expected is not None else source), test
            assert not list(tmp.glob("*.upload.*"))
            if expected is None:
                assert not backup.exists()
            else:
                assert backup.read_bytes() == source
            if pending.is_dir():
                pending.rmdir()

        source = (ROOT / "Config/Profiles/WeightedMapping/isp_atto640_0.cfg").read_bytes()
        start = source.index(b"[GAMMA]")
        stop = source.index(b"[GAMMA_0]", start)
        section = source[start:stop]
        assert b"manual_lut=" + lut(0.7) in section
        changed = section.replace(b"enable=1", b"enable=0", 1).replace(lut(0.7), lut(1.5), 1)
        check("actual", source, source[:start] + changed + source[stop:])
        for case in ("preview", "fail_apply", "fail_commit", "fail_restore"):
            check(case, source)
        raw = (b"\xef\xbb\xbf[OTHER]\r\nenable=1\r\n[GAMMA]\r\n ; comment\r\n"
               b"manual_lut = " + lut(0.7) + b"  ; original\r\n"
               b"enable = 1 \t# flag\r\nmode=1\r\n[GAMMA_0]\r\nenable=1")
        updated = raw.replace(b"enable = 1", b"enable = 0").replace(lut(0.7), lut(1.5))
        check("comments", raw, updated)
        check("auto", raw.replace(b"mode=1", b"mode=0"), updated)
        separate = b"manual_separate_enable=1\r\nmanual_lut_r=88\r\n"
        check("rgb", raw.replace(b"mode=", separate + b"mode="),
              updated.replace(b"mode=", separate.replace(b"=1", b"=0") + b"mode="))
        custom = raw.replace(b"0,1,3,", b"0,2,3,", 1)
        check("custom", custom, custom.replace(b"enable = 1", b"enable = 0"))
        check("stale", raw.replace(b"enable = 1", b"enable = 0"))
        for bad in (raw + b"\n[GAMMA]\n", raw.replace(b"mode=1", b"mode=1\nmode=0"),
                    raw.replace(b"[GAMMA]", b"[OTHER]"), raw.replace(lut(0.7), b"1,2"),
                    raw.replace(b"0,1,3,", b"0,1024,3,"), raw + b"\x00"):
            check("bad", bad)
    print("PASS: 59 Gamma levels, ISP previews, exact CFG edits, backup, guards and rollback")


if __name__ == "__main__":
    main()
