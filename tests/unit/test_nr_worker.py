"""Build the dual-thread preview regression test with host pthreads."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]


def main():
    cc = shutil.which(os.environ.get("CC", "gcc"))
    assert cc, "gcc is required"
    env = dict(os.environ, PATH=str(Path(cc).parent) + os.pathsep + os.environ["PATH"])
    with tempfile.TemporaryDirectory(prefix="nr_worker_") as tmp:
        exe = Path(tmp) / "nr_worker.exe"
        subprocess.run([cc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-pthread",
                        "-I.", "tests/unit/test_nr_worker.c",
                        "Enhancement/Noise/Temporal_NR/temporal_nr.c", "Enhancement/Preview/preview_pack.c",
                        "-o", str(exe)], cwd=ROOT, env=env, check=True)
        subprocess.run([str(exe)], cwd=tmp, env=env, check=True, timeout=30)


if __name__ == "__main__":
    main()
