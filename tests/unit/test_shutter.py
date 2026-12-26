"""Link the production shutter module with a host GPIO test double."""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]


def main():
    compiler = shutil.which(os.environ.get("CC", "gcc"))
    if not compiler:
        raise RuntimeError("A host C compiler is required")
    env = dict(os.environ, PATH=str(Path(compiler).parent) + os.pathsep + os.environ["PATH"])
    with tempfile.TemporaryDirectory() as directory:
        exe = Path(directory) / "test_shutter.exe"
        subprocess.run([compiler, "-std=gnu11", "-Wall", "-Wextra", "-Werror",
                        "-I.", "tests/unit/test_shutter.c", "Device/Shutter/shutter.c",
                        "-o", str(exe)], cwd=ROOT, env=env, check=True)
        subprocess.run([str(exe)], env=env, check=True)


if __name__ == "__main__":
    main()
