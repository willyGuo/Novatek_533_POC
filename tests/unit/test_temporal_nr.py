"""Exercise the display filter without AGC, HDAL or a background thread."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]

TEST = r"""
#include <assert.h>
#include <stdio.h>
#include "Enhancement/Noise/Temporal_NR/temporal_nr_kernel.h"

static unsigned sample(TEMPORAL_NR *nr, int input_q3, unsigned value)
{
    TEMPORAL_NR_FRAME frame;
    assert(temporal_nr_begin(nr, 1, 1, input_q3, &frame) == 0);
    return temporal_nr_apply_q4(&frame, 0, (uint16_t)value);
}

int main(void)
{
    assert(!temporal_nr_create(0, 1));
    assert(!temporal_nr_create(UINT32_MAX, UINT32_MAX));
    TEMPORAL_NR *a = temporal_nr_create(1, 1);
    TEMPORAL_NR *b = temporal_nr_create(1, 1);
    assert(a && b);
    TEMPORAL_NR_FRAME invalid;
    assert(temporal_nr_begin(a, 2, 1, 0, &invalid) < 0 && !invalid.history);
    assert(sample(a, 0, 16000) == 16000);
    assert(sample(b, 0, 16016) == 16016);
    assert(sample(a, 0, 16016) == 16004);
    temporal_nr_reset(a);
    assert(sample(a, 0, 16016) == 16016);
    assert(sample(b, 0, 16000) == 16012);
    assert(sample(b, 1, 16000) == 16000);
    assert(sample(NULL, 0, 1234) == 1234);

    /* Check every Q4 distance through the two motion thresholds, both signs. */
    const unsigned weights[] = {0, 62, 125, 187};
    for (unsigned level = 0; level < 4; ++level) {
        temporal_nr_set_level(a, level);
        for (int d = -128; d <= 128; ++d) {
            unsigned delta = (unsigned)abs(d);
            unsigned ramp = delta <= 24 ? 0 : delta >= 88 ? 64 : delta - 24;
            unsigned k = 256 - weights[level] + (weights[level] * ramp) / 64;
            int step = (int)((delta * k + 128) / 256);
            temporal_nr_reset(a);
            assert(sample(a, 0, 32768) == 32768);
            temporal_nr_set_level(a, level);
            assert(sample(a, 0, 32768 + d) == (unsigned)(32768 + (d < 0 ? -step : step)));
        }
    }
    temporal_nr_destroy(a);
    temporal_nr_destroy(b);
    temporal_nr_destroy(NULL);
    puts("PASS: standalone Temporal_NR, independent histories, resets and 1028 Q4 cases");
    return 0;
}
"""


def main():
    compiler = shutil.which(os.environ.get("CC", "gcc"))
    assert compiler, "gcc is required"
    env = dict(os.environ, PATH=str(Path(compiler).parent) + os.pathsep + os.environ["PATH"])
    with tempfile.TemporaryDirectory(prefix="temporal_nr_") as directory:
        tmp = Path(directory)
        unit, exe = tmp / "test.c", tmp / "test.exe"
        unit.write_text(TEST, encoding="utf-8")
        subprocess.run([compiler, "-std=c11", "-Wall", "-Wextra", "-Werror", "-O2",
                        "-I", str(ROOT), str(unit), str(ROOT / "Enhancement/Noise/Temporal_NR/temporal_nr.c"),
                        "-o", str(exe)], env=env, check=True)
        subprocess.run([str(exe)], env=env, check=True, timeout=10)


if __name__ == "__main__":
    main()
