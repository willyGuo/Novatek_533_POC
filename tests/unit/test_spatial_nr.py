"""Verify int13 Spatial NR output and the separation of display, history and AGC."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]

TEST = r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "Enhancement/Preview/preview_pack.h"
#include "Enhancement/Noise/Spatial_NR/spatial_nr.h"

static void check_reference(void)
{
    /* Q4 results from int13 gn_ref, including replicated corners and uneven sums. */
    const uint16_t input[3][7] = {
        {0, 1, 17, 8000, 65535, 45, 46},
        {8005, 8006, 8007, 8008, 8009, 47, 48},
        {32760, 0, 32721, 1, 4600, 49, 50}
    };
    const uint16_t expected[4][15] = {
        {0, 2, 34, 16000, 65520, 16010, 16012, 16014, 16016, 16018, 65520, 0, 65442, 2, 9200},
        {2001, 2006, 3774, 19672, 53916, 19174, 14056, 18399, 15703, 20436, 52165, 16325, 44948, 10168, 9046},
        {2669, 2674, 4910, 20663, 50392, 19774, 14314, 18396, 16349, 21501, 48168, 20858, 39026, 13038, 9059},
        {4003, 4010, 7017, 22295, 43860, 20290, 16194, 17192, 18771, 23019, 40858, 28558, 28545, 18000, 9180}
    };
    uint16_t stats[15], out[16];
    AGC_ISP_PREVIEW preview = {.pixels=out, .input_q3=1};
    AGC_WEIGHTED_TONE tone = {.input_offset_dn=800, .input_gain_shift=3};
    for (unsigned level=0; level<4; ++level) {
        preview.spatial_nr_strength = level;
        out[15] = 0x1234;
        assert(!preview_pack_with_stats(input[0], sizeof(input[0]), 5, 3, NULL, &preview, stats));
        assert(preview.ready && !memcmp(out, expected[level], sizeof(stats)));
        for (unsigned i=0; i<15; ++i) assert(stats[i] == (expected[0][i]+8U)/16U);
        assert(!agc_pack_preview(input[0], sizeof(input[0]), 5, 3, &tone, &preview));
        for (unsigned i=0; i<15; ++i) {
            unsigned q = expected[level][i];
            unsigned packed = q <= 12800 ? 0 : (q-12800)*8;
            assert(out[i] == (packed > 65520 ? 65520 : packed));
        }
        assert(out[15] == 0x1234);
    }
    preview.spatial_nr_strength = 4;
    assert(agc_pack_preview(input[0], sizeof(input[0]), 5, 3, NULL, &preview)<0 && !preview.ready);
    preview.spatial_nr_strength = SPATIAL_NR_HIGH;
    assert(agc_pack_preview(input[0], 2*(SPATIAL_NR_MAX_WIDTH+1), SPATIAL_NR_MAX_WIDTH+1,
                            1, NULL, &preview)<0 && !preview.ready);
}

static void check_switches(void)
{
    enum { W=19, H=5, MID=2*W+9 };
    const unsigned center[4] = {16256, 16144, 16114, 16064};
    uint16_t input[W*H], out[W*H], plain[W*H], stats[W*H];
    TEMPORAL_NR *nr = temporal_nr_create(W,H), *control = temporal_nr_create(W,H);
    assert(nr && control);
    AGC_ISP_PREVIEW preview = {.pixels=out, .nr=nr};
    AGC_ISP_PREVIEW baseline = {.pixels=plain, .nr=control};
    for (unsigned temporal=0; temporal<4; ++temporal) {
        temporal_nr_set_level(nr, temporal);
        temporal_nr_set_level(control, temporal);
        for (unsigned i=0; i<W*H; ++i) input[i] = 1000;
        input[MID] = 1016;
        for (unsigned frame=0; frame<12; ++frame) {
            unsigned level = frame%4;
            preview.spatial_nr_strength = level;
            if (frame>=4) input[MID] = 1016 + frame%2;
            assert(!preview_pack_with_stats(input, W*2, W, H, NULL, &preview, stats));
            assert(!agc_pack_preview(input, W*2, W, H, NULL, &baseline));
            assert(!memcmp(input, stats, sizeof(input)));
            if (frame<4) assert(out[MID]==center[level]);
            if (!level) assert(!memcmp(plain, out, sizeof(out)));
            if (temporal) assert(!memcmp(nr->history, control->history, sizeof(out)));
            else assert(!nr->valid);
        }
    }
    temporal_nr_destroy(nr);
    temporal_nr_destroy(control);
}

/* One row isolates horizontal averaging. Move the right edge across 8-lane
 * boundaries, including the transition from the last vector to the tail. */
static void check_horizontal_edges(void)
{
    uint16_t in[25], out[26];
    AGC_ISP_PREVIEW preview = {.pixels=out, .spatial_nr_strength=SPATIAL_NR_HIGH};
    for (unsigned i=0; i<25; ++i) in[i] = (1013U*i + 129U) & 4095U;
    for (unsigned w=1; w<=25; ++w) {
        out[w] = 0x1234;
        assert(!agc_pack_preview(in, w*2, w, 1, NULL, &preview));
        for (unsigned x=0; x<w; ++x) {
            unsigned left = in[x ? x-1 : x], right = in[x+1<w ? x+1 : x];
            assert(out[x] == (left + 2U*in[x] + right)*4U);
        }
        assert(out[w] == 0x1234);
    }
}

static void check_borders(void)
{
    uint16_t in[2*SPATIAL_NR_MAX_WIDTH];
    for (unsigned level=1; level<4; ++level) {
        AGC_ISP_PREVIEW preview = {.pixels=in, .spatial_nr_strength=level};
        for (unsigned h=1; h<=2; ++h) {
            for (unsigned w=1; w<=SPATIAL_NR_MAX_WIDTH; ++w) {
                for (unsigned i=0; i<w*h; ++i) in[i] = 4095;
                assert(!agc_pack_preview(in, w*2, w, h, NULL, &preview));
                for (unsigned i=0; i<w*h; ++i) assert(in[i]==65520);
            }
        }
    }
}

int main(void)
{
    check_reference();
    check_switches();
    check_horizontal_edges();
    check_borders();
    puts("PASS: Spatial NR int13 Q4 samples, pre-gain order, 16 NR pairs, history, stats and edges");
    return 0;
}
"""


def main():
    cc = shutil.which(os.environ.get("CC", "gcc"))
    assert cc, "gcc is required"
    env = dict(os.environ, PATH=str(Path(cc).parent) + os.pathsep + os.environ["PATH"])
    with tempfile.TemporaryDirectory(prefix="spatial_nr_") as name:
        unit, exe = Path(name) / "spatial_nr.c", Path(name) / "spatial_nr.exe"
        unit.write_text(TEST, encoding="utf-8")
        subprocess.run([cc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-I.", str(unit),
                        "-pthread", "Enhancement/Noise/nr_worker.c",
                        "Enhancement/Noise/Temporal_NR/temporal_nr.c", "Enhancement/Preview/preview_pack.c",
                        "-o", str(exe)], cwd=ROOT, env=env, check=True)
        subprocess.run([str(exe)], cwd=name, env=env, check=True, timeout=15)


if __name__ == "__main__":
    main()
