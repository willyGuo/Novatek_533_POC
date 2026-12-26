"""Compare the optimized tone fitter with the original C block search.

The reference keeps separate sums for the block curvature and the original
per-pair bounds and fmin/fmax clamp. --benchmark reports host timings only;
it does not predict ARM or board FPS.
"""
import argparse
from contextlib import ExitStack
import ctypes as ct
import os
from pathlib import Path
import shutil
import statistics
import subprocess
import tempfile
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
PREFIX_START = "    /* Diagonal and adjacent entries are exact multiples"
PREFIX_END = "    /* Move a contiguous knot block together."
ORIGINAL_PREFIX = """    double diagonal_sum[AGC_WEIGHTED_TONE_NODES + 1U] = {0};
    double adjacent_sum[AGC_WEIGHTED_TONE_NODES] = {0};
    for (unsigned i = 0; i < AGC_WEIGHTED_TONE_NODES; ++i) {
        diagonal_sum[i + 1U] = diagonal_sum[i] + diagonal[i];
        if (i) adjacent_sum[i] = adjacent_sum[i - 1U] + adjacent[i - 1U];
    }

"""
LOOP_START = "    for (unsigned iteration = 0; iteration < 128U; ++iteration) {\n"
LOOP_END = "        if (best_gain <= stop_gain) break;"
ORIGINAL_LOOP = """    for (unsigned iteration = 0; iteration < 128U; ++iteration) {
        double gradient_sum[AGC_WEIGHTED_TONE_NODES + 1U] = {0};
        for (unsigned i = 0; i < AGC_WEIGHTED_TONE_NODES; ++i) {
            double gradient = rhs[i] - diagonal[i] * values[i];
            if (i) gradient -= adjacent[i - 1U] * values[i - 1U];
            if (i + 1U < AGC_WEIGHTED_TONE_NODES)
                gradient -= adjacent[i] * values[i + 1U];
            gradient_sum[i + 1U] = gradient_sum[i] + gradient;
        }
        double best_gain = 0, best_delta = 0;
        unsigned best_first = 0, best_last = 0;
        for (unsigned i = 0; i < AGC_WEIGHTED_TONE_NODES; ++i) {
            for (unsigned j = i; j < AGC_WEIGHTED_TONE_NODES; ++j) {
                double lower = -values[i], upper = max_dn - values[j];
                if (i) {
                    lower = fmax(lower, values[i - 1U] - values[i]);
                    upper = fmin(upper, values[i - 1U] + maximum_step[i - 1U] - values[i]);
                }
                if (j + 1U < AGC_WEIGHTED_TONE_NODES) {
                    lower = fmax(lower, values[j + 1U] - maximum_step[j] - values[j]);
                    upper = fmin(upper, values[j + 1U] - values[j]);
                }
                if (upper <= lower) continue;
                double curvature = diagonal_sum[j + 1U] - diagonal_sum[i] +
                    2.0 * (adjacent_sum[j] - adjacent_sum[i]);
                double gradient = gradient_sum[j + 1U] - gradient_sum[i];
                double delta = fmin(upper, fmax(lower, gradient / curvature));
                double gain = delta * (gradient - 0.5 * curvature * delta);
                if (gain > best_gain) {
                    best_gain = gain;
                    best_delta = delta;
                    best_first = i;
                    best_last = j;
                }
            }
        }
"""
WRAPPER = r"""
void test_tone(const uint16_t *input, unsigned width, unsigned height, unsigned clip,
    unsigned gain, unsigned low, unsigned span, AGC_WEIGHTED_TONE *tone)
{
    static AGC_WEIGHTED_WORKSPACE ws;
    AGC_WEIGHTED_PARAMS params = AGC_WEIGHTED_DEFAULT_PARAMS;
    memset(&ws, 0, sizeof(ws));
    params.adaptive_gain_enable = 0; /* Regression for the original scalar bounds. */
    params.clip_tenths = clip;
    params.gain_limit_tenths = gain;
    params.gain_limit_low_tenths = low;
    params.gain_limit_high_span_dn = span;
    int result = agc_weighted_build_lut_u12(input, width * 2U, width, height, &ws, &params);
    if (result < 0) abort();
    *tone = weighted_build_tone(&ws, ws.lut, (uint64_t)width * height);
}
"""


class Tone(ct.Structure):
    _fields_ = [("nodes", ct.c_uint16 * 81), ("offset", ct.c_uint16), ("shift", ct.c_uint16)]


def original_source(source):
    prefix = source.index(PREFIX_START)
    prefix_end = source.index(PREFIX_END, prefix)
    start = source.index(LOOP_START)
    return (source[:prefix] + ORIGINAL_PREFIX + source[prefix_end:start] +
            ORIGINAL_LOOP + source[source.index(LOOP_END, start):])


def full_frame_cases(rng):
    """640x480 scenes give the fitter real pixel totals, anchors and priors."""
    y, x = np.mgrid[0:480, 0:640]
    hot = 1800.0 + rng.normal(0, 4, x.shape)
    hot[200:230, 300:340] = 3600 + rng.normal(0, 10, (30, 40))
    overflow = 2500 + x * 2.5 + rng.normal(0, 8, x.shape)
    scenes = (
        1500 + x * 0.8 + y * 0.3 + rng.normal(0, 6, x.shape),
        hot,
        2000 + rng.normal(0, 3, x.shape),
        np.where(x < 320, 900, 2600) + rng.normal(0, 25, x.shape),
        overflow,  # Corrected UINT16 above RAW12 saturates before fitting.
    )
    cases = []
    for scene in scenes:
        frame = np.ascontiguousarray(np.clip(scene, 0, 65535).astype(np.uint16))
        for params in ((20, 20, 0, 0), (0, 0, 0, 0), (1000, 40, 10, 128)):
            cases.append((frame, params))
    return cases


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--benchmark", action="store_true")
    args = parser.parse_args()
    source = (ROOT / "Enhancement/AGC/agc_tone_fit.c").read_text(encoding="utf-8")
    original = original_source(source)
    compiler = shutil.which(os.environ.get("CC", "gcc"))
    assert compiler
    env = dict(os.environ)
    env["PATH"] = str(Path(compiler).parent) + os.pathsep + env.get("PATH", "")
    dll_dir = os.add_dll_directory(str(Path(compiler).parent)) if os.name == "nt" else None
    try:
        with tempfile.TemporaryDirectory(prefix="tone_fit_parity_") as directory, ExitStack() as cleanup:
            tmp = Path(directory)
            libraries = []
            for name, content in (("reference", original), ("optimized", source)):
                unit = tmp / (name + ".c")
                library = tmp / (name + (".dll" if os.name == "nt" else ".so"))
                unit.write_text(content + WRAPPER, encoding="utf-8")
                subprocess.run([
                    compiler, "-std=gnu11", "-D__LINUX", "-O3", "-shared", "-fPIC", "-pthread",
                    "-Wall", "-Wextra", "-Werror", "-I", str(ROOT / "Enhancement/AGC"), str(unit),
                    str(ROOT / "Control/Menu/menu_input.c"),
                    str(ROOT / "Enhancement/AGC/agc_weighted.c"),
                    str(ROOT / "Enhancement/AGC/agc_histogram_p1_p99.c"),
                    str(ROOT / "Enhancement/AGC/agc_mode.c"), "-lm", "-o", str(library),
                ], env=env, check=True)
                lib = ct.CDLL(str(library))
                if os.name == "nt":
                    import _ctypes
                    cleanup.callback(_ctypes.FreeLibrary, lib._handle)
                lib.test_tone.argtypes = [ct.POINTER(ct.c_uint16), ct.c_uint, ct.c_uint, ct.c_uint,
                                         ct.c_uint, ct.c_uint, ct.c_uint, ct.POINTER(Tone)]
                libraries.append(lib)

            rng = np.random.default_rng(539533)
            cases = []
            for index in range(512):
                low = int(rng.integers(0, 4095))
                span = int(rng.integers(1, 4097 - low))
                size = int(rng.integers(1, 4097))
                frame = rng.integers(low, low + span, (1, size), dtype=np.uint16)
                if index % 8 == 0:
                    frame[0, 0] = 65535  # Same RAW12 clipping and sparse hot-tail handling.
                if index % 8 == 1:
                    frame[:] = low  # Flat and empty fitted intervals.
                params = (int(rng.choice([0, 1, 20, 100, 1000])),
                          int(rng.choice([0, 1, 5, 10, 20, 40])),
                          int(rng.choice([0, 1, 10, 40])), int(rng.choice([0, 16, 128, 4095])))
                cases.append((frame, params))
            cases += full_frame_cases(rng)

            def run_case(lib, frame, params):
                tone = Tone()
                lib.test_tone(frame.ctypes.data_as(ct.POINTER(ct.c_uint16)), frame.shape[1],
                              frame.shape[0], *params, ct.byref(tone))
                return bytes(tone)

            for index, (frame, params) in enumerate(cases):
                assert run_case(libraries[0], frame, params) == run_case(libraries[1], frame, params), index
            print(f"PASS: {len(cases)} complete fitted tones are byte-identical to the original C fitter")
            if args.benchmark:
                timing = [[], []]
                for repeat in range(6):
                    for index in (range(2) if repeat % 2 == 0 else reversed(range(2))):
                        start = time.perf_counter()
                        for frame, params in cases:
                            run_case(libraries[index], frame, params)
                        timing[index].append((time.perf_counter() - start) * 1000)
                before, after = (statistics.median(items) for items in timing)
                print(f"HOST ONLY: original={before:.3f} ms optimized={after:.3f} ms "
                      f"per {len(cases)} builds; saved={(1 - after / before) * 100:.2f}%")
    finally:
        if dll_dir:
            dll_dir.close()


if __name__ == "__main__":
    main()
