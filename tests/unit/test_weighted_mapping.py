"""NT533 RAW12 Weighted Mapping host numeric/reference tests; no board proof."""
import ctypes as ct
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
MAX = 4095


class Params(ct.Structure):
    _fields_ = [(name, ct.c_uint32) for name in
                ("clip", "high", "low", "span",
                 "adaptive", "minimum", "maximum", "memory", "target")]

    def __init__(self, clip, high, low, span,
                 adaptive=0, minimum=14, maximum=50, memory=0, target=160):
        super().__init__(clip, high, low, span,
                         adaptive, minimum, maximum, memory, target)


class WeightedTone(ct.Structure):
    _fields_ = [("nodes", ct.c_uint16 * 81), ("input_offset_dn", ct.c_uint16),
                ("input_gain_shift", ct.c_uint16)]


class HistogramParams(ct.Structure):
    _fields_ = [(name, ct.c_uint32) for name in
                ("temporal_previous_percent", "percentile_low", "percentile_high",
                 "minimum_span_dn")]


class WeightedLut(ct.Structure):
    _fields_ = [("points", ct.c_uint16 * 4096),
                ("tone", WeightedTone), ("revision", ct.c_uint64)]


def lut_reference(image, clip):
    """Independent reference for the entire native RAW12 LUT, including empty DNs."""
    native = np.bincount(image.ravel(), minlength=4096)
    occupied = np.flatnonzero(native)
    counts = native.copy()
    if clip:
        cap = max(1, round(image.size * clip / (10 * len(occupied))))
        counts = np.minimum(counts, cap)
        excess = min(int((native - counts).sum()), int((cap-counts[occupied]).sum()))
        while excess:
            eligible = occupied[counts[occupied] < cap]
            if not len(eligible):
                break
            batch, remainder = divmod(excess, len(eligible))
            increment = np.minimum(cap-counts[eligible], batch)
            if remainder:
                extra = np.floor(np.arange(remainder) * len(eligible) / remainder).astype(int)
                increment[extra] += increment[extra] < cap-counts[eligible[extra]]
            counts[eligible] += increment
            excess -= int(increment.sum())
    first, last = occupied[[0, -1]]
    lut = np.zeros(MAX + 1, dtype=np.uint16)
    if first != last:
        cdf = np.cumsum(counts)
        values = 2 * cdf - counts - counts[first]
        lut[first:last] = np.rint(values[first:last] * MAX / values[last]).astype(np.uint16)
        lut[last:] = MAX
    return lut


def tone_input(image, tone):
    return np.clip((np.minimum(image, MAX).astype(np.int64) - tone.input_offset_dn) *
                   (1 << tone.input_gain_shift), 0, MAX)


def tone_apply(image, tone, knots):
    return np.interp(tone_input(image, tone), knots, np.asarray(tone.nodes))


def tone_sampled_nodes(lut, tone, knots):
    raw = tone.input_offset_dn + knots / (1 << tone.input_gain_shift)
    return np.rint(np.interp(raw, np.arange(4096), lut))


def tone_cost(image, lut, tone, knots, nodes=None):
    histogram = np.bincount(image.ravel(), minlength=4096)
    cumulative = np.cumsum(histogram)
    tail = max(1, image.size // 100)
    anchors = np.unique(np.searchsorted(cumulative, [tail, image.size - tail + 1]))
    mapped = np.interp(tone_input(np.arange(4096), tone), knots,
                       np.asarray(tone.nodes) if nodes is None else nodes)
    squared_error = (mapped - lut.astype(float)) ** 2
    return histogram @ squared_error + image.size * 0.25 * squared_error[anchors].sum()


def main():
    compiler = shutil.which(os.environ.get("CC", "gcc"))
    env = dict(os.environ)
    env["PATH"] = str(Path(compiler).parent) + os.pathsep + env.get("PATH", "")
    with tempfile.TemporaryDirectory(prefix="weighted_raw12_") as directory:
        tmp = Path(directory)
        unit = tmp / "host.c"
        source = '"\n#include "'.join((ROOT / filename).as_posix() for filename in (
            "Enhancement/AGC/agc_weighted.c", "Enhancement/AGC/agc_tone_fit.c",
            "Enhancement/AGC/agc_lut_worker.c", "Enhancement/Preview/preview_pack.c"))
        unit.write_text('#include <stdlib.h>\n#include "'+source+'"\n' + r'''
void *wm_new(void) { return calloc(1,sizeof(AGC_WEIGHTED_WORKSPACE)); }
void wm_drop(AGC_WEIGHTED_WORKSPACE *ws) { free(ws); }
int wm_matches(const AGC_WEIGHTED_PARAMS *a, const AGC_WEIGHTED_PARAMS *b) { return weighted_history_matches(a,b); }
uint16_t *wm_lut(AGC_WEIGHTED_WORKSPACE *ws) { return ws->lut; }
uint32_t wm_slope_limit_q8(const AGC_WEIGHTED_WORKSPACE *ws) { return ws->tone_slope_limit_q8; }
int wm_scene_changed(const AGC_WEIGHTED_WORKSPACE *ws) { return ws->scene_changed; }
void wm_caps(const AGC_WEIGHTED_WORKSPACE *ws, uint32_t *caps) {
    for(unsigned i=0;i<4096;i++) caps[i]=weighted_final_cap(ws,i);
}
const uint32_t *wm_histogram(AGC_WEIGHTED_WORKSPACE *ws) { return ws->histogram; }
uint16_t wm_cdf_dn(uint64_t cumulative, uint64_t total) {
    return weighted_cdf_dn(cumulative, total, weighted_cdf_scale(total));
}
void wm_tone(AGC_WEIGHTED_WORKSPACE *ws, uint64_t pixels, AGC_WEIGHTED_TONE *tone) {
    *tone = weighted_build_tone(ws, ws->lut, pixels);
}
void wm_linear_tone(unsigned low, unsigned high, AGC_WEIGHTED_TONE *tone) {
    AGC_WEIGHTED_WORKSPACE ws = {0};
    unsigned span = high - low;
    for (unsigned dn = low; dn <= high; ++dn) {
        ws.histogram[dn] = 100U;
        ws.lut[dn] = (dn - low) * 4095U / span;
    }
    for (unsigned dn = high + 1U; dn < AGC_WEIGHTED_BINS; ++dn)
        ws.lut[dn] = 4095U;
    ws.tone_slope_limit_q8 = WEIGHTED_RAW12_MAX_Q8 / span;
    *tone = weighted_build_tone(&ws, ws.lut, (span + 1U) * 100U);
}
int wm_busy(AGC_WEIGHTED_WORKER *worker) {
    pthread_mutex_lock(&worker->lock);
    int busy = worker->job_state == AGC_LUT_CALCULATING;
    pthread_mutex_unlock(&worker->lock);
    return busy;
}
int wm_has_job(AGC_WEIGHTED_WORKER *worker) {
    pthread_mutex_lock(&worker->lock);
    int pending = worker->job_state != AGC_LUT_IDLE;
    pthread_mutex_unlock(&worker->lock);
    return pending;
}
''', encoding="utf-8")
        library = tmp / ("weighted.dll" if os.name == "nt" else "weighted.so")
        subprocess.run([compiler, "-std=gnu11", "-D__LINUX", "-O2", "-shared", "-fPIC", "-pthread",
                        "-Wall", "-Wextra", "-Werror", str(unit),
                        str(ROOT / "Control/Menu/menu_input.c"),
                        str(ROOT / "Enhancement/Noise/nr_worker.c"),
                        str(ROOT / "Enhancement/Noise/Temporal_NR/temporal_nr.c"),
                        str(ROOT / "Enhancement/AGC/agc_histogram_p1_p99.c"),
                        str(ROOT / "Enhancement/AGC/agc_mode.c"), "-lm", "-o", str(library)],
                       env=env, check=True)
        dll_dir = os.add_dll_directory(str(Path(compiler).parent)) if os.name == "nt" else None
        lib = ct.CDLL(str(library))
        lib.wm_cdf_dn.argtypes = [ct.c_uint64, ct.c_uint64]
        lib.wm_cdf_dn.restype = ct.c_uint16
        lib.wm_new.restype = ct.c_void_p
        lib.wm_drop.argtypes = [ct.c_void_p]
        lib.agc_weighted_state_reset.argtypes = [ct.c_void_p]
        lib.agc_weighted_validate_params.argtypes = [ct.POINTER(Params)]
        ptr = ct.POINTER(ct.c_uint16)
        lib.wm_matches.argtypes = [ct.POINTER(Params), ct.POINTER(Params)]
        lib.wm_lut.argtypes = [ct.c_void_p]
        lib.wm_lut.restype = ptr
        lib.wm_slope_limit_q8.argtypes = [ct.c_void_p]
        lib.wm_scene_changed.argtypes = [ct.c_void_p]
        lib.wm_slope_limit_q8.restype = ct.c_uint32
        lib.wm_caps.argtypes = [ct.c_void_p, ct.POINTER(ct.c_uint32)]
        lib.wm_caps.restype = None
        lib.wm_histogram.argtypes = [ct.c_void_p]
        lib.wm_histogram.restype = ct.POINTER(ct.c_uint32)
        lib.agc_weighted_apply_lut_u12.argtypes = [
            ptr, ct.c_size_t, ptr, ct.c_size_t, ct.c_uint32, ct.c_uint32, ptr
        ]
        lib.agc_weighted_build_lut_u12.argtypes = [ptr, ct.c_size_t, ct.c_uint32, ct.c_uint32,
                                                 ct.c_void_p, ct.POINTER(Params)]
        lib.agc_weighted_worker_start.argtypes = [ct.c_uint32, ct.c_uint32]
        lib.agc_weighted_worker_start.restype = ct.c_void_p
        lib.agc_weighted_worker_stop.argtypes = [ct.c_void_p]
        lib.agc_weighted_worker_reset.argtypes = [ct.c_void_p]
        lib.agc_lut_worker_update_frame.argtypes = [ct.c_void_p, ptr, ct.c_size_t,
            ct.POINTER(Params), ct.POINTER(HistogramParams), ct.POINTER(ct.POINTER(WeightedLut)),
            ct.c_void_p]
        lib.wm_busy.argtypes = [ct.c_void_p]
        lib.wm_has_job.argtypes = [ct.c_void_p]
        lib.wm_tone.argtypes = [ct.c_void_p, ct.c_uint64, ct.POINTER(WeightedTone)]
        lib.wm_linear_tone.argtypes = [ct.c_uint, ct.c_uint, ct.POINTER(WeightedTone)]
        lib.agc_weighted_prepare_tone_u12.argtypes = [
            ptr, ct.c_size_t, ptr, ct.c_uint32, ct.c_uint32, ct.POINTER(WeightedTone)
        ]
        identity_tone = WeightedTone()

        # Padded rows and an odd width cover both native samples and vector tails.
        ramp = np.full((256, 260), 65535, dtype=np.uint16)
        ramp[:, :256] = np.arange(65536, dtype=np.uint16).reshape(256, 256)
        ramp[:, 256] = 4096
        original = ramp.copy()
        scaled = np.empty((256, 257), dtype=np.uint16)
        assert lib.agc_weighted_prepare_tone_u12(ramp.ctypes.data_as(ptr), ramp.strides[0],
            scaled.ctypes.data_as(ptr), 257, 256, ct.byref(identity_tone)) == 0
        np.testing.assert_array_equal(scaled, np.minimum(ramp[:, :257], MAX) << 4)
        np.testing.assert_array_equal(ramp, original)
        ramp[:, :257] &= MAX
        assert lib.agc_weighted_prepare_tone_u12(ramp.ctypes.data_as(ptr), ramp.strides[0],
            scaled.ctypes.data_as(ptr), 257, 256, ct.byref(identity_tone)) == 0
        np.testing.assert_array_equal(scaled, ramp[:, :257] << 4)
        assert lib.agc_weighted_prepare_tone_u12(ramp.ctypes.data_as(ptr), ramp.strides[0],
            scaled.ctypes.data_as(ptr), 0, 256, ct.byref(identity_tone)) == -1
        np.testing.assert_array_equal(scaled, ramp[:, :257] << 4)
        print("PASS: Tone Curve preparation clamps every UINT16 input and always scales by 16")
        for offset, shift in ((2384, 5), (0, 0), (4095, 11), (4088, 9), (4094, 1), (0, 11)):
            tone = WeightedTone(input_offset_dn=offset, input_gain_shift=shift)
            ramp[:, :256] = np.arange(65536, dtype=np.uint16).reshape(256, 256)
            expected = (tone_input(ramp[:, :257], tone) << 4).astype(np.uint16)
            assert lib.agc_weighted_prepare_tone_u12(ramp.ctypes.data_as(ptr), ramp.strides[0],
                scaled.ctypes.data_as(ptr), 257, 256, ct.byref(tone)) == 0
            np.testing.assert_array_equal(scaled, expected)
            inplace = ramp[:, :257].copy()
            assert lib.agc_weighted_prepare_tone_u12(inplace.ctypes.data_as(ptr), inplace.strides[0],
                inplace.ctypes.data_as(ptr), 257, 256, ct.byref(tone)) == 0
            np.testing.assert_array_equal(inplace, expected)
        for offset, shift in ((4096, 0), (0, 12)):
            invalid = WeightedTone(input_offset_dn=offset, input_gain_shift=shift)
            before = scaled.copy()
            assert lib.agc_weighted_prepare_tone_u12(ramp.ctypes.data_as(ptr), ramp.strides[0],
                scaled.ctypes.data_as(ptr), 257, 256, ct.byref(invalid)) == -1
            np.testing.assert_array_equal(scaled, before)
        print("PASS: normalization, packing, overflow saturation, odd rows and in-place use for all UINT16 inputs")
        ws = lib.wm_new()

        def check_cdf(cumulative, total):
            quotient, remainder = divmod(cumulative * MAX, total)
            expected = quotient + (remainder * 2 > total or
                                   (remainder * 2 == total and quotient % 2 != 0))
            assert lib.wm_cdf_dn(cumulative, total) == expected, (cumulative, total)

        for total in range(1, 129):
            for cumulative in range(total + 1):
                check_cdf(cumulative, total)
        for total in (614_400, (1 << 32) - 1, 1 << 40, (1 << 43) - 1):
            for cumulative in (0, 1, total // 2, total - 1, total):
                check_cdf(cumulative, total)
        print("PASS: fixed-point CDF division and ties-to-even match the integer reference")

        def apply(image, params, *, reset=True, inplace=False):
            if reset:
                lib.agc_weighted_state_reset(ws)
            original = image.copy()
            out = image if inplace else np.full_like(image, 65535)
            height, width = image.shape
            data = image.ctypes.data_as(ptr)
            assert lib.agc_weighted_build_lut_u12(data, image.strides[0], width, height,
                                                 ws, ct.byref(params)) == 0
            assert lib.agc_weighted_apply_lut_u12(data, image.strides[0], out.ctypes.data_as(ptr),
                                                 out.strides[0], width, height, lib.wm_lut(ws)) == 0
            if not inplace:
                assert np.array_equal(image, original)
            assert out.max() <= MAX
            return out.copy()

        try:
            rng = np.random.default_rng(533)
            padded = np.full((4, 9), 65535, dtype=np.uint16)
            padded[:, :5] = [[4096, 4095, 1, 2, 3], [0, 65535, 2, 3, 4],
                             [4, 3, 2, 1, 4096], [4095, 0, 0, 2, 4095]]
            raw = padded[:, :5]
            params = Params(20, 20, 0, 0)
            assert lib.agc_weighted_build_lut_u12(raw.ctypes.data_as(ptr), raw.strides[0],
                raw.shape[1], raw.shape[0], ws, ct.byref(params)) == 0
            histogram = np.bincount(np.minimum(raw, MAX).ravel(), minlength=MAX + 1)
            np.testing.assert_array_equal(
                np.ctypeslib.as_array(lib.wm_histogram(ws), shape=(MAX + 1,)), histogram)
            print("PASS: paired histogram counts both lanes and the odd tail, excluding row padding")
            ramp = np.linspace(0, MAX, 64*96).astype(np.uint16).reshape(64, 96)
            skew = rng.integers(100, 3600, (64, 96), dtype=np.uint16)
            skew[:40] = 1000
            # All four adjacent DNs used to share one bin.
            adjacent = np.repeat(np.arange(1000, 1004, dtype=np.uint16),
                                 [10, 60, 15, 15]).reshape(10, 10)
            sparse = np.array([[0, 1, 1, 1, 1, 8, 4094, 4095, 4095]], dtype=np.uint16)
            flat = np.full((16, 17), 2000, dtype=np.uint16)
            apply(adjacent, Params(12, 0, 0, 0))
            lut = np.ctypeslib.as_array(lib.wm_lut(ws), shape=(4096,))
            np.testing.assert_array_equal(lut[1000:1004], [0, 1321, 2774, 4095])
            for image in (ramp, skew, adjacent, adjacent + 3092, sparse, flat):
                for clip in (0, 5, 12, 20, 1000):
                    result = apply(image, Params(clip, 0, 0, 0))
                    reference = lut_reference(image, clip)
                    np.testing.assert_array_equal(lut, reference)
                    np.testing.assert_array_equal(result, reference[image])
                    native = np.ctypeslib.as_array(lib.wm_histogram(ws), shape=(4096,))
                    np.testing.assert_array_equal(native, np.bincount(image.ravel(), minlength=4096))
            for span in (1, 16, 63, 64):
                image = np.tile(np.arange(2000, 2000 + span + 1, dtype=np.uint16), (64, 1))
                result = apply(image, Params(0, 0, 0, 0))
                np.testing.assert_array_equal(result, lut_reference(image, 0)[image])
                assert result.min() == 0 and result.max() == MAX
            print("PASS: exact native 4096-bin LUT, adjacent DNs, sparse gaps, endpoints and flat scenes")
            # Only active parameters invalidate the brightness and hot references.
            for adaptive, high, span, changed, reset_expected in (
                (1, 14, 100, dict(high=20, low=8, span=0), False),
                (1, 14, 100, dict(minimum=15), True),
                (1, 14, 100, dict(maximum=60), True),
                (1, 14, 100, dict(adaptive=0), True),
                (1, 14, 100, dict(clip=12), True),
                (1, 14, 100, dict(memory=1), True),
                (0, 14, 0, dict(low=8, minimum=15, maximum=60), False),
                (0, 14, 0, dict(high=15), True),
                (0, 14, 0, dict(span=100), True),
                (0, 14, 100, dict(minimum=15, maximum=60), False),
                (0, 14, 100, dict(low=8), True),
                (0, 14, 100, dict(span=0), True),
                (0, 0, 100, dict(low=8, span=0), False),
                (0, 0, 100, dict(high=14), True),
            ):
                params = Params(20, high, 5, span, adaptive=adaptive)
                before = Params.from_buffer_copy(params)
                for key, value in changed.items():
                    setattr(params, key, value)
                assert bool(lib.wm_matches(ct.byref(before),ct.byref(params))) != reset_expected
            print("PASS: only active Weighted parameters reset scene references")

            narrow = rng.integers(1000, 1400, (65, 53), dtype=np.uint16)
            for params in (Params(20, 20, 5, 800), Params(20, 20, 0, 0),
                           Params(20, 100, 50, 800), Params(20, 3000, 10, 800),
                           Params(20, 0xffffffff, 0xffffffff, 4095)):
                apply(narrow, params)
                lut = np.ctypeslib.as_array(lib.wm_lut(ws), shape=(4096,)).astype(int).copy()
                hist = np.bincount(narrow.ravel(), minlength=4096)
                tail = max(1, narrow.size//100)
                low = np.searchsorted(np.cumsum(hist), tail)
                high = MAX-np.searchsorted(np.cumsum(hist[::-1]), tail)
                span = high-low
                effective = params.high/10 if not params.span or span >= params.span else (
                    params.low*(params.span-span)+params.high*span)/(10*params.span)
                assert lib.wm_slope_limit_q8(ws) == round(min(effective, 255) * (MAX * 256) / 255)
                assert np.diff(lut).min() >= 0
                assert np.diff(lut).max() <= np.ceil(effective*MAX/255)+1
            unlimited = apply(narrow, Params(20, 0, 0, 0))
            assert np.array_equal(apply(narrow, Params(20, 0xffffffff, 0, 0)), unlimited)
            print("PASS: interpolated Low/High gain limits, monotone base LUT")
            image = rng.integers(400, 3000, (65, 53), dtype=np.uint16)
            p = Params(20, 20, 0, 0)
            for shape in ((1, 1), (1, 2), (2, 1), (3, 7), (480, 640)):
                a = rng.integers(0, MAX+1, shape, dtype=np.uint16)
                expected = apply(a, p)
                assert np.array_equal(apply(a.copy(), p, inplace=True), expected)
                assert np.array_equal(apply(a, p, reset=False), expected)
            for value in (0, 1000, MAX):
                a = np.full((16, 17), value, np.uint16)
                expected = apply(a, p)
                for _ in range(5):
                    assert np.array_equal(apply(a, p, reset=False), expected)
            original = rng.integers(0, MAX+1, (23, 43), dtype=np.uint16)
            padded_out = np.full((23, 45), 54321, np.uint16)
            expected = apply(original[:, :37].copy(), p)
            lib.agc_weighted_state_reset(ws)
            assert lib.agc_weighted_build_lut_u12(original.ctypes.data_as(ptr), original.strides[0],
                37, 23, ws, ct.byref(p)) == 0
            assert lib.agc_weighted_apply_lut_u12(original.ctypes.data_as(ptr), original.strides[0],
                padded_out.ctypes.data_as(ptr), padded_out.strides[0], 37, 23, lib.wm_lut(ws)) == 0
            assert np.array_equal(padded_out[:, :37], expected)
            assert (padded_out[:, 37:] == 54321).all()
            assert lib.agc_weighted_build_lut_u12(original.ctypes.data_as(ptr), 75,
                37, 23, ws, ct.byref(p)) == -1
            assert lib.agc_weighted_apply_lut_u12(original.ctypes.data_as(ptr), 75,
                padded_out.ctypes.data_as(ptr), padded_out.strides[0], 37, 23, lib.wm_lut(ws)) == -1
            changed = Params(55, 15, 3, 1200)
            expected = apply(image, changed)
            apply(image, p)
            assert np.array_equal(apply(image, changed, reset=False), expected)
            bad = Params(20, 41, 0, 4096)
            assert lib.agc_weighted_validate_params(ct.byref(bad)) == -1
            print("PASS: 640x480/tiny frames, in-place/padded strides, flat stability, parameter-history reset and invalid settings")

            base = Params(20, 20, 0, 0)
            split_ws = lib.wm_new()
            try:
                lib.agc_weighted_state_reset(ws)
                for ceiling in (4096, 8192, 4096):
                    frame = rng.integers(0, ceiling, (480, 648), dtype=np.uint16)[:, :640]
                    expected = apply(np.minimum(frame, MAX), base, reset=False)
                    assert lib.agc_weighted_build_lut_u12(frame.ctypes.data_as(ptr), frame.strides[0],
                        640, 480, split_ws, ct.byref(base)) == 0
                    actual = np.empty_like(expected)
                    assert lib.agc_weighted_apply_lut_u12(frame.ctypes.data_as(ptr), frame.strides[0],
                        actual.ctypes.data_as(ptr), actual.strides[0], 640, 480, lib.wm_lut(split_ws)) == 0
                    assert np.array_equal(actual, expected)
                assert lib.agc_weighted_build_lut_u12(frame.ctypes.data_as(ptr), frame.strides[0],
                    640, 480, split_ws, ct.byref(bad)) == -1
            finally:
                lib.wm_drop(split_ws)
            print("PASS: clipping preserves the same RAW12 mapping")

            from adaptive_gain_checks import check_adaptive, check_nodes, scenes
            check_adaptive(lib, ws, apply, Params, WeightedTone, lut_reference, tone_apply)
            knots = np.r_[np.arange(0, 2048, 32), np.arange(2048, 4096, 128), 4096]
            for scene_name, frames in scenes():
                p = Params(12, 14, 0, 0, adaptive=1, memory=1)
                for index, frame in enumerate(frames):
                    apply(frame, p, reset=index == 0)
                    np.testing.assert_array_equal(native, np.bincount(frame.ravel(), minlength=4096))
                    assert np.all(lut[1:] >= lut[:-1]) and lut[-1] <= MAX, scene_name
                    t = WeightedTone()
                    lib.wm_tone(ws, frame.size, ct.byref(t))
                    caps = (ct.c_uint32 * 4096)()
                    lib.wm_caps(ws, caps)
                    check_nodes(t, np.asarray(caps, dtype=np.int64))
            # Identical background distribution, 10% hot area leaving and returning.
            def hot_scene(n):
                return np.concatenate((np.tile(np.arange(1800, 1810), (10000-n)//10),
                                       np.full(n, 1830))).astype(np.uint16).reshape(100, 100)

            for mode, high, span, adaptive in (("dynamic", 40, 30, 0), ("adaptive", 40, 30, 1),
                                               ("unlimited", 0, 0, 0)):
                drift, limits = [], []
                for memory in (0, 1):
                    p = Params(0, high, 13, span, adaptive=adaptive, minimum=23, maximum=45, memory=memory)
                    values = []
                    limits.append([])
                    for index, n in enumerate([1000, 500] + [0]*20 + [500, 1000]):
                        scene = hot_scene(n)
                        apply(scene, p, reset=index == 0)
                        limits[-1].append(lib.wm_slope_limit_q8(ws))
                        np.testing.assert_array_equal(native, np.bincount(scene.ravel(), minlength=4096))
                        t = WeightedTone()
                        lib.wm_tone(ws, scene.size, ct.byref(t))
                        assert np.all(np.diff(np.asarray(t.nodes, dtype=int)) >= 0)
                        values.append(tone_apply(np.arange(1800, 1810), t, knots).mean() * 255 / MAX)
                    drift.append(float(np.ptp(values)))
                print(f"Hot memory {mode} ISP background range off/on: {drift[0]:.3f}/{drift[1]:.3f} Gray")
                assert drift[1] <= drift[0] + 0.001
                if mode == "adaptive":
                    # The live 9 DN background triggers the noise guard immediately.
                    assert limits[0] == limits[1]
                    assert limits[1][0] == round(4.5 * MAX * 256 / 255)
                    assert limits[1][2:22] == [round(3.4 * MAX * 256 / 255)] * 20
                    assert drift[1] < 5.1
                else:
                    assert drift[1] < 1.0
                    assert drift[0] - drift[1] > 1.0
            high_narrow = np.clip(rng.normal(2427, 7.5, (480, 640)), 0, MAX).astype(np.uint16)
            apply(high_narrow, base)
            raw_lut = np.ctypeslib.as_array(lib.wm_lut(ws), shape=(4096,))
            tone = WeightedTone()
            lib.wm_tone(ws, high_narrow.size, ct.byref(tone))
            nodes = np.asarray(tone.nodes).astype(int)
            assert np.diff(nodes).min() >= 0 and nodes[0] >= 0 and nodes[-1] <= MAX
            cap = np.diff(knots) * (2 * MAX / 255) / (1 << tone.input_gain_shift)
            assert np.all(np.diff(nodes) <= np.ceil(cap))
            assert tone_cost(high_narrow, raw_lut, tone, knots) <= tone_cost(
                high_narrow, raw_lut, tone, knots, tone_sampled_nodes(raw_lut, tone, knots))
            full = apply(ramp, base)
            lib.wm_tone(ws, ramp.size, ct.byref(tone))
            fitted = tone_apply(ramp, tone, knots)
            assert np.max(np.abs(fitted - full.astype(float))) < 4
            print("PASS: dynamic tone fit remains monotone, gain-limited and no worse than direct sampling")

            # Crossing the old P2/P98 width threshold used to switch input scale
            # and change the same RAW value by more than 55 output gray levels.
            overlapping_dn = np.arange(3000, 3133)
            curves = []
            for high in (3132, 3133):
                lib.wm_linear_tone(3000, high, ct.byref(tone))
                curves.append(tone_apply(overlapping_dn, tone, knots))
            assert np.max(np.abs(curves[1] - curves[0])) < 3 * 16
            print("PASS: P1/P99 width crossing preserves a fixed x16 scale without the old brightness jump")

            # Offset/gain and ISP nodes must be paired through scene-range
            # transitions, including both ADC endpoints and gain thresholds.
            probe = np.asarray([[0, 1, 2000, 2100, 4095, 4096, 65535]], dtype=np.uint16)
            encoded = np.empty_like(probe)
            seen_shifts = set()
            for low in (0, 2000, 3000, 4094):
                for span in (1, 2, 7, 15, 31, 63, 127, 255, 511, 1023, 2047, 4095):
                    high = min(MAX, low + span)
                    lib.wm_linear_tone(low, high, ct.byref(tone))
                    raw = np.arange(low, high + 1)
                    expected = (raw - low) * MAX // (high - low)
                    error = np.max(np.abs(tone_apply(raw, tone, knots) - expected))
                    assert error < 4 * 16, (low, high, tone.input_offset_dn, tone.input_gain_shift, error)
                    assert tone.input_offset_dn <= low
                    assert (high - tone.input_offset_dn) * (1 << tone.input_gain_shift) <= MAX
                    seen_shifts.add(tone.input_gain_shift)
                    assert lib.agc_weighted_prepare_tone_u12(probe.ctypes.data_as(ptr), probe.strides[0],
                        encoded.ctypes.data_as(ptr), probe.shape[1], 1, ct.byref(tone)) == 0
                    np.testing.assert_array_equal(encoded, tone_input(probe, tone).astype(np.uint16) << 4)
            assert 0 in seen_shifts and 5 in seen_shifts and max(seen_shifts) >= 8
            print("PASS: dynamic offset/gain packing and paired curves across scene ranges and gain transitions")

            # Comparable to the supplied 2392..2465 low-contrast RAW, with a
            # non-linear CDF and no user Gain Limit. Dense normalized knots
            # preserve both contrast and individual output values.
            low_contrast = np.clip(rng.normal(2412, 22, (480, 640)), 2387, 2479).astype(np.uint16)
            cpu = apply(low_contrast, Params(0, 0, 0, 0))
            lib.wm_tone(ws, low_contrast.size, ct.byref(tone))
            predicted = tone_apply(low_contrast, tone, knots)
            assert tone.input_gain_shift >= 4
            assert np.mean(np.abs(predicted - cpu)) / 16 < 0.5
            assert np.max(np.abs(predicted - cpu)) / 16 < 2
            assert abs(np.diff(np.percentile(predicted, [1, 99]))[0] -
                       np.diff(np.percentile(cpu, [1, 99]))[0]) < 2 * 16
            nodes = np.asarray(tone.nodes).astype(int)
            assert np.all(np.diff(nodes) >= 0) and nodes.min() >= 0 and nodes.max() <= MAX
            raw_lut = np.ctypeslib.as_array(lib.wm_lut(ws), shape=(4096,))
            assert tone_cost(low_contrast, raw_lut, tone, knots) <= tone_cost(
                low_contrast, raw_lut, tone, knots, tone_sampled_nodes(raw_lut, tone, knots)) + 1e-5
            print("PASS: narrow-scene dynamic-grid fit; CPU LUT difference "
                  f"mean={np.mean(np.abs(predicted - cpu)) / 16:.3f}, "
                  f"max={np.max(np.abs(predicted - cpu)) / 16:.3f} gray")

            # Sparse darker shades retain a positive slope on the fixed x16 grid.
            detail_rng = np.random.default_rng(17)
            fabric = detail_rng.normal(3120, 11, (480, 640)).clip(0, MAX).astype(np.uint16)
            fabric[:4] = detail_rng.normal(3076, 4, (4, 640)).clip(0, MAX).astype(np.uint16)
            apply(fabric, base)
            lib.wm_tone(ws, fabric.size, ct.byref(tone))
            nodes = np.asarray(tone.nodes).astype(int)
            small_edge = np.diff(tone_apply(np.asarray([3068, 3072]), tone, knots))[0]
            assert small_edge > 0, small_edge
            cap = np.diff(knots) * (2 * MAX / 255) / (1 << tone.input_gain_shift)
            assert np.all(np.diff(nodes) >= 0) and np.all(np.diff(nodes) <= np.ceil(cap) + 1)

            ranks = (0, 2, 10, 30, 50, 70, 88, 90, 95, 99, 100)
            dns = (2387, 2393, 2395, 2398, 2412, 2422, 2434, 2436, 2454, 2465, 2479)
            ordinary_pixels = np.interp(np.linspace(0, 100, 480 * 640), ranks, dns)
            ordinary = np.rint(ordinary_pixels).astype(np.uint16).reshape(480, 640)

            # Sparse hot pixels retain monotone fitting with the fixed x16 input.
            heat_rng = np.random.default_rng(11)
            with_hot_object = heat_rng.normal(2278, 6, (480, 640)).clip(0, MAX).astype(np.uint16)
            with_hot_object.ravel()[:with_hot_object.size * 3 // 200] = 2500
            apply(with_hot_object, base)
            lib.wm_tone(ws, with_hot_object.size, ct.byref(tone))
            nodes = np.asarray(tone.nodes).astype(int)
            raw_lut = np.ctypeslib.as_array(lib.wm_lut(ws), shape=(4096,))
            assert tone_cost(with_hot_object, raw_lut, tone, knots) <= tone_cost(
                with_hot_object, raw_lut, tone, knots, tone_sampled_nodes(raw_lut, tone, knots))
            cap = np.diff(knots) * (2 * MAX / 255) / (1 << tone.input_gain_shift)
            assert np.all(np.diff(nodes) >= 0) and np.all(np.diff(nodes) <= np.ceil(cap) + 1)
            print("PASS: Tone Curve retains sparse detail and fits a small hot region at fixed x16")

            # Small, very hot region with transition pixels and a textured background.
            hot_tail = np.interp(np.linspace(0, 100, 640 * 480),
                [0, 2, 50, 90, 94, 95, 96, 97, 98, 99.9, 100],
                [2401, 2404, 2408, 2419, 2426, 2450, 2530, 2671, 2724, 2737, 2741]
            ).astype(np.uint16).reshape(480, 640)
            # Compare both distributions against the same scene-independent
            # reference, including the first update after a scene change.
            def current_lut():
                return np.ctypeslib.as_array(lib.wm_lut(ws), shape=(4096,)).astype(np.int64)

            curves = []
            for frame_case in (ordinary, hot_tail):
                raw = apply(frame_case, Params(20, 0, 0, 0))
                expected = lut_reference(frame_case, 20)
                np.testing.assert_array_equal(raw, expected[frame_case])
                curves.append(current_lut() * 256)
            for gain in (0, 10, 30, 50):
                params = Params(20, gain, 0, 0)
                limit = round(gain * MAX * 256 / 2550) if gain else MAX * 256
                for n, index in enumerate((0, 1, 1, 0)):
                    frame_case = (ordinary, hot_tail)[index]
                    apply(frame_case, params, reset=n == 0)
                    steps = np.diff(curves[index], prepend=0)
                    expected = (np.cumsum(np.minimum(steps, limit)) + 128) >> 8
                    np.testing.assert_array_equal(current_lut(), expected)
                assert apply(hot_tail, params).min() == 0
            print("PASS: Weighted uses current CDF and capped slopes on ordinary and hot scenes")

            # With clipping/gain limiting off, the old fit compressed this scene's
            # P1/P99 output span to about 60 gray levels despite a full-range LUT.
            full = apply(with_hot_object, Params(0, 0, 0, 0)).astype(float)
            lib.wm_tone(ws, with_hot_object.size, ct.byref(tone))
            nodes = np.asarray(tone.nodes).astype(int)
            fitted = tone_apply(with_hot_object, tone, knots)
            assert np.diff(np.percentile(fitted, [1, 99]))[0] > 100 * 16
            assert np.all(np.diff(nodes) >= 0) and nodes.min() >= 0 and nodes.max() <= MAX
            assert np.sqrt(np.mean((fitted - full) ** 2)) / 16 < 70
            print("PASS: constrained black/white fitting restores sparse-hot-scene contrast above 100 gray levels")

            for frame_case in (ramp, fabric, with_hot_object,
                               np.full((16, 17), 2000, dtype=np.uint16)):
                for gain in (0, 5, 20, 40):
                    apply(frame_case, Params(0, gain, 0, 800))
                    lib.wm_tone(ws, frame_case.size, ct.byref(tone))
                    nodes = np.asarray(tone.nodes).astype(int)
                    raw_lut = np.ctypeslib.as_array(lib.wm_lut(ws), shape=(4096,))
                    assert np.all(np.diff(nodes) >= 0) and nodes.min() >= 0 and nodes.max() <= MAX
                    assert tone_cost(frame_case, raw_lut, tone, knots) <= tone_cost(
                        frame_case, raw_lut, tone, knots, tone_sampled_nodes(raw_lut, tone, knots)) + 1e-5
                    if gain:
                        histogram = np.bincount(frame_case.ravel(), minlength=4096)
                        tail = max(1, frame_case.size // 100)
                        low = np.searchsorted(np.cumsum(histogram), tail)
                        high = MAX - np.searchsorted(np.cumsum(histogram[::-1]), tail)
                        effective_gain = gain * min(high - low, 800) / 800
                        cap = np.diff(knots) * effective_gain * MAX / 2550 / (1 << tone.input_gain_shift)
                        assert np.all(np.diff(nodes) <= np.ceil(cap) + 1)
            print("PASS: bounded tone fits preserve adaptive Gain Limit, monotonicity and the black/white objective")

            worker = lib.agc_weighted_worker_start(ramp.shape[1], ramp.shape[0])
            assert worker
            frame = np.zeros((ramp.shape[0], ramp.shape[1] + 8), dtype=np.uint16)[:, :ramp.shape[1]]
            frame[:] = ramp

            def update(params):
                lut = ct.POINTER(WeightedLut)()
                assert lib.agc_lut_worker_update_frame(worker, frame.ctypes.data_as(ptr), frame.strides[0],
                                                       ct.byref(params), None, ct.byref(lut), None) == 0
                return lut

            def wait_for_job():
                deadline = time.monotonic() + 2
                while lib.wm_busy(worker):
                    assert time.monotonic() < deadline
                    time.sleep(0.001)

            try:
                apply(ramp, base)
                expected = np.ctypeslib.as_array(lib.wm_lut(ws), shape=(4096,)).copy()
                assert not update(base)
                # The first nonblocking call may lose the lock to worker
                # startup. Keep the original frame until actually submitted.
                deadline = time.monotonic() + 2
                while not lib.wm_has_job(worker):
                    assert time.monotonic() < deadline
                    time.sleep(0.001)
                    assert not update(base)
                frame[:] = skew
                wait_for_job()
                lut = update(base).contents
                assert lut.revision == 1
                assert np.array_equal(np.asarray(lut.points), expected)

                # Full RAW12 capture must still clamp every UINT16 input.
                native = np.arange(65536, dtype=np.uint16).reshape(256, 256)
                raw12 = np.full((256, 260), 0xffff, dtype=np.uint16)
                assert lib.agc_weighted_apply_lut_u12(native.ctypes.data_as(ptr), native.strides[0],
                    raw12.ctypes.data_as(ptr), raw12.strides[0], 256, 256, lut.points) == 0
                np.testing.assert_array_equal(raw12[:, :256], expected[np.minimum(native, MAX)])
                assert np.all(raw12[:, 256:] == 0xffff)
                # Reset while a completed job is pending. The old job must never be published.
                wait_for_job()
                lib.agc_weighted_worker_reset(worker)
                frame[:] = narrow.mean()
                apply(frame, base)
                expected = np.ctypeslib.as_array(lib.wm_lut(ws), shape=(4096,)).copy()
                assert update(base).contents.revision == 1
                wait_for_job()
                lut = update(base).contents
                assert lut.revision == 2
                assert np.array_equal(np.asarray(lut.points), expected)

                # The next idle frame submits immediately and uses the current CDF.
                apply(frame, base, reset=False)  # The second flat job was submitted while publishing revision 2.
                frame[:] = ramp
                wait_for_job()
                assert update(base).contents.revision == 3
                apply(frame, base, reset=False)
                expected = np.ctypeslib.as_array(lib.wm_lut(ws), shape=(4096,)).copy()
                wait_for_job()
                lut = update(base).contents
                assert lut.revision == 4
                assert np.array_equal(np.asarray(lut.points), expected)
                wait_for_job()
                lib.agc_weighted_worker_reset(worker)
                frame[:] = np.arange(frame.shape[1], dtype=np.uint16) + 2387
                submitted = frame.copy()
                old_revision = update(base).contents.revision
                frame[:] = 3500  # The background job must retain its own input.
                wait_for_job()
                paired = update(base).contents
                assert paired.revision == old_revision + 1
                assert paired.tone.input_gain_shift > 0
                assert paired.tone.input_offset_dn <= submitted.min()
                assert (int(submitted.max()) - paired.tone.input_offset_dn) * (1 << paired.tone.input_gain_shift) <= MAX
                normalized = np.empty_like(submitted)
                assert lib.agc_weighted_prepare_tone_u12(submitted.ctypes.data_as(ptr), submitted.strides[0],
                    normalized.ctypes.data_as(ptr), submitted.shape[1], submitted.shape[0],
                    ct.byref(paired.tone)) == 0
                np.testing.assert_array_equal(normalized, tone_input(submitted, paired.tone).astype(np.uint16) << 4)

                # Switch the same worker through adaptive mapping into Linear.
                wait_for_job()
                frame[:] = submitted
                frame[:, frame.shape[1] // 2:] += 75
                params = Params(12, 14, 0, 0, adaptive=1)
                update(params)
                wait_for_job()
                paired = update(params).contents
                apply(frame, params)
                lib.wm_tone(ws, frame.size, ct.byref(tone))
                np.testing.assert_array_equal(np.asarray(paired.points), current_lut())
                assert bytes(paired.tone) == bytes(tone)
                # Exercise the real shared Histogram worker too, including
                # narrow input, full-range input and a flat-range result.
                h = HistogramParams(90, 1, 99, 0)
                for histogram_frame in (submitted, ramp, np.full_like(submitted, 2000)):
                    wait_for_job()
                    frame[:] = histogram_frame
                    lib.agc_weighted_worker_reset(worker)
                    h_lut = ct.POINTER(WeightedLut)()
                    assert lib.agc_lut_worker_update_frame(worker, frame.ctypes.data_as(ptr), frame.strides[0],
                        None, ct.byref(h), ct.byref(h_lut), None) == 0
                    wait_for_job()
                    assert lib.agc_lut_worker_update_frame(worker, frame.ctypes.data_as(ptr), frame.strides[0],
                        None, ct.byref(h), ct.byref(h_lut), None) == 0
                    assert h_lut
                    ordered = np.sort(np.minimum(histogram_frame, MAX), axis=None)
                    tail = max(1, ordered.size // 100)
                    lo, hi = int(ordered[tail - 1]), int(ordered[-tail])
                    codes = np.arange(MAX + 1)
                    expected = codes if hi == lo else np.clip((codes - lo) * MAX // (hi - lo), 0, MAX)
                    np.testing.assert_array_equal(np.asarray(h_lut.contents.points), expected)
                    h_tone = h_lut.contents.tone
                    if np.ptp(histogram_frame) == 0:
                        assert h_tone.input_offset_dn == 0 and h_tone.input_gain_shift == 0
                    elif np.ptp(histogram_frame) < 1024:
                        assert h_tone.input_gain_shift > 0
                    assert lib.agc_weighted_prepare_tone_u12(histogram_frame.ctypes.data_as(ptr),
                        histogram_frame.strides[0], normalized.ctypes.data_as(ptr),
                        histogram_frame.shape[1], histogram_frame.shape[0], ct.byref(h_tone)) == 0
                    np.testing.assert_array_equal(normalized, tone_input(histogram_frame, h_tone).astype(np.uint16) << 4)
                print("PASS: Weighted and Histogram background results publish matching normalization and curve data")

            finally:
                lib.agc_weighted_worker_stop(worker)
            print("PASS: background frame copy, consecutive updates and stale result rejection")
        finally:
            lib.wm_drop(ws)
            if os.name == "nt":
                import _ctypes
                _ctypes.FreeLibrary(lib._handle)
            del lib
            if dll_dir:
                dll_dir.close()


if __name__ == "__main__":
    main()
