"""NT533 RAW12 Weighted Mapping host numeric/reference tests; no board proof."""
import ctypes as ct
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
MAX = 4095


class Params(ct.Structure):
    _fields_ = [(name, ct.c_uint32) for name in
                ("clip", "high", "low", "span", "lut_apply_mode", "cdf_mode")]

    def __init__(self, clip, high, low, span, lut_apply_mode=1, cdf_mode=0):
        super().__init__(clip, high, low, span, lut_apply_mode, cdf_mode)


class WeightedTone(ct.Structure):
    _fields_ = [("nodes", ct.c_uint16 * 81), ("input_offset_dn", ct.c_uint16),
                ("input_gain_shift", ct.c_uint16)]


class HistogramParams(ct.Structure):
    _fields_ = [(name, ct.c_uint32) for name in
                ("temporal_previous_percent", "percentile_low", "percentile_high",
                 "minimum_span_dn", "lut_apply_mode")]


class WeightedLut(ct.Structure):
    _fields_ = [("points", ct.c_uint16 * 4096), ("rawall_points", ct.c_uint16 * 4096),
                ("tone", WeightedTone), ("revision", ct.c_uint64)]


def curve_reference(image, clip):
    """Independent occupied-bin clipping, interval integration and interpolation."""
    native = np.bincount(image.ravel(), minlength=4096)
    grouped = native.reshape(1024, 4).sum(axis=1)
    occupied = np.flatnonzero(grouped)
    counts = grouped.copy()
    if clip:
        cap = max(1, round(image.size * clip / (10 * len(occupied))))
        counts = np.minimum(counts, cap)
        excess = min(int((grouped - counts).sum()), int((cap-counts[occupied]).sum()))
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
    intervals = counts[first:last] + counts[first+1:last+1]
    knots = np.r_[0, np.rint(np.cumsum(intervals) * MAX / intervals.sum())]
    positions = np.arange(first, last+1) * 4 + 1.5
    positions[0], positions[-1] = image.min(), image.max()
    return np.rint(np.interp(image, positions, knots)).astype(np.uint16)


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
        source = (ROOT / "Enhancement/AGC/agc_weighted.c").as_posix()
        unit.write_text('#include <stdlib.h>\n#include "'+source+'"\n' + r'''
void *wm_new(void) { return calloc(1,sizeof(AGC_WEIGHTED_WORKSPACE)); }
void wm_drop(AGC_WEIGHTED_WORKSPACE *ws) { free(ws); }
uint16_t *wm_lut(AGC_WEIGHTED_WORKSPACE *ws) { return ws->lut; }
uint32_t wm_shadow_lift_q8(const AGC_WEIGHTED_WORKSPACE *ws) { return ws->shadow_lift_q8; }
uint32_t wm_scene_lift_q8(const AGC_WEIGHTED_WORKSPACE *ws) { return ws->scene_lift_q8; }
uint32_t wm_slope_limit_q8(const AGC_WEIGHTED_WORKSPACE *ws) { return ws->tone_slope_limit_q8; }
const uint32_t *wm_histogram(AGC_WEIGHTED_WORKSPACE *ws) { return ws->histogram; }
uint16_t wm_cdf_dn(uint64_t cumulative, uint64_t total) {
    return weighted_cdf_dn(cumulative, total, weighted_cdf_scale(total));
}
void wm_tone(const AGC_WEIGHTED_WORKSPACE *ws, uint64_t pixels, AGC_WEIGHTED_TONE *tone) {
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
                        str(ROOT / "Pipeline/menu_input.c"),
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
        lib.wm_lut.argtypes = [ct.c_void_p]
        lib.wm_lut.restype = ptr
        lib.wm_shadow_lift_q8.argtypes = [ct.c_void_p]
        lib.wm_shadow_lift_q8.restype = ct.c_uint32
        lib.wm_scene_lift_q8.argtypes = [ct.c_void_p]
        lib.wm_scene_lift_q8.restype = ct.c_uint32
        lib.wm_slope_limit_q8.argtypes = [ct.c_void_p]
        lib.wm_slope_limit_q8.restype = ct.c_uint32
        lib.wm_histogram.argtypes = [ct.c_void_p]
        lib.wm_histogram.restype = ct.POINTER(ct.c_uint32)
        lib.agc_weighted_apply_lut_u12.argtypes = [
            ptr, ct.c_size_t, ptr, ct.c_size_t, ct.c_uint32, ct.c_uint32, ptr
        ]
        lib.agc_weighted_apply_lut_capture_u12.argtypes = [
            ptr, ct.c_size_t, ptr, ct.c_size_t, ptr, ct.c_size_t, ct.c_uint32, ct.c_uint32, ptr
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
            scene = np.repeat(np.array([1000, 1005, 1010, 1015], dtype=np.uint16),
                              [10, 60, 15, 15]).reshape(10, 10)
            weighted = Params(12, 0, 0, 0)
            he = Params(12, 0, 0, 0, cdf_mode=1)
            expected_he = apply(scene, he)
            expected_weighted = apply(scene, weighted)
            assert not np.array_equal(expected_he, expected_weighted)
            np.testing.assert_array_equal(apply(scene, he, reset=False), expected_he)
            np.testing.assert_array_equal(apply(scene, weighted, reset=False), expected_weighted)
            assert not apply(np.full_like(scene, 1000), he).any()
            assert lib.agc_weighted_validate_params(ct.byref(Params(12, 0, 0, 0, cdf_mode=2))) < 0
            print("PASS: switching HE and Weighted resets LUT history in both directions")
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
            for image in (ramp, skew):
                for clip in (0, 5, 20, 1000):
                    params = Params(clip, 0, 0, 0)
                    result = apply(image, params)
                    expected = curve_reference(image, clip)
                    error = np.abs(result.astype(int)-expected.astype(int)).max()
                    assert error <= 1, (clip, error)
            print("PASS: 1024-bin clipping/redistribution and interpolated RAW12 vs independent reference (<=1 DN)")
            for span in (16, 63, 64):
                image = np.tile(np.arange(2000, 2000 + span + 1, dtype=np.uint16), (64, 1))
                result = apply(image, Params(0, 0, 0, 0))
                expected = curve_reference(image, 0)
                assert np.max(np.abs(result.astype(int) - expected.astype(int))) <= 1
                assert result.min() == 0 and result.max() == MAX
            single_bin = np.tile(np.array([2000, 2001], dtype=np.uint16), (64, 16))
            result = apply(single_bin, Params(0, 0, 0, 0))
            np.testing.assert_array_equal(result, (single_bin - 2000) * MAX)
            assert not apply(np.full((16, 17), 2000, dtype=np.uint16), Params(0, 0, 0, 0)).any()
            print("PASS: narrow RAW spans use the full CDF without minimum-span blending; constant input maps to zero")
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
                for ceiling, apply_mode in ((4096, 1), (8192, 0), (4096, 1)):
                    frame = rng.integers(0, ceiling, (480, 648), dtype=np.uint16)[:, :640]
                    expected = apply(np.minimum(frame, MAX), base, reset=False)
                    comparison = Params(20, 20, 0, 0, lut_apply_mode=apply_mode)
                    assert lib.agc_weighted_build_lut_u12(frame.ctypes.data_as(ptr), frame.strides[0],
                        640, 480, split_ws, ct.byref(comparison)) == 0
                    actual = np.empty_like(expected)
                    assert lib.agc_weighted_apply_lut_u12(frame.ctypes.data_as(ptr), frame.strides[0],
                        actual.ctypes.data_as(ptr), actual.strides[0], 640, 480, lib.wm_lut(split_ws)) == 0
                    assert np.array_equal(actual, expected)
                assert lib.agc_weighted_build_lut_u12(frame.ctypes.data_as(ptr), frame.strides[0],
                    640, 480, split_ws, ct.byref(bad)) == -1
            finally:
                lib.wm_drop(split_ws)
            print("PASS: clipping and LUT apply mode switches preserve the same RAW12 LUT history")

            high_narrow = np.clip(rng.normal(2427, 7.5, (480, 640)), 0, MAX).astype(np.uint16)
            apply(high_narrow, base)
            raw_lut = np.ctypeslib.as_array(lib.wm_lut(ws), shape=(4096,))
            knots = np.r_[np.arange(0, 2048, 32), np.arange(2048, 4096, 128), 4096]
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

            # Ordinary scenes can use the higher slope without losing the dark
            # background that was readable at Gain Limit 2.0.
            ranks = (0, 2, 10, 30, 50, 70, 88, 90, 95, 99, 100)
            dns = (2387, 2393, 2395, 2398, 2412, 2422, 2434, 2436, 2454, 2465, 2479)
            ordinary_pixels = np.interp(np.linspace(0, 100, 480 * 640), ranks, dns)
            ordinary = np.rint(ordinary_pixels).astype(np.uint16).reshape(480, 640)
            probes = np.array([2398, 2434])
            apply(ordinary, base)
            baseline_lut = np.ctypeslib.as_array(lib.wm_lut(ws), shape=(4096,))
            baseline_levels = baseline_lut[probes].astype(int)
            assert lib.wm_scene_lift_q8(ws) == 0
            scene_params = Params(20, 30, 0, 0)
            ordinary_cpu = apply(ordinary, scene_params)
            ordinary_lut = np.ctypeslib.as_array(lib.wm_lut(ws), shape=(4096,)).astype(int)
            ordinary_levels = ordinary_lut[probes]
            assert abs(ordinary_levels[0] - baseline_levels[0]) <= 2 * 16, (
                baseline_levels, ordinary_levels)
            assert np.diff(ordinary_levels)[0] >= np.diff(baseline_levels)[0] + 25 * 16
            steps = np.diff(ordinary_lut)
            assert np.all((steps >= 0) & (steps <= np.ceil(3 * MAX / 255)))
            lib.wm_tone(ws, ordinary.size, ct.byref(tone))
            ordinary_display = tone_apply(ordinary, tone, knots)
            assert np.percentile(np.abs(ordinary_display - ordinary_cpu), 95) < 16
            fitted_levels = tone_apply(probes, tone, knots)
            assert abs(fitted_levels[0] - baseline_levels[0]) <= 2 * 16
            assert np.diff(fitted_levels)[0] >= np.diff(baseline_levels)[0] + 25 * 16
            print("PASS: ordinary scene retains background at higher Gain Limit in CPU and ISP paths")

            gray_q8 = 16 * 256
            scene_lift_history = [lib.wm_scene_lift_q8(ws)]
            assert 0 < scene_lift_history[0] <= 16 * gray_q8
            flat = np.full_like(ordinary, 2412)
            for _ in range(16):
                apply(flat, scene_params, reset=False)
                scene_lift_history.append(lib.wm_scene_lift_q8(ws))
            lift_steps = np.diff(scene_lift_history)
            assert np.all((-gray_q8 <= lift_steps) & (lift_steps <= 0))
            assert scene_lift_history[-1] == 0 and not apply(flat, scene_params).any()
            print("PASS: ordinary scene lift fades out on flat input at <=1 gray per update")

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
            original = curve_reference(hot_tail, 2)
            lifted = apply(hot_tail, Params(20, 0, 0, 0))
            background = hot_tail <= 2419
            assert np.median(lifted[background]) > np.median(original[background]) + 16 * 15
            lifted_lut = np.ctypeslib.as_array(lib.wm_lut(ws), shape=(4096,))
            assert np.min(np.diff(lifted_lut.astype(int))) >= 0
            cpu = apply(hot_tail, base)
            lib.wm_tone(ws, hot_tail.size, ct.byref(tone))
            display = tone_apply(hot_tail, tone, knots)
            assert np.median(display[background]) > 16 * 25
            assert np.median(display[hot_tail >= 2724]) > 16 * 150
            assert np.max(np.abs(display[background] - cpu[background])) < 16 * 4
            print("PASS: piecewise background lift leaves visible room detail and a distinct hot tail")

            shadow_params = Params(20, 40, 0, 0)
            apply(hot_tail, shadow_params)
            assert lib.wm_shadow_lift_q8(ws) == 16 * gray_q8
            assert lib.wm_scene_lift_q8(ws) == 0
            steps = np.diff(np.ctypeslib.as_array(lib.wm_lut(ws), shape=(4096,)).astype(int))
            assert np.all((steps >= 0) & (steps <= np.ceil(4 * MAX / 255)))

            quiet = np.minimum(hot_tail, 2423)
            quiet_output = apply(quiet, shadow_params)
            assert lib.wm_shadow_lift_q8(ws) == 0
            lift_history = [0]
            for _ in range(64):
                apply(hot_tail, shadow_params, reset=False)
                lift_history.append(lib.wm_shadow_lift_q8(ws))
            assert lift_history[-1] == 16 * gray_q8
            for _ in range(16):
                apply(quiet, shadow_params, reset=False)
                lift_history.append(lib.wm_shadow_lift_q8(ws))
            assert lift_history[-1] == 0
            assert np.max(np.abs(np.diff(lift_history))) <= gray_q8
            apply(hot_tail, shadow_params)
            np.testing.assert_array_equal(apply(quiet, shadow_params), quiet_output)
            assert lib.wm_shadow_lift_q8(ws) == 0
            print("PASS: shadow lift respects Gain Limit, fades over LUT updates, and resets with history")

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
                assert np.array_equal(np.asarray(lut.rawall_points), expected << 4)

                # Compare a packed preview against RAW12 capture followed by the old x16 step.
                native = np.arange(65536, dtype=np.uint16).reshape(256, 256)
                raw12 = np.empty_like(native)
                packed = np.full((256, 260), 0xffff, dtype=np.uint16)
                for out, table in ((raw12, lut.points), (packed, lut.rawall_points)):
                    assert lib.agc_weighted_apply_lut_u12(native.ctypes.data_as(ptr), native.strides[0],
                        out.ctypes.data_as(ptr), out.strides[0], native.shape[1], native.shape[0], table) == 0
                assert np.array_equal(packed[:, :256], raw12 << 4)
                assert np.all(packed[:, 256:] == 0xffff)
                print("PASS: packed CPU LUT equals RAW12 capture times 16 for every UINT16 input")

                # One capture pass must equal both separate passes, keep padding and allow in-place.
                fused_raw12 = np.full((256, 258), 0xeeee, dtype=np.uint16)
                fused_packed = np.full((256, 260), 0xffff, dtype=np.uint16)
                def capture_pass(source, capture, rawall):
                    return lib.agc_weighted_apply_lut_capture_u12(source.ctypes.data_as(ptr), source.strides[0],
                        capture.ctypes.data_as(ptr), capture.strides[0], rawall.ctypes.data_as(ptr),
                        rawall.strides[0], 256, 256, lut.points)
                assert capture_pass(native, fused_raw12, fused_packed) == 0
                assert np.array_equal(fused_raw12[:, :256], raw12) and np.all(fused_raw12[:, 256:] == 0xeeee)
                assert np.array_equal(fused_packed, packed)
                in_place = native.copy()
                fused_packed[:] = 0
                assert capture_pass(in_place, in_place, fused_packed) == 0
                assert np.array_equal(in_place, raw12) and np.array_equal(fused_packed[:, :256], raw12 << 4)
                in_place = native.copy()
                assert capture_pass(in_place, in_place, in_place) == -1
                assert capture_pass(native, fused_packed, fused_packed) == -1
                untouched = fused_raw12.copy()
                assert lib.agc_weighted_apply_lut_capture_u12(fused_packed.ctypes.data_as(ptr),
                    fused_packed.strides[0], fused_packed.ctypes.data_as(ptr), 512,
                    fused_raw12.ctypes.data_as(ptr), fused_raw12.strides[0], 256, 256, lut.points) == -1
                assert np.array_equal(in_place, native) and np.array_equal(fused_raw12, untouched)
                print("PASS: one CPU LUT capture pass equals separate RAW12 and x16 passes")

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
                assert np.array_equal(np.asarray(lut.rawall_points), expected << 4)

                # The next idle frame submits immediately and keeps the temporal LUT history.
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
                assert np.array_equal(np.asarray(lut.rawall_points), expected << 4)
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

                # Exercise the real shared Histogram worker too, including
                # narrow input, full-range input and a flat-range result.
                h = HistogramParams(90, 1, 99, 0, 1)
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
                    np.testing.assert_array_equal(np.asarray(h_lut.contents.rawall_points), expected << 4)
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
            print("PASS: background frame copy, consecutive updates, LUT history and stale result rejection")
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
