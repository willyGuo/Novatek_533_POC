"""NT533 RAW12 Weighted Mapping host numeric/reference tests; no board proof."""
import ctypes as ct
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

import numpy as np
import cv2

ROOT = Path(__file__).resolve().parents[1]
MAX = 4095


class Params(ct.Structure):
    _fields_ = [(name, ct.c_uint32) for name in
                ("clip", "high", "low", "span", "fast", "strength", "band_weight", "band_low", "band_high")]

    def __init__(self, clip, high, low, span, fast, strength, band_weight=10, band_low=90, band_high=99):
        super().__init__(clip, high, low, span, fast, strength, band_weight, band_low, band_high)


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


def fast_reference(image, tone, strength):
    raw = image.astype(float)
    p1, p99 = np.percentile(raw, [1, 99])
    center, span = (p1+p99)/2, max(8, p99-p1)
    gain = min(.8, 127.5/span) * MAX/255
    epsilon2 = max(.5, .12*span)**2
    ys, xs = np.arange(0, raw.shape[0], 4), np.arange(0, raw.shape[1], 4)
    sizes = np.diff(np.r_[ys, raw.shape[0]])[:, None] * np.diff(np.r_[xs, raw.shape[1]])

    def pool(a):
        return np.add.reduceat(np.add.reduceat(a, ys, axis=0), xs, axis=1) / sizes

    def box(a):
        return cv2.boxFilter(a, cv2.CV_64F, (13, 13), borderType=cv2.BORDER_REFLECT_101)

    mean = box(pool(raw-center))
    variance = np.maximum(box(pool((raw-center)**2))-mean**2, 0)
    slope = gain * epsilon2 * (strength/100) / (variance+epsilon2)
    offset = -slope*(center+mean)
    gx, gy = np.meshgrid((np.arange(raw.shape[1], dtype=np.float32)-1.5)/4,
                         (np.arange(raw.shape[0], dtype=np.float32)-1.5)/4)

    def up(a):
        return cv2.remap(box(a), gx, gy, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)

    residual = np.clip(up(slope)*raw+up(offset), -32*MAX/255, 32*MAX/255)
    base = np.interp(5+206*tone/MAX,
                    [0, 12, 28, 60, 90, 130, 170, 200, 255],
                    [0, 22, 48, 89, 115, 143, 170, 200, 255])
    base = np.floor(base*MAX/255+.5)
    return np.floor(np.clip(base+residual, 3*MAX/255, 246*MAX/255)+.5).astype(np.uint16)


def main():
    compiler = shutil.which(os.environ.get("CC", "gcc"))
    env = dict(os.environ)
    env["PATH"] = str(Path(compiler).parent) + os.pathsep + env.get("PATH", "")
    with tempfile.TemporaryDirectory(prefix="weighted_raw12_") as directory:
        tmp = Path(directory)
        unit = tmp / "host.c"
        source = (ROOT / "Enhancement/AGC/agc_weighted.c").as_posix()
        unit.write_text('#include "'+source+'"\n' + r'''
AGC_MODE agc_mode_get(void) { return AGC_MODE_OFF; }
void *wm_new(void) { return calloc(1,sizeof(AGC_WEIGHTED_WORKSPACE)); }
void wm_drop(AGC_WEIGHTED_WORKSPACE *ws) { agc_weighted_workspace_release(ws); free(ws); }
uint16_t *wm_lut(AGC_WEIGHTED_WORKSPACE *ws) { return ws->lut; }
uint32_t wm_band_factor(uint32_t i) {return weighted_band_factor_q8(i, 100, 132, 128);}
''', encoding="utf-8")
        library = tmp / ("weighted.dll" if os.name == "nt" else "weighted.so")
        neon_flags = (["-D__ARM_NEON=1", "-DWEIGHTED_NEON_EMULATION_TEST=1",
                       "-I", str(ROOT / "tests/neon_emulation")]
                      if "--neon-emulated" in sys.argv else [])
        subprocess.run([compiler, "-std=gnu11", "-O2", "-shared", "-fPIC", "-pthread", *neon_flags,
                        "-Wall", "-Wextra", "-Werror", str(unit), "-lm", "-o", str(library)],
                       env=env, check=True)
        if neon_flags:
            print("NEON conditional paths enabled with host lane emulation; not an ARM build")
        dll_dir = os.add_dll_directory(str(Path(compiler).parent)) if os.name == "nt" else None
        lib = ct.CDLL(str(library))
        lib.wm_band_factor.argtypes = [ct.c_uint32]
        lib.wm_band_factor.restype = ct.c_uint32
        lib.wm_new.restype = ct.c_void_p
        lib.wm_drop.argtypes = [ct.c_void_p]
        lib.agc_weighted_state_reset.argtypes = [ct.c_void_p]
        lib.agc_weighted_validate_params.argtypes = [ct.POINTER(Params)]
        ptr = ct.POINTER(ct.c_uint16)
        lib.wm_lut.argtypes = [ct.c_void_p]
        lib.wm_lut.restype = ptr
        lib.agc_weighted_apply_u12.argtypes = [ptr, ct.c_size_t, ptr, ct.c_size_t,
                                             ct.c_uint32, ct.c_uint32, ct.c_void_p, ct.POINTER(Params)]
        ws = lib.wm_new()

        def apply(image, params, *, reset=True, inplace=False):
            if reset:
                lib.agc_weighted_state_reset(ws)
            original = image.copy()
            out = image if inplace else np.full_like(image, 65535)
            rc = lib.agc_weighted_apply_u12(image.ctypes.data_as(ptr), image.strides[0],
                 out.ctypes.data_as(ptr), out.strides[0], image.shape[1], image.shape[0], ws, ct.byref(params))
            assert rc == 0, rc
            if not inplace:
                assert np.array_equal(image, original)
            assert out.max() <= MAX
            return out.copy()

        try:
            rng = np.random.default_rng(533)
            ramp = np.linspace(0, MAX, 64*96).astype(np.uint16).reshape(64, 96)
            skew = rng.integers(100, 3600, (64, 96), dtype=np.uint16)
            skew[:40] = 1000
            for image in (ramp, skew):
                for clip in (0, 5, 20, 1000):
                    params = Params(clip, 0, 0, 0, 0, 100)
                    result = apply(image, params)
                    expected = curve_reference(image, clip)
                    error = np.abs(result.astype(int)-expected.astype(int)).max()
                    assert error <= 1, (clip, error)
            print("PASS: 1024-bin clipping/redistribution and interpolated RAW12 vs independent reference (<=1 DN)")
            assert [lib.wm_band_factor(i) for i in (20, 25, 27, 31, 35)] == [256, 312, 384, 328, 256]
            base = Params(20, 20, 0, 0, 0, 100)
            band = Params(20, 20, 0, 0, 0, 100, 15, 90, 99)
            original = apply(ramp, base)
            result = apply(ramp, band, reset=False)
            assert np.any(original != result)
            assert np.array_equal(result, apply(ramp, band))
            assert np.array_equal(apply(ramp, base, reset=False), original)
            assert lib.agc_weighted_validate_params(ct.byref(Params(20,20,0,0,0,100,15,90,90))) < 0
            print("PASS: CDF taper, valid bounds and history reset in both switch directions")
            narrow = rng.integers(1000, 1400, (65, 53), dtype=np.uint16)
            for params in (Params(20, 20, 5, 800, 0, 100), Params(20, 20, 0, 0, 0, 100)):
                apply(narrow, params)
                lut = np.ctypeslib.as_array(lib.wm_lut(ws), shape=(4096,)).astype(int).copy()
                hist = np.bincount(narrow.ravel(), minlength=4096)
                tail = max(1, narrow.size//100)
                low = np.searchsorted(np.cumsum(hist), tail)
                high = MAX-np.searchsorted(np.cumsum(hist[::-1]), tail)
                span = high-low
                effective = params.high/10 if not params.span or span >= params.span else (
                    params.low*(params.span-span)+params.high*span)/(10*params.span)
                assert np.diff(lut).min() >= 0
                assert np.diff(lut).max() <= np.ceil(effective*MAX/255)+1
            print("PASS: interpolated Low/High gain limits, monotone base LUT")
            image = rng.integers(400, 3000, (65, 53), dtype=np.uint16)
            tone = apply(image, Params(20, 0, 0, 0, 0, 100))
            max_error = 0
            for strength in (0, 100, 200):
                p = Params(20, 0, 0, 0, 1, strength)
                result = apply(image, p)
                expected = fast_reference(image, tone.astype(float), strength)
                max_error = max(max_error, np.abs(result.astype(int)-expected.astype(int)).max())
                assert max_error <= 2, max_error
            print(f"PASS: Fast Optimize vs independent pooled/box-filter reference (max {max_error} DN)")
            p = Params(20, 20, 0, 0, 1, 100)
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
            assert lib.agc_weighted_apply_u12(original.ctypes.data_as(ptr), original.strides[0],
                padded_out.ctypes.data_as(ptr), padded_out.strides[0], 37, 23, ws, ct.byref(p)) == 0
            assert np.array_equal(padded_out[:, :37], expected)
            assert (padded_out[:, 37:] == 54321).all()
            assert lib.agc_weighted_apply_u12(original.ctypes.data_as(ptr), 75,
                padded_out.ctypes.data_as(ptr), padded_out.strides[0], 37, 23, ws, ct.byref(p)) == -1
            changed = Params(55, 15, 3, 1200, 1, 120)
            expected = apply(image, changed)
            apply(image, p)
            assert np.array_equal(apply(image, changed, reset=False), expected)
            bad = Params(20, 41, 0, 0, 1, 100)
            assert lib.agc_weighted_validate_params(ct.byref(bad)) == -1
            print("PASS: 640x480/tiny frames, in-place/padded strides, flat stability, parameter-history reset and invalid settings")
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
