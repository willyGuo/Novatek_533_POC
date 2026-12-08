"""Host checks and optional byte parity with the saved offline RAW experiment.
No target CPU/FPS or real-motion quality proof.
"""
import argparse
import csv
import ctypes as ct
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import numpy as np
from raw_denoise_sources import Params, State, RAW_DENOISE_SOURCES

p = argparse.ArgumentParser()
p.add_argument('--cc', default='gcc')
p.add_argument('--simd', type=int, choices=(0, 1), default=0)
p.add_argument('--raw-dir', type=Path)
p.add_argument('--reference-dir', type=Path)
args = p.parse_args()
root = Path(__file__).resolve().parents[1]
cc = shutil.which(args.cc)
assert cc
env = os.environ.copy(); env['PATH'] = str(Path(cc).parent) + os.pathsep + env.get('PATH', '')
dll_path = os.add_dll_directory(str(Path(cc).parent)) if os.name == 'nt' else None

def check_noise(lib):
    rng = np.random.default_rng(539)
    frames = np.rint(10000 + rng.normal(0, 2.518, (512, 32, 48))).astype(np.uint16)
    input_sd = frames[160:, 4:-4, 4:-4].astype(np.float64).std()
    cases = [
        ('legacy50', Params(1, 16383, 1), np.sqrt(1 / 3), False),
        *((f'mean_{size}', Params(1, 16383, 1, 1, size), 1 / size, True) for size in (3, 5, 9)),
        ('mean_3_legacy50', Params(1, 16383, 1, 1, 3), 1 / np.sqrt(27), False),
        ('protected87p5', Params(0, 12, 2, 0, 0, 1, 875, 200, 1, 3), np.sqrt(1 / 15), False),
        ('mean_5_protected90', Params(0, 12, 2, 1, 5, 1, 900, 200, 1, 3), 1 / (5 * np.sqrt(19)), False),
    ]
    for name, params, expected_ratio, reset_each in cases:
        state = State()
        q8_samples, output_samples = [], []
        try:
            for index, frame in enumerate(frames):
                image = frame.copy()
                if reset_each:
                    lib.raw_temporal_denoise_reset(ct.byref(state))
                result = lib.raw_temporal_denoise_process(ct.byref(state), image.ctypes.data,
                    image.strides[0], image.shape[1], image.shape[0], (index + 1) * 33000, ct.byref(params))
                assert result == (2 if index == 0 or reset_each else 1)
                if index >= 160:
                    history = np.ctypeslib.as_array(ct.cast(state.history, ct.POINTER(ct.c_uint32)),
                        shape=(image.size,)).reshape(image.shape)
                    q8_samples.append(history[4:-4, 4:-4].astype(np.float64) / 256)
                    output_samples.append(image[4:-4, 4:-4].copy())
            internal_sd = np.std(q8_samples)
            output_sd = np.std(output_samples)
            np.testing.assert_allclose(internal_sd / input_sd, expected_ratio, rtol=0.05)
            print(f'PASS: synthetic {name}: input SD={input_sd:.4f}, '
                  f'history SD={internal_sd:.4f}, UINT16 output SD={output_sd:.4f} DN')
        finally:
            lib.raw_temporal_denoise_destroy(ct.byref(state))


with tempfile.TemporaryDirectory(prefix='raw_temporal_', ignore_cleanup_errors=True) as tmp:
    tmp = Path(tmp)
    common = [cc, f'-DRAW_SPATIAL_SIMD={args.simd}', '-std=c99', '-O2', '-Wall', '-Wextra', '-Werror', '-D__LINUX', '-I', str(root)]
    exe = tmp/'unit.exe'
    unit_object = tmp/'filter_unit.o'
    subprocess.run(common + ['-Dmalloc=raw_test_malloc', '-Dfree=raw_test_free', '-c', RAW_DENOISE_SOURCES[0],
        '-o', str(unit_object)], check=True, env=env)
    subprocess.run(common + ['-DRAW_TEMPORAL_TEST_ALLOCATOR', str(root/'tests/test_raw_temporal_denoise.c'),
        str(unit_object), *RAW_DENOISE_SOURCES[1:], '-pthread', '-o', str(exe)], check=True, env=env)
    subprocess.run([str(exe)], check=True, env=env)
    dll = tmp/'filter.dll'
    subprocess.run(common + ['-shared', '-fPIC', *RAW_DENOISE_SOURCES, '-pthread', '-o', str(dll)], check=True, env=env)
    lib = ct.CDLL(str(dll))
    lib.raw_temporal_denoise_process.argtypes = [ct.POINTER(State), ct.c_void_p, ct.c_size_t,
        ct.c_uint32, ct.c_uint32, ct.c_uint64, ct.POINTER(Params)]
    lib.raw_temporal_denoise_destroy.argtypes = [ct.POINTER(State)]
    lib.raw_temporal_denoise_reset.argtypes = [ct.POINTER(State)]
    check_noise(lib)
    if args.raw_dir:
        assert args.reference_dir
        with (args.raw_dir/'summary.csv').open(encoding='utf-8-sig', newline='') as f:
            metadata = list(csv.DictReader(f))
        for name, threshold, shift in [('light_T8_prev50', 8, 1), ('medium_T12_prev75', 12, 2), ('strong_T16_prev87p5', 16, 3)]:
            state = State(); params = Params(1, threshold, shift)
            for item in metadata:
                file = item['raw_file']
                a = np.fromfile(args.raw_dir/file, dtype='<u2').reshape(480, 640)
                timestamp = int(item['capture_unix_ms']) * 1000
                assert lib.raw_temporal_denoise_process(ct.byref(state), a.ctypes.data, 1280, 640, 480,
                    timestamp, ct.byref(params)) > 0
                expected = np.fromfile(args.reference_dir/name/file, dtype='<u2').reshape(a.shape)
                np.testing.assert_array_equal(a, expected, err_msg=file)
            lib.raw_temporal_denoise_destroy(ct.byref(state))
            print(f'PASS: {name}, {len(metadata)} production-C frames exactly match offline reference')
    if os.name == 'nt':
        import _ctypes
        _ctypes.FreeLibrary(lib._handle)
if dll_path: dll_path.close()
