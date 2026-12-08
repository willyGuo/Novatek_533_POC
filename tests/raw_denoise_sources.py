import ctypes as ct
from pathlib import Path

RAW_DENOISE_DIR = Path(__file__).resolve().parents[1] / 'Enhancement' / 'Denoise'
RAW_DENOISE_SOURCES = [
    str(RAW_DENOISE_DIR / 'raw_temporal_denoise.c'),
    str(RAW_DENOISE_DIR / 'Spatial' / 'raw_spatial_denoise.c'),
    str(RAW_DENOISE_DIR / 'Temporal' / 'raw_temporal_kernel.c'),
]


class Params(ct.Structure):
    _fields_ = [(name, ct.c_uint32) for name in (
        'legacy_enable', 'threshold', 'shift', 'spatial_enable', 'spatial_kernel_size',
        'motion_protection_enable', 'motion_history_permille', 'motion_strong_threshold',
        'motion_hysteresis', 'motion_hold', 'motion_history_limit_dn', 'legacy_history_limit_dn')]


class State(ct.Structure):
    _fields_ = [('history', ct.c_void_p), ('capacity', ct.c_size_t), ('width', ct.c_uint32),
                ('height', ct.c_uint32), ('time', ct.c_uint64), ('valid', ct.c_int), ('params', Params),
                ('motion', ct.c_void_p), ('motion_capacity', ct.c_size_t),
                ('spatial_rows', ct.c_void_p), ('spatial_width_capacity', ct.c_size_t),
                ('previous_raw', ct.c_void_p), ('previous_raw_capacity', ct.c_size_t),
                ('spatial_input_copy', ct.c_void_p), ('spatial_copy_capacity', ct.c_size_t),
                ('legacy_history', ct.c_void_p), ('legacy_history_capacity', ct.c_size_t)]
