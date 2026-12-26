"""Host fixtures for integration paths that still need a partial vendor SDK.

New unit tests should link whole modules. These helpers let existing constrained
HDAL simulations select functions by name without relying on neighboring code.
"""
from functools import lru_cache
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[2]


@lru_cache(None)
def source(path):
    return (ROOT / path).read_text(encoding="utf-8")


def pipeline(path):
    return source("Pipeline/" + path)


def definitions(text, *names):
    result = []
    for name in names:
        match = re.search(r"^[\w *]+\b" + re.escape(name) +
                          r"\([^;{}]*\)\s*\{(?:[^\n]*\}|.*?^\})", text, re.M | re.S)
        if not match:
            raise ValueError(f"Missing definition of {name}")
        result.append(match[0])
    return "\n".join(result) + "\n"


def declarations(text, *types):
    return "".join(re.search(r"^typedef (?:struct|enum) \{[^{}]*\} " + name + ";",
                             text, re.M)[0] + "\n" for name in types)


def writer_state():
    header = pipeline("Export/export_state.h")
    count = re.search(r"^enum \{ RAW_STAGE_COUNT .+$", pipeline("Export/export_status.h"), re.M)[0]
    return (declarations(header, "SNAPSHOT_WRITER", "RAW_RECORDING") + count +
            "\nstatic RAW_RECORDING g_raw_recording;\n")


def raw_mapping():
    return (declarations(pipeline("liveview_internal.h"), "RAW_CPU_READ", "RAW_CPU_ACCESS") +
            definitions(pipeline("Buffer/raw_buffer.c"), "raw_cpu_unmap", "raw_cpu_read_fixed",
                        "raw_cpu_open", "raw_cpu_read_open", "raw_cpu_read_close",
                        "raw_active_row", "copy_active_rows", "copy_active_raw_frame",
                        ) + definitions(pipeline("Processing/raw_pipeline.c"), "liveview_apply_bpr"))
