"""Native AGC reference and deterministic synthetic CPU/ISP comparison."""
import csv
import ctypes as ct
import os
from pathlib import Path

import numpy as np

DN = np.arange(4096)
GRAY = 255 / 4095
KNOTS = np.r_[np.arange(0, 2048, 32), np.arange(2048, 4097, 128)]
TAPS = np.convolve(np.ones(4096, dtype=np.int64), np.ones(5, dtype=np.int64), "same")


def reference(image, params, raw_curve, history):
    h = np.bincount(image.ravel(), minlength=4096)
    tail = max(1, image.size // 100)
    lo, hi = np.searchsorted(h.cumsum(), [tail, image.size - tail + 1])
    # Keep reporting P1-P99 spans for comparison with previous runs.
    adaptive_hi = np.searchsorted(h[::-1].cumsum(), max(1, image.size // 1000))
    inside = (DN > lo) & (DN <= 4095 - adaptive_hi)
    smooth = np.convolve(h, np.ones(5), "same") / TAPS
    density = np.minimum(1, smooth * np.count_nonzero(h) / image.size)
    if params.adaptive:
        gain = (params.minimum + (params.maximum - params.minimum) * (1 - density) * inside) / 10
    else:
        gain = np.full(4096, params.high / 10)
    caps = np.rint(gain * 256 / GRAY).astype(np.int64)
    fresh = raw_curve(image, params.clip).astype(np.int64) * 256
    history = fresh if history is None else (90 * history + 10 * fresh + 50) // 100
    original = np.diff(history, prepend=0)
    limited = np.minimum(original, caps)
    excess = (original - limited).sum()
    room = (caps - limited) * inside
    budget = min(excess, room.sum()) if params.adaptive else 0
    cumulative = limited.cumsum()
    if budget:
        cumulative += room.cumsum() * budget // room.sum()
    final = np.diff(cumulative, prepend=0)
    assert np.all((limited <= final) & (final <= caps))
    assert np.all(final[~inside] == limited[~inside])
    assert final.sum() == history[-1] - excess + budget <= 4095 * 256
    return history, caps, (cumulative + 128) >> 8, lo, hi, excess, budget, density, final.max()


def check_nodes(tone, caps):
    # Independently integrate the raw cap prefix at fractional knot coordinates.
    raw = tone.input_offset_dn + KNOTS / (1 << tone.input_gain_shift)
    prefix = np.r_[0, caps[1:].cumsum()]
    allowed = np.diff(np.interp(raw, DN, prefix)) / 256
    nodes = np.asarray(tone.nodes, dtype=int)
    assert 0 <= nodes[0] <= nodes[-1] <= 4095
    assert np.all((np.diff(nodes) >= 0) & (np.diff(nodes) <= allowed))


def scenes():
    rng = np.random.default_rng(533)
    for name in ("flat", "blackbody", "low_contrast", "bimodal", "multimodal", "hot_tail", "switch"):
        frames = []
        for t in range(12):
            data = np.full((480, 640), 1800.0)
            if name == "low_contrast":
                data[:, 320:] += 9
            elif name == "bimodal":
                data[:, 320:] += 44
            elif name == "multimodal":
                data[:, 240:480] += 29
                data[:, 480:] += 82
            elif name == "hot_tail":
                data[:, 320:] += 44
                data[-24:, -32:] = 4088
            elif name == "switch":
                data[:, 320:] += 12 if t < 4 or t >= 9 else 52
            if name != "flat":
                data += rng.normal(0, 1.25, data.shape)
            frames.append(np.rint(data).clip(0, 4095).astype(np.uint16))
        yield name, frames


def check_adaptive(lib, ws, apply, Params, Tone, raw_curve, tone_apply):
    lut = np.ctypeslib.as_array(lib.wm_lut(ws), shape=(4096,))
    def run(frame, p, history=None, reset=True):
        apply(frame, p, reset=reset)
        hist, caps, expected, lo, hi, excess, budget, density, max_step = reference(frame, p, raw_curve, history)
        np.testing.assert_array_equal(np.ctypeslib.as_array(lib.wm_history(ws), (4096,)), hist)
        if p.adaptive:
            np.testing.assert_array_equal(np.ctypeslib.as_array(lib.wm_caps(ws), (4096,)), caps)
        else:
            assert not lib.wm_caps(ws)
        np.testing.assert_array_equal(lut, expected)
        tone = Tone()
        lib.wm_tone(ws, frame.size, ct.byref(tone))
        if p.adaptive:
            check_nodes(tone, caps)
        cpu = lut.astype(float) * GRAY
        isp = tone_apply(DN, tone, KNOTS) * GRAY
        slope = np.diff(isp, prepend=isp[0])
        dense = density == 1
        over = np.maximum(0, slope - caps * (GRAY / 256))
        if p.adaptive:
            assert over.max() < 1e-9
        error = isp - cpu
        h = np.bincount(frame.ravel(), minlength=4096)
        coords = (DN - tone.input_offset_dn) * (1 << tone.input_gain_shift)
        saturated = h[(coords < 0) | (coords > 4095)].sum() / frame.size
        stats = dict(outside_grid_pct=100*saturated, cpu_span=cpu[hi]-cpu[lo], isp_span=isp[hi]-isp[lo],
                     max_q8_step=max_step*GRAY/256, max_lut_step=np.diff(cpu).max(), excess=excess*GRAY/256,
                     redistributed=budget*GRAY/256, isp_rmse=np.sqrt(h @ (error**2) / frame.size),
                     isp_max_error=np.abs(error[h > 0]).max(), isp_max_over=over.max(),
                     dense_max_over=over[dense].max(initial=0))
        return hist, stats, cpu[frame[:96, :160]], isp[frame[:96, :160]]

    # At 640x480 the 307th hottest sample controls the adaptive upper bound.
    # Probe an empty gap: only redistribution can give its interior a slope.
    p = Params(12, 14, 0, 0, adaptive=1)
    for hot in (1, 306, 307, 308, 2458):
        sample = np.full((480, 640), 1800, dtype=np.uint16)
        sample.flat[:hot] = 1850
        run(sample, p)
        caps = np.ctypeslib.as_array(lib.wm_caps(ws), (4096,))
        assert caps[1800] == caps[1851] == round(1.4 * 256 / GRAY)
        assert caps[1825] == round((5.0 if hot >= 307 else 1.4) * 256 / GRAY)
        assert (lut[1825] > lut[1824]) == (hot >= 307)
    print("PASS: P1-P99.9 caps and redistribution at 306/307 hot pixels")

    # Boundary windows, empty gaps, equal limits, saturated capacity, stale history.
    edge = np.repeat([0, 1, 2, 16, 4093, 4094, 4095], [18, 3, 20, 8, 6, 1, 44]).astype(np.uint16).reshape(10, 10)
    for low, high in ((0, 0), (14, 14), (14, 50), (0, 2550), (2550, 2550)):
        p = Params(0, 1, 1, 4095, adaptive=1, minimum=low, maximum=high)
        run(edge, p)
        run(np.full_like(edge, 4095), p)
    for setting in ("adaptive", "minimum", "maximum"):
        p = Params(12, 14, 0, 0, adaptive=1)
        run(edge, p)
        setattr(p, setting, {"adaptive": 0, "minimum": 11, "maximum": 55}[setting])
        run(edge // 2, p, reset=False)
    p = Params(12, 1, 1, 4095, adaptive=1)
    run(edge, p)
    saved = lut.copy()
    run(edge, Params(12, 999, 0, 0, adaptive=1))
    np.testing.assert_array_equal(saved, lut)

    rows, details = [], []
    for name, frames in scenes():
        for label, adaptive in (("A", 0), ("C", 1)):
            p = Params(12, 14, 0, 0, adaptive=adaptive)
            history, metrics, cpu_roi, isp_roi = None, [], [], []
            for index, frame in enumerate(frames):
                history, values, cpu, isp = run(frame, p, history, index == 0)
                metrics.append(values)
                cpu_roi.append(cpu)
                isp_roi.append(isp)
                details.append(dict(scene=name, cdf="Weighted", mode=label, frame=index, **values,
                                    cpu_bg_std=cpu.std(), isp_bg_std=isp.std(),
                                    cpu_bg_mean=cpu.mean(), isp_bg_mean=isp.mean()))
            row = dict(scene=name, cdf="Weighted", mode=label)
            for key in metrics[0]:
                reducer = max if "max" in key else np.mean
                row[key] = reducer([m[key] for m in metrics])
            for route, stack in (("cpu", cpu_roi), ("isp", isp_roi)):
                row[route+"_bg_std"] = np.mean(np.std(stack, axis=(1, 2)))
                row[route+"_temporal"] = np.mean(np.std(stack, axis=0))
            rows.append(row)
        a, c = rows[-2:]
        assert a["redistributed"] == 0
        assert c["cpu_span"] >= a["cpu_span"]
        if name == "bimodal":
            assert c["cpu_span"] > a["cpu_span"] and c["redistributed"] > 0
        if name == "hot_tail":
            assert c["isp_rmse"] < 1 and c["isp_span"] > 0.95*c["cpu_span"]
        if name == "flat":
            assert c["cpu_span"] == c["cpu_temporal"] == c["redistributed"] == 0
    if os.getenv("AGC_REPORT_DIR"):
        root = Path(os.environ["AGC_REPORT_DIR"])
        root.mkdir(parents=True, exist_ok=True)
        for filename, records in (("adaptive_gain.csv", rows), ("adaptive_gain_frames.csv", details)):
            with (root / filename).open("w", newline="", encoding="utf-8") as stream:
                writer = csv.DictWriter(stream, fieldnames=records[0], lineterminator="\n")
                writer.writeheader()
                for record in records:
                    writer.writerow({k: round(v, 6) if isinstance(v, float) else v for k, v in record.items()})
    print("PASS: adaptive Q8 reference, ISP budgets, mode resets and 7 synthetic Weighted sequences with fixed and adaptive gain")
