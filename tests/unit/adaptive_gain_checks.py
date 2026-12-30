"""Native AGC reference and deterministic synthetic CPU/ISP comparison."""
import csv
import ctypes as ct
import os
from pathlib import Path

import numpy as np

DN = np.arange(4096)
GRAY = 255 / 4095
Q14 = 1 << 14
KNOTS = np.r_[np.arange(0, 2048, 32), np.arange(2048, 4097, 128)]
TAPS = np.convolve(np.ones(4096, dtype=np.int64), np.ones(5, dtype=np.int64), "same")


def detail_target(image, span, params, history, same):
    target = params.target
    flat = min(3*span, 60)
    if (not 6 < span < 48 or target <= flat or flat*10 >= span*params.maximum
            or params.minimum == params.maximum or target*10 <= span*params.minimum):
        history.pop("detail", None)
        return target
    if not same or "detail" not in history or history["reuse"]:
        h, w = image.shape
        r, c = np.indices(((h-2*(h//10))//12, (w-2*(w//10))//12))
        goal = 256
        if r.size >= 96:
            windows = np.lib.stride_tricks.sliding_window_view(image, (8, 8))
            blocks = windows[h//10+12*r+2*(c%3), w//10+12*c+2*(r%3)]
            means = blocks.clip(0,4095).reshape(-1,2,4,2,4).mean((2,4))
            votes = []
            for axis in (1,2):
                diff = np.diff(means, axis=axis).reshape(-1,2)
                strength = np.clip(np.min(abs(diff), axis=1)*16 - 12, 0, 16)
                votes.extend(np.prod(np.sign(diff), axis=1) * strength)
            opposite = np.minimum(votes, 0)
            net = sum(votes) - int(np.sqrt(32 * (opposite @ opposite)))
            score = int(max(0, net)*1000 / (16*len(votes)) + 0.5)
            goal = min(256, max(0, (score-4)*32))
        old = history.get("detail", goal) if same else goal
        history.update(detail=(3*old+goal+2)//4, reuse=False)
    else:
        history["reuse"] = True
    reduction = (target-flat) * (1-history["detail"]/256) * min(1, (48-span)/24)
    return target - np.floor(reduction * Q14 + 0.5) / Q14


def scene_quartiles(ordered, history, same):
    n = len(ordered)
    r = n // 200
    values = [ordered[i-r:i+r+1].mean() for i in (n//4, (n-1)//2, 3*n//4)]
    q = np.rint(values).astype(int)
    width = int(np.ptp(q))
    direction = 0
    if same:
        moved = np.count_nonzero(abs(q - history["q"]) > 6)
        diff = width - history["width"]
        direction = np.sign(diff) if abs(diff) > 12 else 0
        same = moved < 2 and not (direction and direction == history["pending"])
    history["pending"] = direction if same else 0
    history["cut"] = not same
    if not history["pending"]:
        history["width"] = width
    pivot = round(values[1] * 256)
    if same and history["transfer"]:
        prev = history["pivot"]
        motion = max(0, abs(pivot-prev)-128)
        pivot = prev + (1 if pivot > prev else -1) * ((motion+3)//4)
    history["pivot"] = pivot
    return q, same


def split_caps(caps, lo, mid, hi, params, history, same):
    pivot = history["pivot"]
    cold, warm = pivot - lo*256, hi*256 - pivot
    prior = history.get("transfer", 0)
    history["transfer"] = 0
    if hi-mid <= 6 or warm <= 6*256 or cold <= 2*warm:
        return
    base = int(caps[0])
    move = min(base * (cold-warm)//512, base * (cold-2*warm)//256)
    move = min(move * min(6*256, warm-6*256)//(6*256),
               (base - round(params.minimum * 25.6 / GRAY)) * cold//256,
               (round(params.maximum * 25.6 / GRAY) - base) * warm//256)
    if same and move > prior:
        move = prior + (move-prior+3)//4
    history["transfer"] = move
    # Integrate the two slopes over each DN, including a fractional crossing.
    cool = base - round(move*256/cold)
    hot = base + round(move*256/warm)
    share = np.clip(pivot/256 - np.arange(lo, hi), 0, 1)
    caps[lo+1:hi+1] = np.floor(cool*share + hot*(1-share) + 0.5)


def reference(image, params, raw_curve, history):
    h = np.bincount(image.ravel(), minlength=4096)
    tail = max(1, image.size // 100)
    lo, hi = np.searchsorted(h.cumsum(), [tail, image.size - tail + 1])
    # Keep reporting P1-P99 spans for comparison with previous runs.
    ordered = np.repeat(DN, h)
    def band(t, lower=False):
        pos = t - 1 if lower else image.size - t
        radius = t // 10
        return ordered[pos-radius:pos+radius+1].mean()
    top = round(band(max(1, image.size // 1000)))
    actual_lo, actual_hi = lo, hi
    p99 = band(tail)
    hi = round(p99)
    smooth = np.convolve(h, np.ones(5), "same") / TAPS
    density = np.minimum(1, smooth * np.count_nonzero(h) / image.size)
    if params.adaptive:
        key = (image.shape, params.clip, params.minimum, params.maximum, params.target, params.memory)
        q, same = scene_quartiles(ordered, history, history.get("key") == key)
        mid = int(q[1])
        p1 = band(tail, lower=True)
        lo = round(p1)
        if image.size >= 100:
            p2 = round(band(2*tail, lower=True))
            floor = p2 - max(6, mid - p2)
            if lo < floor:
                p1 = lo = floor
        live = lo, hi
        if same:
            if hi-lo >= 12:
                step = (hi-lo)//64 + 1
                lo = min(mid, max(int(ordered[0]), int(np.clip(lo, history["lo"]-step, history["lo"]+step))))
            def slew(value, old, lower, span):
                if old <= lo or span < 12:
                    return value
                delta = (old-int(lo))//64+1
                return max(lower, min(old+delta, max(old-delta, value)))
            hi = slew(hi, history["hi"], mid, hi-lo)
            top = slew(top, history["top"], hi, hi-lo)
        knots = ordered[[-max(1, image.size*n//100) for n in (15,10,3)]].astype(np.int64)*256
        if same and hi - lo >= 12:
            delta = knots - history["knots"]
            knots = history["knots"] + np.sign(delta)*np.minimum(256, (abs(delta)+3)//4)
        history["knots"] = np.maximum.accumulate(np.clip(knots, mid*256, hi*256))
        p85, p90, p97 = history["knots"]
        span = int(hi - lo)
        fractional = round((p99-p1)*Q14)/Q14
        width = fractional if span > 6 and live == (lo, hi) else span
        target = detail_target(image, width, params, history, same)
        gain = np.clip(target / max(width, 1), params.minimum / 10, params.maximum / 10)
        measured = fractional if 6 < span < 14 else span
        measured = min(13, max(6, measured))
        guard = min(measured, max(history["guard"], measured - 1)) if same else measured
        history["guard"] = guard
        gain = params.minimum / 10 + (gain - params.minimum / 10) * np.clip((guard - 6) / 6, 0, 1)
        gain = np.full(4096, gain)
    else:
        gain = np.full(4096, params.high / 10)
    caps = np.rint(gain * 256 / GRAY).astype(np.int64)
    if params.adaptive:
        if same and span > 6:
            old = history["gain"]
            if width >= 12 or caps[0] > 0.8 * old:
                step = max(128, (old+31)//32)
                caps = np.clip(caps, old-step, old+step)
        history.update(key=key, q=q, lo=lo, gain=int(caps[0]), hi=hi, top=top)
        split_caps(caps, lo, mid, hi, params, history, same)
    fresh = raw_curve(image, params.clip).astype(np.int64) * 256
    original = np.diff(fresh, prepend=0)
    limited = np.minimum(original, caps)
    excess = (original - limited).sum()
    inside = (DN > lo) & (DN <= top)
    room = (caps - limited) * inside
    if params.adaptive:
        room[hi+1:top+1] //= 2
    budget = min(excess, room.sum()) if params.adaptive else 0
    cumulative = limited.cumsum()
    if budget:
        cumulative += room.cumsum() * budget // room.sum()
    final = np.diff(cumulative, prepend=0)
    assert np.all((limited <= final) & (final <= caps))
    assert np.all(final - limited <= room)
    assert np.all(final[~inside] == limited[~inside])
    assert final.sum() == fresh[-1] - excess + budget <= 4095 * 256
    if params.adaptive:
        full = 4095 * 256
        guard = min(256, max(0, span - 24)*256//10)
        if "detail" in history:
            fade = min(12, 48-span)
            guard = guard * (256 - (256-history["detail"])*fade//12) // 256
        original_lut = (cumulative + 128) >> 8
        maximum = round(params.maximum * 25.6 / GRAY)
        if top-mid <= 6 or p85 >= top*256:
            guard = 0
        x = DN * 256 - 128
        weights = np.zeros_like(x)
        points = [p85, p90, p97, hi*256, top*256, (top+8)*256]
        gains = [0, 64, 192, 192, 90, 0]
        for a, b, left, right in zip(points, points[1:], gains, gains[1:]):
            if b > a:
                mask = (x >= a) & (x < b) & (x > p85)
                weights[mask] = (left*(b-x[mask]) + right*(x[mask]-a)) // (b-a)
        extra = np.minimum(final*weights//256, np.maximum(0, maximum-caps))*guard//256
        available = extra.sum()
        add = max(0, min(available, full - cumulative[-1], full * 220 // 255 - cumulative[top]))
        if same and add > history["add"]:
            add = history["add"] + (add-history["add"]+3)//4
        history["add"] = add
        if add > 0:
            shift = extra.cumsum() * add // available
            caps += np.diff(shift, prepend=0)
            cumulative += shift
            final = np.diff(cumulative, prepend=0)
            assert np.all(final <= caps) and caps.max() <= maximum
            assert cumulative[-1] <= full and cumulative[top] <= full * 220 // 255
            protected = x <= p85
            assert not shift[protected].any() and np.all(shift[top+8:] == add)
            np.testing.assert_array_equal(((cumulative + 128) >> 8)[protected], original_lut[protected])
    return caps, (cumulative + 128) >> 8, actual_lo, actual_hi, excess, budget, density, final.max()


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
    history = {}
    def run(frame, p, reset=True):
        if reset or not p.adaptive:
            history.clear()
        apply(frame, p, reset=reset)
        caps, expected, lo, hi, excess, budget, density, max_step = reference(frame, p, raw_curve, history)
        if p.adaptive:
            assert lib.wm_slope_limit_q8(ws) == caps[0]
            assert lib.wm_scene_changed(ws) == history["cut"]
        np.testing.assert_array_equal(lut, expected)
        tone = Tone()
        lib.wm_tone(ws, frame.size, ct.byref(tone))
        if p.adaptive:
            check_nodes(tone, caps)
            history["shift"] = tone.input_gain_shift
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
        return stats, cpu[frame[:96, :160]], isp[frame[:96, :160]]

    # At 640x480 P99.9 averages the 277th through 337th hottest samples.
    # Probe an empty gap: only redistribution can give its interior a slope.
    p = Params(12, 14, 0, 0, adaptive=1)
    for hot in (1, 276, 277, 306, 307, 308, 337, 2458):
        sample = np.full((480, 640), 1800, dtype=np.uint16)
        sample.flat[:hot] = 1850
        run(sample, p)
        assert lib.wm_slope_limit_q8(ws) == round(1.4 * 256 / GRAY)
        boundary = round(50 * min(61,max(0,hot-276)) / 61)
        assert (lut[1825] > lut[1824]) == (boundary >= 25)
    # Last case has P99=1800, P99.9=1850 and ample clipped excess.
    # Empty tail bins receive half of the 1.4 Gray/DN cap, within LUT rounding.
    assert abs((int(lut[1840]) - int(lut[1810])) * GRAY - 30 * 0.7) <= GRAY
    for span, gain in [(0, 2), (6, 2), (9, 5), (12, 8), (20, 8), (40, 4), (80, 2), (100, 2)]:
        p = Params(0, 20, 0, 0, adaptive=1, minimum=20, maximum=80)
        run(np.array([[1800, 1800 + span]], dtype=np.uint16), p)
        assert lib.wm_slope_limit_q8(ws) == round(gain * 256 / GRAY)
    p.target = 120
    run(np.array([[1800, 1840]], dtype=np.uint16), p)
    assert lib.wm_slope_limit_q8(ws) == round(3 * 256 / GRAY)
    print("PASS: P1-P99 global cap, noise guard, target and P99.9 redistribution")

    # One pixel moves the 615-sample P99 mean across the 2408.5 rounding
    # boundary. Both orders must keep the slope near the 8.5 DN estimate.
    p = Params(0, 80, 20, 0, adaptive=1, minimum=10, maximum=60, memory=1, target=120)
    frame = np.tile(2401 + np.arange(640, dtype=np.uint16)//20 % 7, (480, 1))
    frame.flat[:6400] = 2400
    frame.flat[-8000:] = 2408
    frame.flat[-3072:] = 2409
    for i, dn in enumerate((2409, 2408, 2409)):
        frame.flat[-3072] = dn
        run(frame, p, reset=i == 0)
        assert history["hi"] == dn
        actual = lib.wm_slope_limit_q8(ws) * GRAY / 256
        assert abs(actual - (1 + 5 * 2.5 / 6)) < 0.001

    def cap(span, offset=1800, reset=False):
        run(np.array([[offset, offset + span]], dtype=np.uint16), p, reset=reset)
        return lib.wm_slope_limit_q8(ws)

    minimum, maximum = round(256 / GRAY), round(6 * 256 / GRAY)
    assert cap(12, reset=True) == maximum
    assert cap(11) == maximum - (maximum + 31)//32  # small decrease
    assert cap(7) == round((1 + 5/6) * 256 / GRAY)  # fast noise protection
    for span in (6, 7, 6, 7):
        assert cap(span) == minimum
    assert cap(8) == minimum + (minimum + 31)//32
    assert cap(8, offset=2100) == round((1 + 5/3) * 256 / GRAY)  # scene cut
    assert cap(6, offset=2100) == minimum
    assert cap(7, offset=2100, reset=True) == round((1 + 5/6) * 256 / GRAY)
    print("PASS: fractional P99, 6/7 DN hysteresis, gain slew, fast drop and scene reset")

    # Partial detail (32/256) exercises the actual target division, not a
    # constant clipped Max. A one-pixel difference crosses 9.5 DN.
    ramp = np.tile(2401 + np.arange(640, dtype=np.uint16)//80, (480, 1))
    ramp.flat[:6400] = 2400
    ramp.flat[-8000:] = 2409
    ramp.flat[-3072:] = 2410
    gains = []
    for j, dn in enumerate((2410, 2409, 2410, 2409)):
        ramp.flat[-3072] = dn
        run(ramp, p, reset=j == 0)
        assert history["detail"] == 32 and history["hi"] == dn
        gains.append(lib.wm_slope_limit_q8(ws)*GRAY/256)
    assert np.ptp(gains) < 0.002

    # A single pixel on either side of 50% must not toggle the split.
    halves = np.repeat([2400, 2445, 2460], [5000, 3000, 2000]).astype(np.uint16).reshape(100, 100)
    for j, dn in enumerate((2400, 2445, 2400, 2445)):
        halves.flat[4999] = dn
        run(halves, p, reset=j == 0)
        assert not history["transfer"]
        if j == 0:
            initial = int(lut[2445])
        assert abs(int(lut[2445]) - initial) <= 1

    # A hot patch is already present. Crossing P25 must not clear the slew
    # limit and take its unsmoothed 100 DN width in one update.
    frame = np.full((480, 640), 2420, dtype=np.uint16)
    frame.flat[:76800] = 2400
    run(frame, p)
    frame.flat[-12000:] = 2500
    for dn in (2420, 2420, 2420, 2400, 2420, 2400):
        frame.flat[76800] = dn
        prev = history["gain"]
        run(frame, p, reset=False)
        assert not history["cut"] and abs(history["gain"]-prev) <= (prev+31)//32

    # Confirm a persistent width-only change. A large translation must
    # reset immediately, even if there was an unconfirmed width change.
    for j, (count, shift, cut) in enumerate(((2600, 0, True), (2400, 0, False),
            (2600, 0, False), (2400, 0, False), (2400, 0, True),
            (2600, 0, False), (2600, 300, True), (2600, 300, False))):
        frame = np.full((100, 100), 1820+shift, dtype=np.uint16)
        frame.flat[:count] -= 20
        run(frame, p, reset=j == 0)
        assert history["cut"] == cut
    print("PASS: fractional target, stable median, hot-patch P25 crossing and confirmed scene cuts")

    # Move an active pivot over an ISP knot. The independent cap check
    # above includes the mixed step and the actual 81-node curve.
    for j, mid in enumerate((2296, 2297, 2296, 2298, 2299, 2300, 2298, 2296)):
        frame = np.repeat([2238, mid, 2310], [2000, 6000, 2000]).astype(np.uint16).reshape(100, 100)
        run(frame, p, reset=j == 0)
        assert history["transfer"] and (j == 0 or not history["cut"])
        if j == 1:
            assert history["pivot"] == 2296*256+32

    # A single extreme pixel changes the fresh grid choice. Keep a
    # similarly accurate valid grid, but forget it on a workspace reset.
    stripe = np.tile(2400 + (np.arange(640, dtype=np.uint16)//10 % 2)*21, (480, 1))
    for j, dn in enumerate((2422, 2421, 2422, 2421)):
        stripe[-1, -1] = dn
        run(stripe, p, reset=j == 0)
        if j == 0:
            shift = history["shift"]
        assert history["shift"] == shift
    run(stripe, p)
    assert shift < history["shift"] <= 5
    print("PASS: fractional split budgets, valid grid retention and fresh grid after reset")

    # Sparse cold sky and a narrow warm facade. Verify both ramps, limits,
    # and the original cap outside P1..P99 against the full reference.
    p = Params(0, 40, 0, 0, adaptive=1, minimum=1, maximum=80, target=120)
    for cold, warm in [(26, 13), (32, 13), (49, 13), (58, 14), (60, 6), (60, 9), (95, 12)]:
        sample = np.repeat([2250, 2250+cold, 2250+cold+warm], [20, 60, 20]).astype(np.uint16).reshape(10, 10)
        run(sample, p)
        warm_span = (int(lut[2250+cold+warm]) - int(lut[2250+cold])) * GRAY
        if (cold, warm) in ((49, 13), (58, 14)):
            assert abs((int(lut[2250+cold])-int(lut[2250])) * GRAY - 60) < 0.1
            # P90 and P99 coincide on the 20% hot plateau. No extra slope.
            assert history["knots"][1] == history["hi"]*256
            assert abs(warm_span - 60) < 0.1
        if warm <= 6:
            assert abs(warm_span - 120 * warm / (cold+warm)) < 0.1
        if cold <= 2 * warm:
            assert warm_span >= 120 * warm / (cold+warm) - 0.1
    p.minimum, p.maximum = 17, 25
    run(sample, p)
    p.minimum, p.maximum = 1, 25
    run(sample, p)
    run(sample, Params(0, 40, 0, 0), reset=False)
    print("PASS: cold-tail contrast, noise guard, gain bounds and fixed-mode reset")

    # Full, partial, disabled and re-enabled in the same workspace.
    p = Params(0, 40, 0, 0, adaptive=1, minimum=1, maximum=80, target=120)
    for width in (200, 48, 36, 25, 24, 23, 200):
        frame = np.linspace(1800, 1800+width, 99).round().astype(np.uint16).reshape(1, 99)
        run(frame, p)
        endpoint = lut[1800+width] * GRAY
        if width <= 24:
            assert abs(endpoint - 120) < 0.1
        else:
            assert 120 < endpoint <= 220.1
            assert endpoint <= 120 + 90 * (width - (history["knots"][0]/256-1800))/width + 0.1
    p.target = 235
    run(frame, p)
    assert abs(lut[2000] * GRAY - 235) < 0.1
    print("PASS: protected P85, tapered slope boost and 220 Gray soft ceiling")

    # Move the bin at P90 without changing the scene.
    # Check fractional tracking and the hard limit on a large P90 jump.
    p.target = 90
    for j, (dn, expected) in enumerate([(1810, 0), (1811, 64), (1820, 320)]):
        frame = np.repeat([1800, 1808, 1810, dn, 1835, 1860],
                          [200, 8700, 100, 400, 550, 50]).astype(np.uint16).reshape(100,100)
        run(frame, p, reset=j == 0)
        assert history["knots"][1] == 1810*256 + expected
    assert history["hi"] == 1835 and history["top"] == 1860
    p.target = 120

    # One extra pixel crosses the P99 boundary. A growing hot patch must
    # slew the cap, while a translated scene must take its fresh cap at once.
    p = Params(0, 40, 0, 0, adaptive=1, minimum=1, maximum=80, target=120)
    bg = (2200 + np.arange(307200) % 65).astype(np.uint16).reshape(480,640)
    for j, count in enumerate((2700, 3071, 3072, 3500, 3500, 3500)):
        frame = bg.copy()
        frame.flat[:count] = 2500
        run(frame, p, reset=j==0)
        cap = lib.wm_slope_limit_q8(ws)
        if j:
            assert 0 < previous-cap <= max(128, (previous+31)//32)
        previous = cap
    run(frame+300, p, reset=False)
    assert lib.wm_slope_limit_q8(ws) < previous//2
    run(bg, p, reset=False)
    assert lib.wm_slope_limit_q8(ws) == round(120/64 * 256 / GRAY)

    # A receding hot tail leaves a slew-limited endpoint beyond the live
    # maximum. The CDF extension must ignore stale workspace contents.
    run(frame, p)
    lut[2265:] = 123
    run(bg, p, reset=False)
    assert history["top"] > int(bg.max())

    # Cross P1 in both directions while observing an unchanged background.
    # Include a cold patch near P2 to exercise the lower endpoint slew.
    p = Params(0, 80, 20, 0, adaptive=1, minimum=10, maximum=60, target=90)
    bg = (2200 + np.arange(307200) % 21).astype(np.uint16).reshape(480,640)
    for cold_dn in (2180, 1997):
        for j, count in enumerate((3071, 3072, 3071, 6144, 6200, 3071)):
            frame = bg.copy()
            frame.flat[:count] = cold_dn
            _, cpu, isp = run(frame, p, reset=j == 0)
            means = np.array([cpu[12:].mean(), isp[12:].mean()])
            if j in (1, 2):
                assert np.max(abs(means - previous)) < 1.0, (cold_dn, count, means, previous)
            previous = means
            if j == 0:
                assert history["lo"] >= 2190
    print("PASS: isolated cold patch, P1 crossing, P2 guard and lower endpoint slew")

    # Identical 12 DN histograms: shuffled pixels vs coherent vertical edges.
    p = Params(0, 10, 0, 0, adaptive=1, minimum=20, maximum=80, target=160)
    stripes = np.tile(np.repeat([2000,2012], 6), (480,54)).astype(np.uint16)[:, :640]
    noise = np.random.default_rng(533).permutation(stripes.ravel()).reshape(stripes.shape)
    run(stripes, p)
    assert history["detail"] == 256
    assert lib.wm_slope_limit_q8(ws) == round(8*256/GRAY)
    for j in range(12):
        run(noise, p, reset=False)
        if j == 0:
            assert history["detail"] == 256
    run(noise, p)
    assert history["detail"] == 0
    assert lib.wm_slope_limit_q8(ws) == round(3*256/GRAY)
    run(stripes+300, p, reset=False)
    assert history["detail"] == 256
    rng = np.random.default_rng(533)
    for sd in (2, 2.5, 3, 4, 6, 8):
        flat = np.rint(rng.normal(2300, sd, (480,640))).astype(np.uint16)
        run(flat, p)
        assert history["detail"] == 0
    # A faint vertical texture with 1..2 DN transitions and isolated tails.
    # A hard >2 DN threshold lost the texture at block boundaries.
    texture = (2000 + (np.arange(640)//5)%2*2).astype(np.uint16)
    texture = np.tile(texture, (480, 1))
    texture[:12] = 1994
    texture[-12:] = 2008
    for shift in range(12):
        run(np.roll(texture, shift, axis=1), p)
        assert history["detail"] == 256
    p.target = 24
    run(stripes, p)
    assert lib.wm_slope_limit_q8(ws) == round(2*256/GRAY)
    print("PASS: spatial detail, padded input, noise, cadence, scene reset and target ceiling")

    # Boundary windows, empty gaps, equal limits, saturated capacity, stale history.
    edge = np.repeat([0, 1, 2, 16, 4093, 4094, 4095], [18, 3, 20, 8, 6, 1, 44]).astype(np.uint16).reshape(10, 10)
    for low, high in ((0, 0), (14, 14), (14, 50), (0, 2550), (2550, 2550)):
        p = Params(0, 1, 1, 4095, adaptive=1, minimum=low, maximum=high)
        run(edge, p)
        run(np.full_like(edge, 4095), p)
    for setting in ("adaptive", "minimum", "maximum", "target"):
        p = Params(12, 14, 0, 0, adaptive=1)
        run(edge, p)
        setattr(p, setting, {"adaptive": 0, "minimum": 11, "maximum": 55, "target": 123}[setting])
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
            metrics, cpu_roi, isp_roi = [], [], []
            for index, frame in enumerate(frames):
                values, cpu, isp = run(frame, p, reset=index == 0)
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
