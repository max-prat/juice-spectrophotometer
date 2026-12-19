"""LED warm-up / cool-down test: how much does LED temperature move the signal, and how
long must the LED rest before the next scan?

Also available as option 4 in spectro_session.py's test menu.

Phases (blank cuvette in place, one LED at a time):
  1. Auto-expose, then switch to a SHORT probe exposure (higher gain, <= 0.4 s per SMUX
     step) so each probe reading barely heats the LED itself.
  2. Dark probe (LED at 0 %), then the LED rests for `rest` s -> 4 cold baseline probes,
     15 s apart so the probes themselves don't warm the LED.
  3. WARM-UP: LED held on continuously at 100 % for `heat` s, probing back to back.
     Default `heat`: 20 s for the white LED (a real scan keeps it on ~17.6 s) and 5 s for
     the UV LED (a real scan keeps it on ~1 s). UV is probed every 0.1 s (`interval`): the
     probe exposure is shortened (~20 ms per SMUX step, gain raised to fill the smaller full
     scale) until one reading fits the interval, and the same exposure is used in every
     phase so all readings compare to the same cold baseline. White probes as fast as its
     normal probe exposure allows (~1-1.5 s per reading). The real scan time (3 x the auto-exposure time per SMUX step, from the same
     settings a measurement uses) is saved and drawn as a red line on the warm-up plot.
  4. COOL-DOWN: LED off; probes at 1, 2, 3, 5, 7, 10, 15 ... s up to `cool` s.

Metrics per channel (signal relative to the cold baseline):
  scan_drift_pct     change at the real scan time (the drift inside one real scan); with
                     dense data, from a straight line through the points within +/-0.25 s
  scan_dA            the absorbance error that drift would give, -log10(1 + drift)
  droop_pct          change after `heat` s on (negative = output fell as the LED warmed)
  tau_warm_s         time constant of the warm-up change
  deficit0_pct       offset at the first cool-down probe (~1 s after switch-off)
  cool_A/B, tau      two-term cool-down fit (see below); tau_slow is the main recovery
  recovered_s        first probe time after which the offset stays inside the tolerance
                     (+2 x probe noise, so one noisy probe doesn't count as unsettled)
  model_wait_s       last time the fitted cool-down curve is outside the tolerance
The recommended wait is the largest of recovered_s / model_wait_s over all channels.
Tolerance: an absorbance error dA corresponds to a signal change of 1 - 10^-dA
(dA = 0.001 -> 0.23 %).

The figure (PNG 150 dpi + SVG) shows the channels the juice model uses (white: 450-600 nm).
Red line (warm-up): LED-on time of a real scan, from the session logs of real measurements next
to this script (concentration series, single measurements); without logs it falls back to this
run's own exposure. The real pause before the next scan is printed (not drawn).
Cool-down (main figure) is fitted with A exp(-k t) + B exp(-m t), A and B of opposite sign (a fast
term and a slow one pulling in opposite directions; t = time since LED off). The summary gives
cool_A_pct / cool_tau_fast_s (= 1/k) and cool_B_pct / cool_tau_slow_s (= 1/m). Two terms are
always used. Boundary conditions: the fast rate k is held within 0.75-1.5 1/s (K_MIN/K_MAX,
tau_fast 0.67-1.33 s), tau_slow >= 3 x tau_fast (no cancelling twin terms), A and B non-zero; ">" on tau_slow = still recovering at the end of the window. Warm-up curves are fitted with
c + A (1 - exp(-t / tau_warm)); tau_warm_s is that fit (">" = still rising at the end).

Usage:
  python3 led_thermal.py /dev/cu.usbmodemXXXX --led white [--rest 120 --heat 20 --cool 300]
  python3 led_thermal.py /dev/cu.usbmodemXXXX --led uv [--rest 120 --heat 5 --interval 0.1 --cool 300]
  python3 led_thermal.py --analyse thermal_white_20261216_170000.csv [--tol 0.001] [--scan-s 17.6]
"""
import argparse
import csv
import glob
import json
import os
import re
import sys
import time
from datetime import datetime

import numpy as np

UV_WL = [405, 425]
WHITE_WL = [450, 475, 515, 550, 555, 600, 640, 690, 745, 855]
COOL_DELAYS = [1, 2, 3, 5, 7, 10, 15, 20, 30, 45, 60, 90, 120, 180, 240, 300,
               420, 600, 900, 1200]
MAX_PROBE_STEP_S = 0.4         # integration per SMUX step for probe readings
PROBE_TARGET = 50000           # counts aimed for at the probe exposure
STEP_S = 2.78e-6
BASELINE_N, BASELINE_GAP_S = 4, 15
DEFAULT_HEAT = {"white": 20.0, "uv": 5.0}     # s; a real scan: white ~17.6 s, UV ~1 s
DEFAULT_INTERVAL = {"white": None, "uv": 0.1}  # s between warm-up probes (None = back to back)
FAST_BASELINE_N, FAST_BASELINE_GAP_S = 8, 8    # short probes are noisier: average more
MIN_PROBE_STEP_S = 0.003                       # shortest integration per SMUX step we allow
PLOT_WL = {"white": [450, 475, 515, 550, 555, 600],   # white channels used by the juice model
           "uv": [405, 425]}
REAL_TESTS = ("Concentration series", "Single measurement")   # sessions that count as real use


def real_timing(led, folder=None):
    """LED-on time per real scan and the pause until the same LED's next scan, from the
    session logs of real measurements (concentration series, single measurements) in the
    sub-folders next to this script. Returns dict(on_s, pause_med, pause_p10, pause_p90, n) or None."""
    folder = folder or os.path.dirname(os.path.abspath(__file__))
    name = "UV" if led == "uv" else "white"
    on, pauses = [], []
    line_re = re.compile(r"^(\S+ \S+) OUT\s+scan - (UV|white) LED, ~([\d.]+) s")
    for log in sorted(glob.glob(os.path.join(folder, "*", "*.log"))):
        real, last = False, None
        for ln in open(log, errors="ignore"):
            if "INFO --- test:" in ln:
                real, last = any(t in ln for t in REAL_TESTS), None
                continue
            m = line_re.match(ln)
            if not (real and m and m.group(2) == name):
                continue
            t, dur = datetime.fromisoformat(m.group(1)).timestamp(), float(m.group(3))
            if last is not None:
                pauses.append(t - (last[0] + last[1]))
            on.append(dur)
            last = (t, dur)
    if not on or not pauses:
        return None
    return {"on_s": float(np.median(on)), "pause_med": float(np.median(pauses)),
            "pause_p10": float(np.percentile(pauses, 10)),
            "pause_p90": float(np.percentile(pauses, 90)), "n": len(pauses)}


def fit_cool(t, y, tau_max):
    """Fit y = A exp(-(t - t[0]) / tau) (decay back to the cold baseline) by a log grid over
    tau with least squares for A. Works on every channel, also small or noisy ones where the
    old log-linear fit gave up. Returns (A, tau, resolved)."""
    if len(t) < 3:
        return np.nan, np.nan, False
    taus = np.logspace(np.log10(0.2), np.log10(tau_max), 300)
    best = None
    for tau in taus:
        e = np.exp(-(t - t[0]) / tau)
        A = float(e @ y / (e @ e))
        sse = float(np.sum((y - A * e) ** 2))
        if best is None or sse < best[0]:
            best = (sse, A, tau)
    _, A, tau = best
    return A, float(tau), bool(tau < 0.9 * tau_max)


MIN_TAU_RATIO = 3.0     # slow term must be >= 3x slower than the fast one (no cancelling twins)
K_MIN, K_MAX = 0.75, 1.5   # fast rate k (1/s) is constrained to this range (tau_fast 0.67-1.33 s)


def fit_cool2(t, y, tau_max, n=70):
    """Fit y = A exp(-k t) + B exp(-m t), A and B of OPPOSITE sign, always two terms
    (k > m: A is the fast term, B the slow one), t = time since the LED went off.
    Boundary condition: the fast rate k is constrained to K_MIN..K_MAX (0.75-1.5 1/s); the slow
    rate m is free (tau_slow >= 3 x tau_fast, up to tau_max). Grid over both time constants,
    linear least squares for A and B.
    Returns dict(A, k, B, m, two, resolved); resolved is False when the slow time constant runs
    into the grid edge (cool-down too short to see the end of the recovery)."""
    t, y = np.asarray(t, float), np.asarray(y, float)
    if len(t) < 5:
        return None
    fast_taus = np.linspace(1 / K_MAX, 1 / K_MIN, 41)        # k = 0.75 ... 1.5 1/s
    taus = np.logspace(np.log10(1 / K_MAX), np.log10(tau_max), n)
    E = {tau: np.exp(-t / tau) for tau in np.r_[fast_taus, taus]}
    best = None
    for ratio in (MIN_TAU_RATIO, 1.5, 1.05):           # relax only if no opposite-sign pair exists
        for tf in fast_taus:                           # fast, k within K_MIN..K_MAX
            for ts in taus[taus >= ratio * tf]:        # slow, longer
                X = np.column_stack([E[tf], E[ts]])
                (A, B), *_ = np.linalg.lstsq(X, y, rcond=None)
                if A * B >= 0 or min(abs(A), abs(B)) < 1e-9:   # opposite signs, both non-zero
                    continue
                sse = float(np.sum((y - X @ (A, B)) ** 2))
                if best is None or sse < best[0]:
                    best = (sse, A, tf, B, ts)
        if best is not None:
            break
    if best is None:                                   # cannot happen with real data; say so
        print("   ! no two-term fit with opposite, non-zero A and B was found")
        return None
    _, A, tf, B, ts = best
    return {"A": float(A), "k": 1 / tf, "B": float(B), "m": 1 / ts, "two": True,
            "resolved": bool(ts < 0.9 * tau_max)}


def cool_curve(f, x):
    out = f["B"] * np.exp(-f["m"] * x)
    if f["two"]:
        out = out + f["A"] * np.exp(-f["k"] * x)
    return out


def fit_warm(t, y, tau_max):
    """Fit y = c + A (1 - exp(-t / tau)) by a log grid over tau (linear least squares for c, A).
    Returns (c, A, tau, resolved); resolved is False when tau runs into the grid edge (the run
    was too short to see the curve level off)."""
    if len(t) < 4:
        return np.nan, np.nan, np.nan, False
    taus = np.logspace(np.log10(0.2), np.log10(tau_max), 300)
    best = None
    for tau in taus:
        X = np.column_stack([np.ones_like(t), 1 - np.exp(-t / tau)])
        coef, *_ = np.linalg.lstsq(X, y, rcond=None)
        sse = float(np.sum((y - X @ coef) ** 2))
        if best is None or sse < best[0]:
            best = (sse, coef[0], coef[1], tau)
    _, c, A, tau = best
    return float(c), float(A), float(tau), bool(tau < 0.9 * tau_max)
SCAN_SMUX_STEPS = 3                            # a real scan = 3 SMUX steps per LED


def meta_path(csv_path):
    return csv_path[:-4] + "_meta.json" if csv_path.endswith(".csv") else csv_path + "_meta.json"


# ---------------------------------------------------------------- acquisition
def _probe_exposure(ser, ss, led, settings, idx, cmd, max_step_s=MAX_PROBE_STEP_S):
    """Raise gain / shorten integration so a probe reading is short but well exposed.
    max_step_s caps the integration per SMUX step; the gain is raised to fill the full scale."""
    part = "uv" if led == "uv" else "white"
    gain_idx = int(round(np.log2(settings[f"{part}_gain"] * 2)))
    astep = int(settings[f"{part}_astep"])
    ss.set_exposure(ser, part, gain_idx, astep)    # size the probe from the real-scan exposure
    peak = np.nanmax(ss.run_scan(ser, cmd)[idx])
    fill = peak / (100 * (astep + 1))
    while gain_idx < 12 and fill * 2 <= 0.9:
        gain_idx, fill = gain_idx + 1, fill * 2
    steps = min(PROBE_TARGET / max(fill, 1e-9), max_step_s / STEP_S, 100 * 65535)
    astep = max(int(round(steps / 100)) - 1, 0)
    s = ss.set_exposure(ser, part, gain_idx, astep)
    print(f"   probe exposure: gain {s[f'{part}_gain']:g}x, ASTEP {astep}, "
          f"{s[f'{part}_ms']:.0f} ms/step, LED on ~{3 * s[f'{part}_ms'] / 1000:.1f} s per probe, "
          f"expect ~{fill * 100 * (astep + 1):.0f} counts")
    return s


def run(ser, led, rest=120, heat=None, cool=300, prefix="", interval="default"):
    """Run the test on an open, READY serial port. Returns the CSV path.
    heat=None -> DEFAULT_HEAT for this LED (20 s white, 5 s UV).
    interval: seconds between warm-up probes ("default" -> DEFAULT_INTERVAL; None = back to back)."""
    import spectro_session as ss

    if heat is None:
        heat = DEFAULT_HEAT[led]
    if interval == "default":
        interval = DEFAULT_INTERVAL[led]
    n_base, gap_base = (FAST_BASELINE_N, FAST_BASELINE_GAP_S) if interval else (BASELINE_N, BASELINE_GAP_S)
    probe_info = {}
    part = "uv" if led == "uv" else "white"
    scan_s = None

    wl = UV_WL if led == "uv" else WHITE_WL
    cmd = b"v" if led == "uv" else b"w"
    idx = [int(np.flatnonzero(ss.WL == w)[0]) for w in wl]
    path = f"{prefix + '_' if prefix else ''}thermal_{led}_{datetime.now():%Y%m%d_%H%M%S}.csv"

    def bright(pct):
        if led == "uv":
            ss.set_brightness(ser, 100, pct)
        else:
            ss.set_brightness(ser, pct, 100)

    def hold(pct):
        if led == "uv":
            ss.set_hold(ser, 0, pct)
        else:
            ss.set_hold(ser, pct, 0)

    input(f"\nWarm-up / cool-down ({led} LED): insert the BLANK cuvette and close the cap, "
          "then press Enter... ")
    print(f"   ~{(rest + heat + cool) / 60 + 1:.0f} min in total")
    rows = []
    try:
        hold(0)
        bright(100)
        settings = ss.get_settings(ser, b"a")
        scan_s = SCAN_SMUX_STEPS * settings[f"{part}_ms"] / 1000   # LED-on time of a real scan
        print(f"   a real scan keeps the {led} LED on ~{scan_s:.1f} s "
              f"({SCAN_SMUX_STEPS} x {settings[f'{part}_ms']:.0f} ms); heating for {heat:.0f} s")
        if interval:
            # shorten the probe until one reading (3 SMUX steps + overhead) fits the interval
            budget = 0.6 * interval / 3
            for attempt in range(4):
                pe = _probe_exposure(ser, ss, led, settings, idx, cmd, max_step_s=budget)
                durs = []
                for _ in range(3):
                    a = time.time()
                    ss.run_scan(ser, cmd)
                    durs.append(time.time() - a)
                took = float(np.median(durs))
                print(f"   one probe takes {took * 1000:.0f} ms (target {interval * 1000:.0f} ms)")
                if took <= interval or budget <= MIN_PROBE_STEP_S:
                    break
                budget = max(MIN_PROBE_STEP_S, budget * 0.9 * interval / took)
            if took > interval:
                print(f"   ! cannot reach {interval:g} s per probe; probing as fast as possible "
                      f"(~{took:.2f} s)")
            probe_info = {"probe_s": took, "probe_step_ms": pe.get(f"{part}_ms"),
                          "probe_gain": pe.get(f"{part}_gain")}
        else:
            _probe_exposure(ser, ss, led, settings, idx, cmd)

        bright(0)
        dark = ss.run_scan(ser, cmd)[idx]           # LED-off reading at probe settings
        bright(100)

        def probe(phase, t0):
            a = time.time()
            c = ss.run_scan(ser, cmd)[idx] - dark
            b = time.time()
            rows.append([phase, f"{(a + b) / 2 - t0:.2f}"] + [f"{v:.0f}" for v in c])
            return c

        print(f"Resting {rest:.0f} s with the LED off...")
        time.sleep(rest)
        t0 = time.time()
        for _ in range(n_base):                      # spaced out so the probes don't warm the LED
            probe("baseline", t0)
            time.sleep(gap_base)
        print("   cold baseline: " + "  ".join(f"{w}={v}" for w, v in zip(wl, rows[-1][2:])))

        print(f"Warm-up: LED held on for {heat:g} s"
              + (f", one probe every {interval:g} s..." if interval else "..."))
        hold(100)
        t0 = time.time()
        k = 0
        while time.time() - t0 < heat:
            c = probe("warm", t0)
            if interval:                             # pace the probes on a fixed grid
                k += 1
                wait = t0 + k * interval - time.time()
                if wait > 0:
                    time.sleep(wait)
                else:
                    k = int((time.time() - t0) / interval)   # fell behind: resync
        tw = [float(r[1]) for r in rows if r[0] == "warm"]
        if len(tw) > 1:
            dt = np.diff(tw)
            probe_info.update(warm_points=len(tw), warm_dt_median_s=round(float(np.median(dt)), 3),
                              warm_dt_max_s=round(float(dt.max()), 3))
            print(f"   {len(tw)} warm-up points, median spacing {np.median(dt):.3f} s "
                  f"(max {dt.max():.3f} s)")
        print("   end of warm-up: " + "  ".join(f"{w}={v:.0f}" for w, v in zip(wl, c)))

        hold(0)
        t0 = time.time()
        print(f"Cool-down: LED off, probing for {cool:.0f} s...")
        for d in [d for d in COOL_DELAYS if d <= cool]:
            wait = t0 + d - time.time()
            if wait > 0:
                time.sleep(wait)
            c = probe("cool", t0)
            print(f"   {d:5.0f} s: " + "  ".join(f"{w}={v:.0f}" for w, v in zip(wl, c)))
    finally:
        hold(0)
        bright(100)
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["phase", "t_s"] + [f"c_{x}" for x in wl])
            w.writerows(rows)
        with open(meta_path(path), "w") as f:
            json.dump({"led": led, "rest_s": rest, "heat_s": heat, "cool_s": cool,
                       "interval_s": interval, "real_scan_s": scan_s, **probe_info}, f, indent=1)
        print(f"Saved {path} (+ {os.path.basename(meta_path(path))})")
    return path


def acquire(port, led, rest, heat=None, cool=300, interval="default"):
    import serial
    import spectro_session as ss
    with serial.Serial(port, 115200, timeout=2) as ser:
        ss.wait_ready(ser)
        return run(ser, led, rest, heat, cool, interval=interval)


# ---------------------------------------------------------------- analysis
def _tau(t, y, floor):
    """Time constant from a log-linear fit of |y| where it is above the noise floor."""
    m = np.abs(y) > floor
    if m.sum() < 3:
        return np.nan
    slope = np.polyfit(t[m], np.log(np.abs(y[m])), 1)[0]
    return -1 / slope if slope < 0 else np.nan


def analyse(path, tol_A=0.001, scan_s=None):
    """scan_s: real-scan LED-on time (s) for the red line; read from <csv>_meta.json if not given."""
    if scan_s is None and os.path.exists(meta_path(path)):
        with open(meta_path(path)) as f:
            scan_s = json.load(f).get("real_scan_s")
    with open(path) as f:
        rows = list(csv.DictReader(f))
    chans = [k for k in rows[0] if k.startswith("c_")]
    led = "uv" if any(ch in ("c_405", "c_425") for ch in chans) else "white"
    rt = real_timing(led)
    if rt:                                        # real-use LED-on time beats this run's own
        scan_s = rt["on_s"]
    phase = np.array([r["phase"] for r in rows])
    t = np.array([float(r["t_s"]) for r in rows])
    tol = 100 * (1 - 10 ** (-tol_A))              # % signal change allowed

    summary, curves = [], {}
    for ch in chans:
        y = np.array([float(r[ch]) for r in rows])
        base = y[phase == "baseline"]
        S0, noise = base.mean(), 100 * base.std(ddof=1) / base.mean()
        rel = 100 * (y / S0 - 1)                    # % vs cold baseline
        floor = max(3 * noise, 0.02)

        w, tw = rel[phase == "warm"], t[phase == "warm"]
        if scan_s and len(w) and tw[0] <= scan_s <= tw[-1]:
            near = np.abs(tw - scan_s) <= 0.25      # dense (fast-probe) data: local line, less noise
            if near.sum() >= 3:
                at_scan = float(np.polyval(np.polyfit(tw[near], w[near], 1), scan_s))
            else:
                at_scan = float(np.interp(scan_s, tw, w))
            dA_scan = float(-np.log10(1 + at_scan / 100))
        else:
            at_scan = dA_scan = np.nan
        n_end = max(len(w) // 10, 1)
        droop = w[-n_end:].mean() if len(w) else np.nan
        wc, wA, tau_w, w_ok = fit_warm(tw, w, tau_max=10 * max(tw.max(), 1)) if len(w) else (np.nan,) * 3 + (False,)

        c, tc = rel[phase == "cool"], t[phase == "cool"]
        d0 = c[0] if len(c) else np.nan
        cf = fit_cool2(tc, c, tau_max=10 * max(tc.max(), 1)) if len(c) else None
        c_ok = bool(cf and cf["resolved"])
        outside = np.flatnonzero(np.abs(c) > tol + 2 * noise)   # allow for probe noise
        if len(c) == 0:
            rec = np.nan
        elif len(outside) == 0:
            rec = 0.0
        elif outside[-1] + 1 < len(c):
            rec = tc[outside[-1] + 1]
        else:
            rec = np.inf                              # never settled inside the window
        if c_ok:                                       # last time the fitted curve is outside tol
            xs_m = np.linspace(tc.min(), 20 / cf["m"], 4000)
            out_m = np.flatnonzero(np.abs(cool_curve(cf, xs_m)) > tol)
            model = float(xs_m[out_m[-1]]) if len(out_m) else 0.0
        else:
            model = 0.0

        summary.append({"channel_nm": ch[2:], "baseline_counts": round(S0),
                        "noise_pct": round(noise, 3), "scan_drift_pct": round(at_scan, 3),
                        "scan_dA": round(dA_scan, 5), "droop_pct": round(droop, 3),
                        "tau_warm_s": (round(tau_w, 1) if w_ok else f">{tw.max():.0f}") if np.isfinite(tau_w) else "nan",
                        "deficit0_pct": round(d0, 3),
                        "cool_A_pct": float(f"{cf['A']:.4g}") if cf else "nan",
                        "cool_tau_fast_s": float(f"{1 / cf['k']:.4g}") if cf else "nan",
                        "cool_B_pct": float(f"{cf['B']:.4g}") if cf else "nan",
                        "cool_tau_slow_s": ((round(1 / cf["m"], 1) if c_ok else f">{tc.max():.0f}")
                                            if cf else "nan"), "recovered_s": rec,
                        "model_wait_s": round(model, 1)})
        curves[ch] = (tw, w, tc, c, cf, (wc, wA, tau_w))

    out = path.replace(".csv", "_summary.csv")
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(summary[0]))
        w.writeheader()
        w.writerows(summary)

    keys = list(summary[0])
    print("\n" + "  ".join(f"{k:>15}" for k in keys))
    for s in summary:
        print("  ".join(f"{str(s[k]):>15}" for k in keys))

    model_ch = [s for s in summary if int(s["channel_nm"]) in PLOT_WL.get(led, [])] or summary
    waits = [max(s["recovered_s"], s["model_wait_s"]) for s in model_ch]   # model channels only
    rec_wait = max(waits)
    if np.isinf(rec_wait):
        print(f"\nThe signal had not settled within ±{tol:.2f} % by the end of the cool-down "
              "window - run again with a longer --cool.")
    else:
        print(f"\nRecommended wait after the LED has been on {t[phase == 'warm'].max():.0f} s: "
              f"~{rec_wait:.0f} s (keeps the LED-temperature error below {tol_A} A = ±{tol:.2f} %)."
              "\nThis is for a full heat soak; after one normal scan the wait is shorter.")
    if scan_s:
        worst = max(summary, key=lambda s: abs(s["scan_drift_pct"]) if np.isfinite(s["scan_drift_pct"]) else -1)
        if np.isfinite(worst["scan_drift_pct"]):
            print(f"Within one real scan ({scan_s:.1f} s on) the largest drift is "
                  f"{worst['scan_drift_pct']:+.3f} % at {worst['channel_nm']} nm "
                  f"(= {worst['scan_dA']:+.4f} A if blank and sample saw different LED temperatures).")
    print(f"Saved {out}")
    if rt:
        print(f"Real {led} scans (session logs): LED on ~{rt['on_s']:.1f} s, then off "
              f"{rt['pause_med']:.0f} s before the next one (median; 10-90 %: "
              f"{rt['pause_p10']:.0f}-{rt['pause_p90']:.0f} s, {rt['n']} pauses)")
    plot(path, curves, tol, rec_wait, scan_s, led=led, real=rt)
    return summary


def plot(path, curves, tol, rec_wait, scan_s=None, led=None, real=None):
    import matplotlib.pyplot as plt
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 4.5))
    keep = [f"c_{w}" for w in PLOT_WL.get(led, [])] or list(curves)
    shown = {ch: v for ch, v in curves.items() if ch in keep}
    for i, (ch, (tw, w, tc, c, cf, (wc, wA, tau_w))) in enumerate(shown.items()):
        col = f"C{i % 10}"
        a1.plot(tw, w, ".", color=col, ms=4, label=f"{ch[2:]} nm")
        if np.isfinite(tau_w):
            xs = np.linspace(0, tw.max(), 300)
            a1.plot(xs, wc + wA * (1 - np.exp(-xs / tau_w)), "-", color=col, lw=1)
        a2.plot(tc, c, "o", color=col, ms=4)
        if cf:
            xs = np.linspace(tc.min(), tc.max(), 400)
            a2.plot(xs, cool_curve(cf, xs), "-", color=col, lw=1)
    a1.axhline(0, color="0.5", lw=0.8)
    x_end = None
    on_s = real["on_s"] if real else scan_s
    if on_s:
        a1.axvline(on_s, color="red", lw=1.5,
                   label=f"real scan: LED on {on_s:.1f} s" + ("" if real else " (this run)"))
    a1.set_title("Warm-up: LED held on")
    a1.set_xlabel("Time since LED on (s)")
    a1.set_ylabel("Signal vs cold baseline (%)")
    a1.legend(fontsize=7, ncol=2)
    a1.grid(alpha=0.3)
    a2.set_xlim(left=0)
    a2.set_title("Cool-down: LED off, brief probes")
    a2.set_xlabel("Time since LED off (s)")
    a2.set_ylabel("Signal vs cold baseline (%)")
    if a2.get_legend_handles_labels()[0]:
        a2.legend(fontsize=8)
    a2.grid(alpha=0.3)
    fig.tight_layout()
    for ext, kw in ((".png", {"dpi": 150}), (".svg", {})):
        out_fig = path.replace(".csv", ext)
        fig.savefig(out_fig, **kw)
        print(f"Saved {out_fig}")
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", nargs="?")
    ap.add_argument("--led", choices=["uv", "white"], default="uv")
    ap.add_argument("--rest", type=float, default=120)
    ap.add_argument("--heat", type=float, default=None,
                    help="LED-on time (s); default 20 for white, 5 for uv")
    ap.add_argument("--interval", type=float, default=None,
                    help="s between warm-up probes; default 0.1 for uv, back to back for white "
                         "(0 = back to back)")
    ap.add_argument("--cool", type=float, default=300)
    ap.add_argument("--tol", type=float, default=0.001, help="allowed absorbance error")
    ap.add_argument("--analyse", metavar="CSV")
    ap.add_argument("--scan-s", type=float, default=None,
                    help="real scan LED-on time for the red line (default: from <csv>_meta.json)")
    a = ap.parse_args()
    if a.analyse:
        analyse(a.analyse, a.tol, a.scan_s)
    elif a.port:
        iv = "default" if a.interval is None else (a.interval or None)
        analyse(acquire(a.port, a.led, a.rest, a.heat, a.cool, iv), a.tol)
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main()
