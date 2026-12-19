"""LED brightness sweep: linearity + hysteresis of the AS7343 readout.

Steps one LED's brightness (10 kHz PWM) up 0 -> 100 % and back down 100 -> 0 %,
taking `reps` readings at each level, with the blank cuvette in place. Exposure is
auto-set first so 100 % reads ~60k counts (nothing clips anywhere in the sweep).

Also available as option 3 in spectro_session.py's test menu.

Usage:
  python3 led_hysteresis.py /dev/cu.usbmodemXXXX --led uv            (~5 min)
  python3 led_hysteresis.py /dev/cu.usbmodemXXXX --led white --reps 1 (~15 min)
  python3 led_hysteresis.py --analyse hyst_uv_20261208_160000.csv    (re-analyse only)
Options: --step 10 (% per level)  --reps 3  --no-auto (keep current gain/ASTEP)

Output: hyst_<led>_<time>.csv           every reading (dark-subtracted counts)
        hyst_<led>_<time>_summary.csv   per-channel metrics
        hyst_<led>_<time>.png           up vs down curves + their difference

Metrics per channel (span = largest - smallest mean count over the sweep):
  hysteresis_pct   max |up - down| at the same brightness, % of span
  hyst_significant true if that gap is > 3 x its standard error (not just noise)
  nonlinearity_pct max deviation from a straight-line fit, % of span
  r_squared        of that fit
  noise_pct        median standard deviation of repeat readings, % of span
  zero_offset      mean dark-subtracted counts at 0 % (should be ~0)
"""
import argparse
import csv
import sys
import time
from datetime import datetime

import numpy as np

UV_WL = [405, 425]
WHITE_WL = [450, 475, 515, 550, 555, 600, 640, 690, 745, 855]


# ---------------------------------------------------------------- acquisition
def sweep(ser, led, step=10, reps=3, auto=True, prefix=""):
    """Run the sweep on an open, READY serial port. Returns the CSV path.
    Called by acquire() below and by spectro_session.py's test menu."""
    import spectro_session as ss

    wl = UV_WL if led == "uv" else WHITE_WL
    cmd = b"v" if led == "uv" else b"w"
    idx = [int(np.flatnonzero(ss.WL == w)[0]) for w in wl]
    up = list(range(0, 101, step))
    if up[-1] != 100:
        up.append(100)
    levels = [("up", p) for p in up] + [("down", p) for p in reversed(up[:-1])]

    stamp = f"{datetime.now():%Y%m%d_%H%M%S}"
    path = f"{prefix + '_' if prefix else ''}hyst_{led}_{stamp}.csv"
    input(f"\nHysteresis ({led} LED): insert the BLANK cuvette and close the cap, then press Enter... ")
    ss.set_brightness(ser, 100, 100)
    s = ss.get_settings(ser, b"a" if auto else b"g")
    part = "uv" if led == "uv" else "white"
    per_read = 3 * s[f"{part}_ms"] / 1000 + 0.3
    print(f"   {led}: gain {s[f'{part}_gain']:g}x, ASTEP {s[f'{part}_astep']:.0f}, "
          f"full scale {s[f'{part}_full_scale']:.0f}, ~{per_read:.1f} s per reading")
    print(f"Sweep: {len(levels)} levels x {reps} readings, "
          f"~{len(levels) * reps * per_read / 60:.1f} min")

    print("Dark scan...")
    dark = ss.run_scan(ser, b"d")[idx]

    fields = ["n", "direction", "brightness_pct", "rep", "elapsed_s"] + [f"c_{w}" for w in wl]
    t0 = time.time()
    try:
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(fields)
            n = 0
            for direction, pct in levels:
                if led == "uv":
                    ss.set_brightness(ser, 100, pct)
                else:
                    ss.set_brightness(ser, pct, 100)
                for r in range(reps):
                    raw = ss.run_scan(ser, cmd)[idx]
                    sat = raw >= ss.SAT_FRACTION * ss.full_scale[idx]
                    if sat.any():
                        print(f"   WARNING: saturated at {np.array(wl)[sat]} nm")
                    c = raw - dark
                    w.writerow([n, direction, pct, r, f"{time.time() - t0:.1f}"]
                               + [f"{v:.0f}" for v in c])
                    f.flush()
                    n += 1
                print(f"   {direction:>4} {pct:3d} %: " +
                      "  ".join(f"{wv}={v:.0f}" for wv, v in zip(wl, c)))
    finally:
        ss.set_brightness(ser, 100, 100)
    print(f"Saved {path}")
    return path


def acquire(port, led, step, reps, auto):
    """Stand-alone use: open the port, wait for the sketch, sweep."""
    import serial
    import spectro_session as ss
    with serial.Serial(port, 115200, timeout=2) as ser:
        ss.wait_ready(ser)
        return sweep(ser, led, step, reps, auto)


# ---------------------------------------------------------------- analysis
def analyse(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    chans = [k for k in rows[0] if k.startswith("c_")]
    direction = np.array([r["direction"] for r in rows])
    pct = np.array([float(r["brightness_pct"]) for r in rows])
    levels = sorted(set(pct))

    summary = []
    curves = {}
    for ch in chans:
        y = np.array([float(r[ch]) for r in rows])
        stats = {}
        for d in ("up", "down"):
            m = direction == d
            stats[d] = {p: (y[m & (pct == p)].mean(), y[m & (pct == p)].std(ddof=1)
                            if (m & (pct == p)).sum() > 1 else np.nan,
                            (m & (pct == p)).sum())
                        for p in levels if (m & (pct == p)).any()}
        both = [p for p in levels if p in stats["up"] and p in stats["down"]]
        up_m = np.array([stats["up"][p][0] for p in levels if p in stats["up"]])
        all_means = [v[0] for d in stats.values() for v in d.values()]
        span = max(all_means) - min(all_means) or np.nan

        gaps, sig = [], False
        for p in both:
            (mu, su, nu), (md, sd, nd) = stats["up"][p], stats["down"][p]
            gap = md - mu
            gaps.append(gap)
            se = np.sqrt((su ** 2) / nu + (sd ** 2) / nd) if np.isfinite(su + sd) else np.nan
            if np.isfinite(se) and abs(gap) > 3 * se:
                sig = True
        gaps = np.array(gaps)

        fit = np.polyfit(pct, y, 1)
        resid_means = [np.mean(y[pct == p]) - np.polyval(fit, p) for p in levels]
        ss_res = np.sum((y - np.polyval(fit, pct)) ** 2)
        ss_tot = np.sum((y - y.mean()) ** 2)
        sds = [v[1] for d in stats.values() for v in d.values() if np.isfinite(v[1])]

        summary.append({
            "channel_nm": ch[2:],
            "span_counts": round(span, 1),
            "hysteresis_pct": round(100 * np.max(np.abs(gaps)) / span, 3) if len(gaps) else np.nan,
            "hyst_significant": sig,
            "nonlinearity_pct": round(100 * np.max(np.abs(resid_means)) / span, 3),
            "r_squared": round(1 - ss_res / ss_tot, 6) if ss_tot else np.nan,
            "slope_counts_per_pct": round(fit[0], 2),
            "noise_pct": round(100 * np.median(sds) / span, 3) if sds else np.nan,
            "zero_offset": round(float(np.mean(y[pct == 0])), 1) if (pct == 0).any() else np.nan,
        })
        curves[ch] = (stats, both, gaps, span)

    out = path.replace(".csv", "_summary.csv")
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(summary[0]))
        w.writeheader()
        w.writerows(summary)

    keys = list(summary[0])
    print("\n" + "  ".join(f"{k:>20}" for k in keys))
    for s in summary:
        print("  ".join(f"{str(s[k]):>20}" for k in keys))
    print(f"Saved {out}")
    plot(path, curves)
    return summary


def plot(path, curves):
    import matplotlib.pyplot as plt
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8, 7), sharex=True,
                                 gridspec_kw={"height_ratios": [2, 1]})
    for i, (ch, (stats, both, gaps, span)) in enumerate(curves.items()):
        col = f"C{i % 10}"
        for d, ls in (("up", "-"), ("down", "--")):
            ps = sorted(stats[d])
            a1.errorbar(ps, [stats[d][p][0] for p in ps],
                        yerr=[np.nan_to_num(stats[d][p][1]) for p in ps],
                        fmt="o" + ls, color=col, ms=3, capsize=2,
                        label=f"{ch[2:]} nm {d}" if d == "up" else None, alpha=0.9)
        a2.plot(both, 100 * gaps / span, "o-", color=col, ms=3)
    a1.set_ylabel("Dark-subtracted counts")
    a1.set_title("LED brightness sweep: up (solid) vs down (dashed)")
    a1.legend(fontsize=7, ncol=2)
    a1.grid(alpha=0.3)
    a2.axhline(0, color="0.5", lw=0.8)
    a2.set_ylabel("down − up (% of span)")
    a2.set_xlabel("LED brightness (% PWM duty)")
    a2.grid(alpha=0.3)
    fig.tight_layout()
    png = path.replace(".csv", ".png")
    fig.savefig(png, dpi=150)
    print(f"Saved {png}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", nargs="?")
    ap.add_argument("--led", choices=["uv", "white"], default="uv")
    ap.add_argument("--step", type=int, default=10)
    ap.add_argument("--reps", type=int, default=3)
    ap.add_argument("--no-auto", action="store_true")
    ap.add_argument("--analyse", metavar="CSV")
    a = ap.parse_args()
    if a.analyse:
        analyse(a.analyse)
    elif a.port:
        analyse(acquire(a.port, a.led, a.step, a.reps, not a.no_auto))
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main()
