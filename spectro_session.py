"""Spectrophotometer session (transmission) with a test menu.

Usage:   python3 spectro_session.py /dev/cu.usbmodemXXXX  [session_name]
Install: pip3 install pyserial matplotlib numpy
Upload spectro_session.ino first, and close the Arduino Serial Monitor.

Menu (pick by number, q to finish; the blank can be reused between tests):
  1) Single measurement      blank -> one sample (more if you like) -> colour call + plot
                             (absorbance + 90° scatter OD) + juice ID (if juice_model.json is
                             present): most likely juice, and its concentration when it is
                             inside the Beer-Lambert range - otherwise "dilute and remeasure".
                             Below the LOQ on any of the 8 model channels (or below the juice's
                             LOQ): flagged LOW CONCENTRATION LIMIT, value still reported;
                             below the LOQ on ALL 8 channels: "not detected", no value
                             (see juice_classification.ipynb)
  2) Concentration series    blank repeats + a serial dilution -> slope, R², LOD per channel,
                             for absorbance and for scatter OD
  3) LED brightness hysteresis  LED 0 -> 100 -> 0 % -> hysteresis, nonlinearity, noise
  4) LED warm-up / cool-down    LED held on, then watched cooling -> droop, time constants,
                                recommended wait between scans
  5) Blank drift                fresh blank, then the blank again at 5, 10, 15, 30, 60 min ->
                                drift in A per hour, recommended re-blank interval
  6) Check scatter sensor       I2C scan of both buses + one scatter test reading
                                (also runs automatically on connect; silent if all is well)
Every blank = auto-expose (gain + ASTEP so the blank peaks at ~60k counts) + dark + blank.
In tests 1 and 2, every scan (blank included) ends with ONE prompt: r + Enter throws that
scan away and takes a new one at once; Enter keeps it and moves on (test 2: next scan;
test 1: back to the menu, where 1 again measures the next sample with the same blank).

90° scatter sensor (second AS7343 on A4/A5): read in the same LED-on window, same ATIME/ASTEP,
gain 2048x (lowered for that scan only if it saturates, then scaled back to 2048x):
  scatter OD  ODs = log10((S - S_dark) / (S0 - S_dark)),  S0 = blank scatter
  (> 0 = the sample scatters more light than the blank)

Output: every session gets its own folder, <session>/, holding all its files below;
        device_health.csv stays next to this script because it spans all sessions.
        <session>.log                  everything from this session, timestamped: console,
                                       your answers, every line to/from the board, errors,
                                       health checks, and a summary at the end
        juice_model.json               juice vectors + extinction coefficients (from
                                       juice_classification.ipynb); stays next to this script
        device_health.csv              one row per blank across ALL sessions: LED brightness at
                                       both sensors, dark, scatter status -> flags a dim LED,
                                       a failing channel or a missing sensor (see session_log.py)
        <session>.csv                  every scan (dark, blank, samples, dilutions)
        <session>.png                  single-measurement spectra
        <session>_settings.json        gain / ASTEP / full scale / LED % of the last blank
        <session>_conc_<dye>[_summary].csv/.png   concentration series
        <session>_hyst_<led>_<time>[_summary].csv/.png  hysteresis sweep
        <session>_thermal_<led>_<time>[_summary].csv/.png/.svg  warm-up / cool-down (+ _meta.json)
        <session>_drift_<time>[_summary].csv/.png        blank drift
Each sample scan takes ~20 s; auto-expose + dark + blank ~1 min.
"""
import csv
import json
import os
import sys
import time
from datetime import datetime

import matplotlib.pyplot as plt
import numpy as np
import serial

import session_log as slog

try:                                  # juice ID (juice_classifier.py + juice_model.json, optional)
    import juice_classifier as jcl
except ImportError:
    jcl = None
JUICE_MODEL_FILE = "juice_model.json"
juice_model = None                    # loaded in main() from next to this script

WL = np.array([405, 425, 450, 475, 515, 550, 555, 600, 640, 690, 745, 855])
COLOUR_MAX_NM = 750           # NIR_855 is ignored for the colour call
MIN_PEAK_A = 0.05             # below this, call the sample colourless
SAT_FRACTION = 0.98           # counts >= 98 % of that reading's full scale = saturated
UV_CHANNELS = WL <= 425       # 405 / 425 nm come from the UV-LED reading
SCAN_TIMEOUT_S = 60           # longest silent gap is one ~21 s white reading
SETTINGS_KEYS = ["white_gain", "white_astep", "white_full_scale", "white_ms", "white_pct",
                 "uv_gain", "uv_astep", "uv_full_scale", "uv_ms", "uv_pct"]
full_scale = np.full(len(WL), 65535.0)   # updated from the sketch's SETTINGS line

# (upper edge of absorbed band in nm, absorbed colour, complementary = colour you see)
COLOUR_WHEEL = [
    (435, "violet",       "yellow-green"),
    (480, "blue",         "yellow"),
    (490, "green-blue",   "orange"),
    (500, "blue-green",   "red"),
    (560, "green",        "purple / magenta"),
    (580, "yellow-green", "violet"),
    (595, "yellow",       "blue"),
    (605, "orange",       "green-blue"),
    (750, "red",          "blue-green (cyan)"),
]

SCAT_GAIN_REF = 2048.0        # scatter counts are scaled to this gain before the OD
EXPECTED_COLS = [f"T_{w}" for w in WL]
RAW_COLS = [f"raw_{w}" for w in WL]
SCAT_COLS = [f"scat_{w}" for w in WL]
SGAIN_COLS = [f"scat_gain_{w}" for w in WL]
OD_COLS = [f"ODs_{w}" for w in WL]
A_COLS = [f"A_{w}" for w in WL]
FIELDS = (["experiment", "type", "timestamp"] + RAW_COLS + A_COLS + ["peak_A_nm", "observed_colour"]
          + SCAT_COLS + SGAIN_COLS + OD_COLS)


# ---------------------------------------------------------------- serial
def read_line(ser):
    return ser.readline().decode(errors="ignore").strip()


def wait_ready(ser, max_wait_s=60):
    """Ping until the Nano answers READY (it may still be finishing an old scan)."""
    time.sleep(2)
    ser.reset_input_buffer()
    ser.timeout = 2
    t0, last_ping, warned = time.time(), 0.0, False
    while time.time() - t0 < max_wait_s:
        if time.time() - last_ping > 5:
            ser.write(b"?")
            last_ping = time.time()
        line = read_line(ser)
        if line.startswith("ERROR"):
            raise RuntimeError(line)
        if line == "READY":
            return
        if not warned and time.time() - t0 > 10:
            print("Waiting for the Nano (it may be finishing a previous scan)...")
            warned = True
    raise TimeoutError("Nano did not answer - check the port and that spectro_session.ino is uploaded")


def get_settings(ser, cmd=b"g", timeout_s=120):
    """Send 'g' (report) or 'a' (auto-expose); return the SETTINGS line as a dict.
    Also updates the per-channel full scale used for saturation warnings."""
    ser.reset_input_buffer()
    ser.timeout = timeout_s
    ser.write(cmd)
    while True:
        line = read_line(ser)
        if not line:
            raise TimeoutError("No SETTINGS reply - upload the matching spectro_session.ino")
        if line.startswith("ERROR"):
            raise RuntimeError(line)
        if line.startswith(("INFO", "WARN")):
            print("   " + line)
        elif line.startswith("SETTINGS,"):
            vals = [float(v) for v in line.split(",")[1:]]
            s = dict(zip(SETTINGS_KEYS, vals))
            full_scale[:] = np.where(UV_CHANNELS, s["uv_full_scale"], s["white_full_scale"])
            return s


def set_brightness(ser, white_pct, uv_pct):
    """Set LED brightness in % (10 kHz PWM)."""
    ser.reset_input_buffer()
    ser.timeout = 5
    ser.write(f"p{int(round(white_pct))},{int(round(uv_pct))}\n".encode())
    while True:
        line = read_line(ser)
        if not line:
            raise TimeoutError("No reply to brightness command")
        if line.startswith("OK,"):
            return


def set_hold(ser, white_pct, uv_pct):
    """Keep LEDs on continuously between readings (0 = off). Used by the thermal test."""
    ser.reset_input_buffer()
    ser.timeout = 5
    ser.write(f"k{int(round(white_pct))},{int(round(uv_pct))}\n".encode())
    while True:
        line = read_line(ser)
        if not line:
            raise TimeoutError("No reply to hold command - upload the matching spectro_session.ino")
        if line.startswith("OK,K"):
            return


def set_exposure(ser, part, gain_idx, astep):
    """Set gain index (0 = 0.5x ... 12 = 2048x) and ASTEP by hand for 'white' or 'uv'."""
    cmd = f"x{1 if part == 'uv' else 0},{int(gain_idx)},{int(astep)}\n".encode()
    return get_settings(ser, cmd, timeout_s=5)


def run_scan(ser, cmd, full=False):
    """Send 'd', 's', 'w' or 'v'; return the 12 transmission counts in WL order (NaN = not read).
    full=True also returns the scatter sensor: {"S": counts, "G": gain (x), "SD": dark at
    that gain (NaN = gain stayed at 2048x, use the session dark)}."""
    ser.reset_input_buffer()
    ser.timeout = SCAN_TIMEOUT_S
    ser.write(cmd)
    cols = vals = None
    recording = False
    extra = {}
    while True:
        line = read_line(ser)
        if not line:
            raise TimeoutError("No data received during scan")
        if line.startswith("ERROR"):
            raise RuntimeError(line)
        if line.startswith("INFO"):
            print("   " + line[5:].strip())
        elif line == "BEGIN":
            recording = True
        elif recording and line.startswith("COLS,"):
            cols = line.split(",")[1:]
        elif recording and line.startswith("DATA,"):
            vals = [float(v) for v in line.split(",")[1:]]
        elif recording and line.startswith(("SCAT,", "SGAIN,", "SDARK,")):
            tag, *rest = line.split(",")
            extra[tag] = np.array([float(v) for v in rest])
        elif recording and line == "END":
            break
    if cols != EXPECTED_COLS or vals is None or len(vals) != len(cols):
        raise RuntimeError("Sketch and script disagree on the data format - "
                           "upload the matching spectro_session.ino")
    d = dict(zip(cols, vals))
    T = np.array([d[c] for c in EXPECTED_COLS])
    if not full:
        return T
    nan = np.full(len(WL), np.nan)
    if "SCAT" not in extra and not _warned_no_scat[0]:
        print("   NOTE: the board sent no scatter data - upload the current spectro_session.ino")
        _warned_no_scat[0] = True
    sc = {"S": extra.get("SCAT", nan), "G": extra.get("SGAIN", nan), "SD": extra.get("SDARK", nan)}
    return T, sc


_warned_no_scat = [False]


def check_scatter(ser, verbose=True):
    """Ask the sketch ('c') for an I2C scan of both buses + one scatter test reading.
    Returns "ok", "read_failed", "missing" or "old_sketch" and prints what to do."""
    ser.reset_input_buffer()
    ser.timeout = 10
    ser.write(b"c")
    lines = []
    while True:
        line = read_line(ser)
        if not line:
            status = "old_sketch"
            break
        if line.startswith(("I2C,", "INFO")):
            lines.append(line)
        elif line.startswith("VERSION,"):
            slog.state["sketch"] = line.split(",", 1)[1]
        elif line.startswith("SCATTER,"):
            _, found, read, peak = (line.split(",") + ["", "", ""])[:4]
            status = "missing" if found != "found" else ("ok" if read == "read_ok" else "read_failed")
            break
    slog.state["scatter"] = status
    if status == "old_sketch":
        slog.state["sketch"] = "older than 2026-12-09 (no check command)"
    if status == "ok" and not verbose:
        return status
    print("\nScatter sensor check:")
    for l in lines:
        if l.startswith("I2C,"):
            bus, *addrs = l.split(",")[1:]
            print(f"   I2C bus {bus}: " + (", ".join(addrs) if addrs else "no devices"))
        else:
            print("   " + l)
    if status == "old_sketch":
        print("   No reply to the check: the board is running an older sketch. Upload the current\n"
              "   spectro_session/spectro_session.ino - older sketches send no scatter data at all.")
    elif status == "missing":
        print("   Scatter sensor NOT found at 0x39 on A4/A5 - scatter values will be NaN.\n"
              "   Check: 2-5V -> 3.3V, GND, SDA -> A4, SCL -> A5 (not swapped), seated jumpers.\n"
              "   If the scan above lists no 0x39 on scatter_A4_A5, it is wiring or power.")
    elif status == "read_failed":
        print("   Scatter sensor found but its test reading failed (timeout or I2C error).\n"
              "   Try scatter_sensor_test.ino on its own; check for a loose SDA/SCL contact.")
    else:
        print(f"   OK - test reading under the UV LED peaked at {peak} counts (2048x).")
    return status


def scatter_norm(sc, sd0):
    """Dark-subtracted scatter counts scaled to 2048x. Dark = the dark taken at the reduced
    gain when the sketch lowered it, otherwise the session's 2048x dark scan (sd0)."""
    G = sc["G"]
    dark = np.where(np.isfinite(sc["SD"]), sc["SD"], np.where(G == SCAT_GAIN_REF, sd0, np.nan))
    return (sc["S"] - dark) * (SCAT_GAIN_REF / G)


# ---------------------------------------------------------------- maths
def log_ratio(num, den):
    """log10(num/den), NaN where either side is <= 0 or NaN."""
    num, den = np.asarray(num, float), np.asarray(den, float)
    out = np.full(num.shape, np.nan)
    ok = (num > 0) & (den > 0)
    out[ok] = np.log10(num[ok] / den[ok])
    return out


def colour_call(A):
    """Peak absorbance (405-745 nm) -> (peak nm, peak A, absorbed colour, observed colour)."""
    mask = (WL <= COLOUR_MAX_NM) & np.isfinite(A)
    if not mask.any():
        return None, np.nan, "", "unknown (no valid readings)"
    i = np.flatnonzero(mask)[np.argmax(A[mask])]
    nm, a = int(WL[i]), float(A[i])
    if a < MIN_PEAK_A:
        return nm, a, "", "colourless (no clear absorbance)"
    for edge, absorbed, observed in COLOUR_WHEEL:
        if nm <= edge:
            return nm, a, absorbed, observed
    return nm, a, "", "unknown"


def warn_saturation(label, counts):
    sat = WL[np.asarray(counts) >= SAT_FRACTION * full_scale]
    if len(sat):
        print(f"   WARNING: {label} saturated at {', '.join(map(str, sat))} nm - "
              "re-run auto-expose or dim the LED")


# ---------------------------------------------------------------- output
def fmt(v, decimals=None):
    if v is None or (isinstance(v, float) and np.isnan(v)):
        return "NaN"
    return f"{v:.{decimals}f}" if decimals is not None else f"{v:.0f}"


def make_row(name, kind, raw, A=None, peak_nm=None, observed="", sc=None, ODs=None):
    row = {"experiment": name, "type": kind,
           "timestamp": datetime.now().isoformat(timespec="seconds")}
    row.update({c: fmt(v) for c, v in zip(RAW_COLS, raw)})
    row.update({c: ("" if A is None else fmt(A[i], 4)) for i, c in enumerate(A_COLS)})
    row["peak_A_nm"] = "" if peak_nm is None else peak_nm
    row["observed_colour"] = observed
    if sc is not None:
        row.update({c: fmt(v) for c, v in zip(SCAT_COLS, sc["S"])})
        row.update({c: fmt(v, 1) for c, v in zip(SGAIN_COLS, sc["G"])})
    if ODs is not None:
        row.update({c: fmt(v, 4) for c, v in zip(OD_COLS, ODs)})
    return row


def write_csv(path, rows):
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(rows)


def setup_plot():
    plt.ion()
    fig, (ax, ax2) = plt.subplots(2, 1, figsize=(8, 8), sharex=True)
    for a in (ax, ax2):
        a.axvspan(395, 435, color="tab:purple", alpha=0.08, lw=0)
        a.axhline(0, color="0.6", lw=0.8)
        a.grid(alpha=0.3)
    ax.text(415, 0.98, "UV LED", transform=ax.get_xaxis_transform(),
            ha="center", va="top", fontsize=8, color="tab:purple")
    ax.set_title("AS7343 transmission absorbance")
    ax.set_ylabel("Absorbance  A = log₁₀(I₀ / I)")
    ax2.set_title("90° scatter")
    ax2.set_ylabel("Scatter OD = log₁₀(S / S₀)")
    ax2.set_xlabel("Wavelength (nm)")
    ax2.set_xticks([w for w in WL if w != 555])   # 550/555 labels would overlap
    ax2.tick_params(axis="x", labelrotation=45)
    fig.tight_layout()
    plt.show(block=False)
    plt.pause(0.1)
    return fig, (ax, ax2)


def add_to_plot(fig, axes, name, A, ODs, png):
    for a, y in zip(axes, (A, ODs)):
        a.plot(WL, y, "o-", label=name)
        a.legend(fontsize=8)
        a.relim()
        a.autoscale_view()
    fig.tight_layout()
    fig.canvas.draw_idle()
    plt.pause(0.1)
    fig.savefig(png, dpi=150)


def keep_or_repeat(prompt):
    """One prompt after a scan. Returns None if the user typed r (repeat the scan now),
    otherwise whatever they typed (often nothing) = keep the scan and move on."""
    ans = input(prompt).strip()
    return None if ans.lower() == "r" else ans


def next_prompt(next_step=None):
    """Prompt shown after a scan: r repeats it at once; Enter keeps it and starts the next."""
    then = f"keep, then {next_step}" if next_step else "keep"
    return f"   r + Enter = repeat this scan (re-seat first) | Enter = {then}: "


# ---------------------------------------------------------------- session state
class Session:
    """Everything the tests share: serial port, output files, dark + blank."""

    def __init__(self, ser, name):
        self.ser, self.name = ser, name
        self.csv_path, self.png_path = name + ".csv", name + ".png"
        self.rows = []
        self.D = self.I0 = self.settings = None
        self.SD0 = self.S0 = None                  # scatter: 2048x dark, blank (dark-subtracted)
        self.blank_time = None
        self.fig = self.ax = None

    def save(self):
        write_csv(self.csv_path, self.rows)

    def ensure_blank(self, fresh=False, next_step=None):
        """Auto-expose + dark + blank, or reuse the ones already taken.
        next_step (e.g. "insert the first sample") goes into the keep prompt so the next
        scan starts straight from it. Returns True if that prompt was shown (fresh blank)."""
        if self.I0 is not None and not fresh:
            ans = input(f"Reuse the blank from {self.blank_time:%H:%M}? [Y/n] ").strip().lower()
            if ans in ("", "y", "yes"):
                return False
        input("\nInsert the BLANK cuvette and close the cap, then press Enter "
              "(auto-expose + dark + blank take ~1 min)... ")
        print("Auto-expose on the blank...")
        s = get_settings(self.ser, b"a")
        self.settings = s
        with open(self.name + "_settings.json", "w") as f:
            json.dump(s, f, indent=2)
        print(f"   UV: gain {s['uv_gain']:g}x, ASTEP {s['uv_astep']:.0f}, "
              f"full scale {s['uv_full_scale']:.0f} | white: gain {s['white_gain']:g}x, "
              f"ASTEP {s['white_astep']:.0f}, full scale {s['white_full_scale']:.0f}")
        while True:
            print("Dark scan (LEDs off)...")
            D, dsc = run_scan(self.ser, b"d", full=True)
            print("Blank scan...")
            B, bsc = run_scan(self.ser, b"s", full=True)
            warn_saturation("blank", B)
            S0 = scatter_norm(bsc, dsc["S"])
            print(f"   blank: transmission peak {np.nanmax(B):.0f} counts; scatter "
                  + (f"peak {np.nanmax(S0):.0f} counts (2048x, dark-subtracted)"
                     if np.isfinite(S0).any() else "not available"))
            if keep_or_repeat(next_prompt(next_step)) is not None:
                break
            print("Repeating dark + blank...")
        self.rows.append(make_row("dark", "dark", D, sc=dsc))
        self.rows.append(make_row("blank", "blank", B, sc=bsc))
        self.save()
        self.D, self.SD0, self.S0 = D, dsc["S"], S0
        slog.record_blank(self.name, WL, self.settings, D, B,   # LED / sensor health vs history
                          SD=np.zeros(len(WL)), S=S0 if np.isfinite(S0).any() else None)
        self.I0 = B - self.D                       # dark-subtracted blank
        self.blank_time = datetime.now()
        self.blank_t = time.time()
        return True

    def measure(self, name, kind="sample", quiet=False, prompt=None, after=None):
        """One sample scan -> (absorbance, scatter OD, answer), logged to the session CSV.
        With a prompt, typing r throws the scan away and takes a new one at once; anything
        else keeps it and is returned as `answer` (e.g. the next sample's name).
        after(A), if given, runs on every scan before the prompt (e.g. the juice ID)."""
        ans = ""
        while True:
            T, sc = run_scan(self.ser, b"s", full=True)
            warn_saturation(name, T)
            A = log_ratio(self.I0, T - self.D)     # log10(I0 / I)
            ODs = log_ratio(scatter_norm(sc, self.SD0), self.S0)
            peak_nm, peak_A, absorbed, observed = colour_call(A)
            if quiet:
                i = np.nanargmax(np.where(WL <= COLOUR_MAX_NM, A, np.nan))
                print(f"   A = {A[i]:.3f} at {WL[i]} nm", end="")
            elif absorbed:
                print(f"   Peak absorbance A = {peak_A:.3f} at {peak_nm} nm ({absorbed} absorbed)"
                      f"\n   -> dye most likely looks {observed.upper()}", end="")
            else:
                print(f"   -> {observed}", end="")
            if np.isfinite(ODs).any():
                k = np.nanargmax(np.abs(ODs))
                print(f"   | scatter OD {ODs[k]:+.3f} at {WL[k]} nm")
            else:
                print()
            low = np.isfinite(sc["G"]) & (sc["G"] < SCAT_GAIN_REF)
            if low.any():
                print(f"   scatter gain lowered to {np.nanmin(sc['G']):g}x at "
                      f"{', '.join(map(str, WL[low]))} nm (OD from gain-scaled counts)")
            if after is not None:
                after(A)
            if prompt is None:
                break
            ans = keep_or_repeat(prompt)
            if ans is not None:
                break
            print(f"Repeating '{name}'...")
        self.rows.append(make_row(name, kind, T, A, peak_nm, observed, sc, ODs))
        self.save()
        return A, ODs, ans


# ---------------------------------------------------------------- tests
def load_juice_model(folder):
    """Load juice_model.json from the script's folder; the juice ID is skipped if it is missing."""
    global juice_model
    path = os.path.join(folder, JUICE_MODEL_FILE)
    if jcl is None or not os.path.exists(path):
        print(f"(Juice ID off: {'juice_classifier.py' if jcl is None else JUICE_MODEL_FILE} not found "
              "next to this script - run juice_classification.ipynb to make it.)")
        return
    try:
        juice_model = jcl.load_model(path)
        print(f"Juice ID on: {', '.join(juice_model['juice_order'])} "
              f"(model from {JUICE_MODEL_FILE})")
    except Exception as e:                       # a bad model file must not stop the session
        print(f"(Juice ID off: could not read {JUICE_MODEL_FILE}: {e!r})")


def juice_id(A):
    """Print the most likely juice for one scan. Concentration only inside the calibrated range
    (otherwise: dilute and remeasure). If the sample reads below the LOQ (10 x blank SD) on ANY of
    the model's channels, or below the juice's LOQ, it is flagged LOW CONCENTRATION LIMIT but the
    concentration is still reported. Below the juice's LOD, or below the channel LOQ on ALL the
    model's channels (an empty cuvette): "not detected", no value."""
    if juice_model is None:
        return
    try:
        res = jcl.classify(A, juice_model, wl=list(WL))
    except Exception as e:
        print(f"   Juice ID failed: {e!r}")
        return
    print("\n".join(jcl.report(res)))


def ask(prompt, default, cast=str):
    raw = input(f"{prompt} [{default}]: ").strip()
    if not raw:
        return default
    try:
        return cast(raw)
    except ValueError:
        print(f"   Not understood, using {default}")
        return default


def test_single(sess):
    """Blank (or reuse it), then one sample; r repeats the scan, Enter goes back to the menu."""
    sess.ensure_blank(next_step="name the first sample")
    if sess.fig is None:
        sess.fig, sess.ax = setup_plot()
    name = input("\nInsert the sample and close the cap.\n"
                 "Sample name (Enter = back to menu): ").strip()
    if not name:
        return
    print(f"Scanning '{name}' (~20 s)...")
    A, ODs, _ = sess.measure(name, prompt="   r + Enter = repeat this scan (re-seat first)\n"
                                          "   Enter = back to menu: ", after=juice_id)
    add_to_plot(sess.fig, sess.ax, name, A, ODs, sess.png_path)


def test_concentration(sess):
    """Serial dilution: A vs concentration per channel -> slope, R², LOD."""
    dye = ask("Dye name", "dye")
    while True:
        custom = input("Concentrations, comma-separated (Enter = serial dilution): ").strip()
        try:
            conc = sorted(float(c) for c in custom.split(",")) if custom else None
            break
        except ValueError:
            print("   Numbers only, e.g. 0.1, 0.2, 0.5 - try again.")
    if conc is None:
        top = ask("Highest concentration", 1.0, float)
        n = ask("Number of concentrations", 5, int)
        factor = ask("Dilution factor", 2.0, float)
        conc = sorted(top / factor ** i for i in range(n))
    unit = ask("Concentration unit", "relative")
    reps = ask("Scans per concentration", 1, int)
    n_blank = ask("Blank repeat scans (for the detection limit)", 3, int)
    print(f"{len(conc)} concentrations x {reps} + {n_blank} blank repeats, "
          f"~{(len(conc) * reps + n_blank) * 20 / 60:.0f} min. Lowest first to limit carry-over.")

    # Every scan in order: (CSV name, kind, concentration or None, what to put in)
    steps = [(f"{dye}_blank_r{r + 1}", "conc_blank", None,
              f"re-seat the BLANK (blank repeat {r + 1}/{n_blank})") for r in range(n_blank)]
    steps += [(f"{dye}_{c:g}{unit}_r{r + 1}", "conc", c,
               f"insert {dye} at {c:g} {unit}" + (f" (scan {r + 1}/{reps})" if reps > 1 else ""))
              for c in conc for r in range(reps)]

    if not sess.ensure_blank(next_step=steps[0][3]):
        input(f"\n{steps[0][3].capitalize()}, then press Enter... ")

    blank_A, records = [], []                      # records: (conc, rep, A, ODs)
    for i, (name, kind, c, what) in enumerate(steps):
        label = what.split("(")[1].rstrip(")") if c is None else what.replace("insert ", "", 1)
        print(f"\n[{i + 1}/{len(steps)}] Scanning {label}...")
        nxt = steps[i + 1][3] if i + 1 < len(steps) else None
        A, ODs, _ = sess.measure(name, kind, quiet=True, prompt=next_prompt(nxt))
        if c is None:
            blank_A.append((A, ODs))
        else:
            records.append((c, int(name.rsplit("_r", 1)[1]), A, ODs))

    stem = f"{sess.name}_conc_{dye}"
    with open(stem + ".csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["dye", f"conc_{unit}", "rep"] + A_COLS + OD_COLS)
        for r, (A, ODs) in enumerate(blank_A):
            w.writerow([dye, 0, f"blank{r + 1}"] + [fmt(v, 4) for v in A] + [fmt(v, 4) for v in ODs])
        for c, r, A, ODs in records:
            w.writerow([dye, f"{c:g}", r] + [fmt(v, 4) for v in A] + [fmt(v, 4) for v in ODs])

    analyse_concentration(stem, dye, unit, conc, records, blank_A)


def fit_channels(signal, c_all, Y, sd_blank, unit):
    """Straight-line fit of signal vs concentration for every channel."""
    out = []
    for j, w in enumerate(WL):
        y = Y[:, j]
        ok = np.isfinite(y)
        if ok.sum() < 3:
            continue
        slope, icpt = np.polyfit(c_all[ok], y[ok], 1)
        pred = slope * c_all[ok] + icpt
        ss_tot = np.sum((y[ok] - y[ok].mean()) ** 2)
        r2 = 1 - np.sum((y[ok] - pred) ** 2) / ss_tot if ss_tot else np.nan
        lod = 3 * sd_blank[j] / abs(slope) if slope else np.nan
        out.append({"signal": signal, "wavelength_nm": int(w), "slope_per_unit": slope,
                    "intercept": icpt, "r_squared": r2, "blank_sd": sd_blank[j],
                    f"LOD_{unit}": lod, "max_abs": np.nanmax(np.abs(y))})
    return out


def analyse_concentration(stem, dye, unit, conc, records, blank_A):
    c_all = np.array([rec[0] for rec in records])
    sets = {"A": (np.array([rec[2] for rec in records]), [b[0] for b in blank_A]),
            "ODs": (np.array([rec[3] for rec in records]), [b[1] for b in blank_A])}

    summary, peaks = [], {}
    for sig, (Y, blanks) in sets.items():
        sd = np.nanstd(np.array(blanks), axis=0, ddof=1) if len(blanks) > 1 \
            else np.full(len(WL), np.nan)
        rows = fit_channels(sig, c_all, Y, sd, unit)
        summary += rows
        if not rows:
            continue
        top = np.nanmean(Y[c_all == max(conc)], axis=0)
        cand = np.where(WL <= COLOUR_MAX_NM, np.abs(top), np.nan) if sig == "A" else np.abs(top)
        if np.isfinite(cand).any():
            pk = int(np.nanargmax(cand))
            fit = next((x for x in rows if x["wavelength_nm"] == WL[pk]), None)
            if fit:
                peaks[sig] = (pk, fit)

    if not summary:
        print("Not enough valid points to fit.")
        return
    with open(stem + "_summary.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(summary[0]))
        w.writeheader()
        for x in summary:
            w.writerow({k: (f"{v:.5g}" if isinstance(v, float) else v) for k, v in x.items()})

    names = {"A": "absorbance", "ODs": "scatter OD"}
    label = {"A": "Absorbance", "ODs": "Scatter OD"}
    print()
    for sig, (pk, x) in peaks.items():
        print(f"{dye} {names[sig]}: peak channel {WL[pk]} nm  slope {x['slope_per_unit']:.4f} /{unit}  "
              f"intercept {x['intercept']:+.4f}  R² {x['r_squared']:.4f}  "
              f"LOD {x[f'LOD_{unit}']:.3g} {unit}")
    if "A" in peaks and np.nanmax(sets["A"][0][:, peaks["A"][0]]) > 1.5:
        print("   Note: A > 1.5 at the top concentration - check those points for curvature.")
    print(f"Saved {stem}.csv and {stem}_summary.csv")

    fig, axes = plt.subplots(2, 2, figsize=(11, 8))
    for row, sig in enumerate(("A", "ODs")):
        Y = sets[sig][0]
        a1, a2 = axes[row]
        for c in conc:
            a1.plot(WL, np.nanmean(Y[c_all == c], axis=0), "o-", ms=3, label=f"{c:g} {unit}")
        a1.set_xlabel("Wavelength (nm)")
        a1.set_ylabel(label[sig])
        a1.set_title(f"{dye}: {names[sig]} spectra by concentration")
        a1.legend(fontsize=7)
        a1.grid(alpha=0.3)
        if sig in peaks:
            pk, x = peaks[sig]
            a2.plot(c_all, Y[:, pk], "o", label="scans")
            xs = np.linspace(0, max(conc), 50)
            a2.plot(xs, x["slope_per_unit"] * xs + x["intercept"], "-",
                    label=f"fit, R² = {x['r_squared']:.4f}")
            a2.set_ylabel(f"{label[sig]} at {WL[pk]} nm")
            a2.legend(fontsize=8)
        a2.set_xlabel(f"Concentration ({unit})")
        a2.set_title(f"{label[sig]} vs concentration")
        a2.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(stem + ".png", dpi=150)
    plt.pause(0.1)
    print(f"Saved {stem}.png")


def test_hysteresis(sess):
    """LED brightness sweep 0 -> 100 -> 0 % (see led_hysteresis.py)."""
    import led_hysteresis as lh
    led = ask("LED to sweep (uv / white / both)", "both").lower()
    leds = ["uv", "white"] if led == "both" else [led if led in ("uv", "white") else "uv"]
    step = ask("Brightness step (%)", 10, int)
    for l in leds:
        reps = ask(f"Readings per level for {l}", 3 if l == "uv" else 1, int)
        path = lh.sweep(sess.ser, l, step, reps, auto=True, prefix=sess.name)
        lh.analyse(path)
    sess.I0 = None                                 # exposure was re-set: next test re-blanks
    print("Exposure settings changed - the next measurement will take a fresh blank.")


def test_thermal(sess):
    """LED warm-up droop and cool-down recovery -> how long to wait between scans."""
    import led_thermal as lt
    led = ask("LED to test (uv / white / both)", "white").lower()
    leds = ["uv", "white"] if led == "both" else [led if led in ("uv", "white") else "white"]
    rest = ask("Rest with LEDs off before the cold baseline (s)", 120, float)
    heat = ask("Heating time with the LED held on (s; Enter = 20 s white / 5 s UV; "
               "UV is probed every 0.1 s)", "auto")
    heat = None if heat == "auto" else float(heat)
    cool = ask("Cool-down watch time (s)", 300, float)
    tol = ask("Allowed absorbance error from LED temperature (A)", 0.001, float)
    for l in leds:
        path = lt.run(sess.ser, l, rest, heat, cool, prefix=sess.name)
        lt.analyse(path, tol)
    sess.I0 = None                                 # exposure was re-set: next test re-blanks
    print("Exposure settings changed - the next measurement will take a fresh blank.")


def test_drift(sess):
    """Blank re-measured at set times after a fresh blank -> drift in counts and in A."""
    times = input("Measure the blank after these times in min [5,10,15,30,60]: ").strip()
    try:
        times = sorted(float(x) for x in times.split(",")) if times else [5, 10, 15, 30, 60]
    except ValueError:
        print("   Not understood, using 5,10,15,30,60")
        times = [5, 10, 15, 30, 60]
    with_dark = ask("Dark scan at each time point too (y/n)", "y").lower().startswith("y")
    tol = ask("Absorbance error that should trigger a re-blank (A)", 0.005, float)
    print("Leave the blank cuvette in place and the cap closed for the whole test "
          f"(~{times[-1]:.0f} min). Ctrl-C stops early and still analyses what was taken.")
    sess.ensure_blank(fresh=True)
    t0 = sess.blank_t
    I0, D0 = sess.I0.copy(), sess.D.copy()

    stem = f"{sess.name}_drift_{datetime.now():%Y%m%d_%H%M%S}"
    rows = [(0.0, I0 + D0, D0, np.zeros(len(WL)))]
    try:
        for tm in times:
            while (left := t0 + 60 * tm - time.time()) > 0:
                print(f"\r   next blank at {tm:g} min - {left / 60:4.1f} min to go ", end="", flush=True)
                time.sleep(min(left, 15))
            print()
            D = run_scan(sess.ser, b"d") if with_dark else D0
            B = run_scan(sess.ser, b"s")
            warn_saturation(f"blank {tm:g} min", B)
            A = log_ratio(I0, B - D)                   # apparent A of the blank vs t = 0
            t_min = (time.time() - t0) / 60
            rows.append((t_min, B, D, A))
            sess.rows.append(make_row(f"blank_{tm:g}min", "drift", B, A))
            sess.save()
            print(f"   {t_min:5.1f} min: worst |A| = {np.nanmax(np.abs(A)):.4f} at "
                  f"{WL[np.nanargmax(np.abs(A))]} nm")
    except KeyboardInterrupt:
        print("\nStopped early - analysing the points taken.")

    with open(stem + ".csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_min"] + RAW_COLS + [f"dark_{x}" for x in WL] + A_COLS)
        for t, B, D, A in rows:
            w.writerow([f"{t:.2f}"] + [fmt(v) for v in B] + [fmt(v) for v in D]
                       + [fmt(v, 4) for v in A])
    analyse_drift(stem, rows, tol)


def analyse_drift(stem, rows, tol):
    if len(rows) < 3:
        print("Need at least two time points after t = 0 to estimate drift.")
        return
    t = np.array([r[0] for r in rows])
    B = np.array([r[1] for r in rows])
    D = np.array([r[2] for r in rows])
    A = np.array([r[3] for r in rows])
    summary = []
    for j, w in enumerate(WL):
        ok = np.isfinite(A[:, j])
        slope = np.polyfit(t[ok], A[ok, j], 1)[0] * 60 if ok.sum() >= 2 else np.nan
        over = np.flatnonzero(np.abs(A[:, j]) > tol)
        reblank = t[over[0]] if len(over) else np.nan
        summary.append({
            "wavelength_nm": int(w),
            "drift_A_per_h": slope,
            "max_abs_A": np.nanmax(np.abs(A[:, j])),
            "signal_change_pct": 100 * ((B[-1, j] - D[-1, j]) / (B[0, j] - D[0, j]) - 1),
            "dark_change_counts": D[-1, j] - D[0, j],
            "first_over_tol_min": reblank,
        })
    with open(stem + "_summary.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(summary[0]))
        w.writeheader()
        for s in summary:
            w.writerow({k: (f"{v:.5g}" if isinstance(v, float) else v) for k, v in s.items()})

    worst = max(summary, key=lambda s: abs(s["drift_A_per_h"]) if np.isfinite(s["drift_A_per_h"]) else 0)
    print(f"\nWorst channel {worst['wavelength_nm']} nm: drift {worst['drift_A_per_h']:+.4f} A/h, "
          f"signal change {worst['signal_change_pct']:+.2f} % over {t[-1]:.0f} min")
    firsts = [s["first_over_tol_min"] for s in summary if np.isfinite(s["first_over_tol_min"])]
    if firsts:
        print(f"Re-blank within ~{min(firsts):.0f} min to keep the blank error below {tol} A.")
    elif np.isfinite(worst["drift_A_per_h"]) and worst["drift_A_per_h"]:
        print(f"Stayed within ±{tol} A for the whole test; at the fitted rate the limit is "
              f"reached after ~{60 * tol / abs(worst['drift_A_per_h']):.0f} min.")
    print(f"Saved {stem}.csv and {stem}_summary.csv")

    fig, ax = plt.subplots(figsize=(8, 4.5))
    for j, w in enumerate(WL):
        ax.plot(t, A[:, j], "o-", ms=3, label=f"{w} nm")
    ax.axhspan(-tol, tol, color="tab:green", alpha=0.12, lw=0, label=f"±{tol} A")
    ax.axhline(0, color="0.5", lw=0.8)
    ax.set_xlabel("Time since blank (min)")
    ax.set_ylabel("Apparent absorbance of the blank")
    ax.set_title("Blank drift")
    ax.legend(fontsize=7, ncol=3)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(stem + ".png", dpi=150)
    plt.pause(0.1)
    print(f"Saved {stem}.png")


def test_check(sess):
    """I2C scan of both sensors' buses + a scatter test reading."""
    check_scatter(sess.ser)


TESTS = [
    ("Single measurement", test_single),
    ("Concentration series (serial dilution)", test_concentration),
    ("LED brightness hysteresis test", test_hysteresis),
    ("LED warm-up / cool-down test (how long to wait between scans)", test_thermal),
    ("Blank drift test (blank re-measured at 5, 10, 15, 30, 60 min)", test_drift),
    ("Check scatter sensor (I2C scan + test reading)", test_check),
]


def menu():
    print("\nChoose a test:")
    for i, (label, _) in enumerate(TESTS, 1):
        print(f"  {i}) {label}")
    print("  q) Quit")
    return input("> ").strip().lower()


# ---------------------------------------------------------------- main
def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    port = sys.argv[1]
    name = sys.argv[2] if len(sys.argv) > 2 else f"session_{datetime.now():%Y%m%d_%H%M%S}"
    plt.ion()

    # One folder per session for its csv / png / json / log; the health history stays here.
    here = os.path.dirname(os.path.abspath(__file__))
    if here not in sys.path:
        sys.path.insert(0, here)                    # tests import led_*.py after the chdir
    base = os.getcwd()
    slog.HEALTH_FILE = os.path.join(base, slog.HEALTH_FILE)
    os.makedirs(name, exist_ok=True)
    os.chdir(name)

    slog.start(name, port)
    load_juice_model(here)
    try:
        run_menu(port, name)
    finally:
        slog.close()
        os.chdir(base)
        print(f"All files for this session are in {os.path.join(base, name)}")


def run_menu(port, name):
    with serial.Serial(port, 115200, timeout=2) as raw:
        ser = slog.LoggedSerial(raw)                # every line to/from the board is logged
        wait_ready(ser)
        check_scatter(ser, verbose=False)          # silent if the scatter sensor is fine
        sess = Session(ser, name)
        while True:
            choice = menu()
            if choice in ("q", "quit", "exit"):
                break
            if not (choice.isdigit() and 1 <= int(choice) <= len(TESTS)):
                print("Type a number from the list, or q.")
                continue
            label = TESTS[int(choice) - 1][0]
            slog.write("INFO", f"--- test: {label}")
            try:
                TESTS[int(choice) - 1][1](sess)
            except KeyboardInterrupt:
                print("\nTest stopped - back to the menu.")
                slog.write("INFO", f"test stopped by user: {label}")
            except (serial.SerialException, OSError):
                slog.error(label, sys.exc_info()[1])
                raise                                   # the board is gone: stop the session
            except Exception as e:                      # keep the session alive, keep the evidence
                slog.error(label, e)
                print(f"\nERROR in '{label}': {e!r} - details in {name}.log. Back to the menu.")

    print(f"\nSaved {len(sess.rows)} scans to {sess.csv_path}")
    plt.ioff()
    if plt.get_fignums():
        plt.show()


if __name__ == "__main__":
    main()
