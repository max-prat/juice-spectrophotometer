"""Session log + device health history for spectro_session.py.

<session>.log       Everything from one session, timestamped:
                      OUT  what the script printed      IN   what you typed
                      TX   bytes sent to the board      RX   every line the board sent
                      ERR  errors, with traceback       HLTH health check results
                    It ends with a summary (scans, repeats, warnings, failed reads, files).

device_health.csv   One row per blank, appended across ALL sessions (kept in the folder you
                    run the script from). Each row holds LED brightness as seen by both
                    sensors, dark levels, scatter-sensor status and the sketch version.
                    After each blank the new row is compared with the median of the earlier
                    ones, and anything unusual is printed and logged:
                      LED index < 80 % of usual  -> LED dimming, misalignment, dirty optics
                      LED index > 125 % of usual -> changed setup or stray light
                      one channel off, others normal -> that channel / filter / optics
                      dark counts high           -> light leak or sensor fault
                      scatter sensor missing or failing reads

LED brightness index = (blank - dark) / (integration steps x gain), i.e. counts per step at
1x gain. It does not depend on the auto-exposure settings, so it can be compared between
sessions even when auto-expose picked a different gain or ASTEP.

Rebuild the history from older sessions' CSV + settings files:
    python3 session_log.py --backfill
"""
import builtins
import csv
import glob
import json
import os
import platform
import sys
import traceback
from collections import Counter
from datetime import datetime

import numpy as np

HEALTH_FILE = "device_health.csv"
LOW, HIGH = 0.80, 1.25          # flag LED index outside 80-125 % of the usual level
MIN_HISTORY = 3                 # comparisons start once this many earlier blanks exist
DARK_LIMIT = 50                 # counts; dark above this (and 3x usual) is flagged

_log = None
_path = None
counts = Counter()
state = {"scatter": "not_checked", "sketch": "unknown", "session": None}
_orig_input = builtins.input


# ---------------------------------------------------------------- log file
def _ts():
    return datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]


def write(tag, text):
    if _log is None:
        return
    for line in (str(text).splitlines() or [""]):
        _log.write(f"{_ts()} {tag:<4} {line}\n")
    _log.flush()


class _Tee:
    """Copies everything printed to the log, one line at a time."""

    def __init__(self, stream):
        self.stream, self.buf = stream, ""

    def write(self, s):
        self.stream.write(s)
        self.buf += s
        while "\n" in self.buf:
            line, self.buf = self.buf.split("\n", 1)
            line = line.split("\r")[-1].rstrip()          # countdowns overwrite with \r
            if line.strip():
                write("OUT", line)
                if "WARNING" in line:
                    counts["warnings"] += 1
                if line.lstrip().startswith("Repeating"):
                    counts["repeats"] += 1
        return len(s)

    def flush(self):
        self.stream.flush()

    def __getattr__(self, name):
        return getattr(self.stream, name)


def _input(prompt=""):
    ans = _orig_input(prompt)
    if isinstance(sys.stdout, _Tee):
        sys.stdout.buf = ""                               # the prompt is logged below
    write("IN", f"{str(prompt).strip()}  ->  {ans!r}")
    return ans


class LoggedSerial:
    """Wraps the serial port so every line sent and received goes to the log."""

    def __init__(self, ser):
        object.__setattr__(self, "_ser", ser)

    def readline(self):
        b = self._ser.readline()
        if b:
            line = b.decode(errors="ignore").rstrip()
            write("RX", line)
            if line.startswith("DATA,") and "NaN" in line:
                counts["transmission_NaN_lines"] += 1
            elif line.startswith("SCAT,") and "NaN" in line:
                counts["scatter_NaN_lines"] += 1
            elif line.startswith("INFO: scatter saturated"):
                counts["scatter_gain_drops"] += 1
            elif line.startswith(("WARN", "ERROR")):
                counts["board_warnings"] += 1
            elif line == "END":
                counts["scans"] += 1
        return b

    def write(self, data):
        write("TX", data.decode(errors="ignore").strip() if isinstance(data, bytes) else data)
        return self._ser.write(data)

    def __getattr__(self, name):
        return getattr(self._ser, name)

    def __setattr__(self, name, value):
        setattr(self._ser, name, value)

    def __enter__(self):
        return self

    def __exit__(self, *a):
        return self._ser.__exit__(*a)


def start(session, port):
    """Open <session>.log, copy all output/input to it, return nothing."""
    global _log, _path
    _path = session + ".log"
    _log = open(_path, "a", encoding="utf-8")
    state["session"] = session
    write("INFO", f"=== session {session} started, port {port}")
    write("INFO", f"cwd {os.getcwd()}  python {platform.python_version()}  numpy {np.__version__}  "
                  f"{platform.platform()}")
    here = os.path.dirname(os.path.abspath(__file__))
    for f in (os.path.join(here, "spectro_session.py"),
              os.path.join(here, "spectro_session", "spectro_session.ino")):
        if os.path.exists(f):
            write("INFO", f"file {f} modified {datetime.fromtimestamp(os.path.getmtime(f)):%Y-%m-%d %H:%M}")
    sys.stdout = _Tee(sys.stdout)
    builtins.input = _input


def error(where, exc):
    counts["errors"] += 1
    write("ERR", f"{where}: {exc!r}")
    write("ERR", traceback.format_exc())


def close():
    global _log
    if _log is None:
        return
    summary = ", ".join(f"{k} {v}" for k, v in sorted(counts.items())) or "nothing recorded"
    write("SUM", f"scatter sensor: {state['scatter']}, sketch: {state['sketch']}")
    write("SUM", summary)
    files = sorted(f for f in glob.glob(f"{state['session']}*") if not f.endswith(".log"))
    if files:
        write("SUM", "files: " + ", ".join(files))
    write("INFO", "=== session ended")
    if isinstance(sys.stdout, _Tee):
        sys.stdout.flush()
        sys.stdout = sys.stdout.stream
    builtins.input = _orig_input
    _log.close()
    _log = None
    print(f"Log saved to {_path}")


# ---------------------------------------------------------------- device health
def _fields(wl):
    return (["timestamp", "session", "sketch", "scatter_status", "flags",
             "uv_gain", "uv_astep", "white_gain", "white_astep",
             "uv_led_index", "white_led_index", "scat_uv_index", "scat_white_index",
             "trans_dark_max", "scat_dark_max"]
            + [f"idx_{w}" for w in wl] + [f"sidx_{w}" for w in wl])


def _indices(wl, settings, D, B, SD, S):
    """LED brightness index per channel for the transmission (idx) and scatter (sidx) sensors."""
    uv = wl <= 425
    steps = np.where(uv, 100 * (settings["uv_astep"] + 1), 100 * (settings["white_astep"] + 1))
    gain = np.where(uv, settings["uv_gain"], settings["white_gain"])
    fs = np.minimum(steps, 65535)
    idx = (B - D) / (steps * gain)
    idx[B >= 0.98 * fs] = np.nan                               # saturated: no information
    sidx = (S - SD) / (steps * 2048.0) if S is not None else np.full(len(wl), np.nan)
    med = lambda a: float(np.nanmedian(a)) if np.isfinite(a).any() else np.nan
    return idx, sidx, {"uv_led_index": med(idx[uv]), "white_led_index": med(idx[~uv]),
                       "scat_uv_index": med(sidx[uv]), "scat_white_index": med(sidx[~uv])}


def _history(wl, session):
    if not os.path.exists(HEALTH_FILE):
        return []
    with open(HEALTH_FILE) as f:
        return [r for r in csv.DictReader(f) if r.get("session") != session]


def _f(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return np.nan


def record_blank(session, wl, settings, D, B, SD=None, S=None, when=None, quiet=False):
    """Append one health row for this blank and compare it with earlier sessions.
    D, B: transmission dark / blank raw counts; SD, S: scatter dark / blank (2048x, raw)."""
    wl = np.asarray(wl)
    D, B = np.asarray(D, float), np.asarray(B, float)
    SDa = None if SD is None else np.asarray(SD, float)
    Sa = None if S is None else np.asarray(S, float)
    idx, sidx, summ = _indices(wl, settings, D, B, SDa, Sa)
    row = {"timestamp": (when or datetime.now()).isoformat(timespec="seconds"),
           "session": session, "sketch": state["sketch"], "scatter_status": state["scatter"],
           "uv_gain": settings["uv_gain"], "uv_astep": settings["uv_astep"],
           "white_gain": settings["white_gain"], "white_astep": settings["white_astep"],
           "trans_dark_max": float(np.nanmax(D)) if np.isfinite(D).any() else np.nan,
           "scat_dark_max": float(np.nanmax(SDa)) if SDa is not None and np.isfinite(SDa).any() else np.nan}
    row.update(summ)
    row.update({f"idx_{w}": v for w, v in zip(wl, idx)})
    row.update({f"sidx_{w}": v for w, v in zip(wl, sidx)})

    hist = _history(wl, session)
    msgs = report(row, hist, wl, show=not quiet)
    row["flags"] = sum(1 for m in msgs if not m.startswith("baseline"))
    new = not os.path.exists(HEALTH_FILE)
    fields = _fields(wl)
    if not new:                                   # keep the existing file's columns
        with open(HEALTH_FILE) as f:
            fields = next(csv.reader(f), fields)
    with open(HEALTH_FILE, "a", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
        if new:
            w.writeheader()
        w.writerow({k: (f"{v:.6g}" if isinstance(v, float) else v) for k, v in row.items()})
    return row


def report(row, hist, wl, show=True):
    """Health check of one blank against the earlier, unflagged ones. Returns the messages."""
    msgs = []
    if row["scatter_status"] not in ("ok", "not_checked"):
        msgs.append(f"scatter sensor status '{row['scatter_status']}' - scatter data unusable "
                    "(menu option 6 for details)")
    good = [h for h in hist if not h.get("flags") or _f(h.get("flags")) == 0]
    base = good if len(good) >= MIN_HISTORY else hist      # baseline = sessions with no flags
    if len(base) < MIN_HISTORY:
        msgs.append(f"baseline building: {len(base)} earlier blank(s) in {HEALTH_FILE}; "
                    f"comparisons start after {MIN_HISTORY}")
    else:
        ref = lambda k: np.nanmedian([_f(h.get(k)) for h in base])
        ratio = {}
        for k in ("uv_led_index", "white_led_index", "scat_uv_index", "scat_white_index"):
            r0, now = ref(k), row[k]
            ratio[k] = now / r0 if np.isfinite(r0) and r0 > 0 and np.isfinite(now) else np.nan
        off = lambda r: np.isfinite(r) and not (LOW <= r <= HIGH)
        for led, tk, sk in (("UV", "uv_led_index", "scat_uv_index"),
                            ("white", "white_led_index", "scat_white_index")):
            rt, rs = ratio[tk], ratio[sk]
            if not (off(rt) or off(rs)):
                continue
            word = lambda r: "LOW" if r < LOW else "HIGH"
            seen = [f"transmission sensor {100 * rt:.0f} %" if np.isfinite(rt) else None,
                    f"scatter sensor {100 * rs:.0f} %" if np.isfinite(rs) else None]
            seen = ", ".join(x for x in seen if x)
            if off(rt) and off(rs) and (rt < LOW) == (rs < LOW):
                cause = ("both sensors see the change, so it is the LED itself (dimming, drive "
                         "current, supply)" if rt < LOW else
                         "both sensors see more light: LED current up, or stray light")
            elif off(rt) and np.isfinite(rs):
                cause = ("only the transmission sensor sees it, so the LED is fine: check the "
                         "cuvette (dirty, wrong type), alignment, or the transmission sensor")
            elif off(rs) and np.isfinite(rt):
                cause = ("only the scatter sensor sees it: scatter sensor, its alignment, or a "
                         "different cuvette/blank (scatter is very sensitive to these)")
            else:
                cause = ("LED dimming, misalignment, dirty cuvette or optics" if min(rt, rs) < LOW
                         else "changed setup, different cuvette, or stray light")
            msgs.append(f"{word(rt if off(rt) else rs)}: {led} LED vs usual - {seen} - {cause}")

        # Channel by channel: flag uneven changes within one LED's channels
        for pre, sensor in (("idx_", "transmission"), ("sidx_", "scatter")):
            for led, sel in (("UV", wl <= 425), ("white", wl > 425)):
                rr = {}
                for w in wl[sel]:
                    r0, now = ref(f"{pre}{w}"), row[f"{pre}{w}"]
                    if np.isfinite(r0) and r0 > 0 and np.isfinite(now):
                        rr[int(w)] = now / r0
                if len(rr) < 2:
                    continue
                vals = np.array(list(rr.values()))
                med = np.median(vals)
                odd = {w: r for w, r in rr.items() if not (LOW <= r / med <= HIGH)}
                if odd:
                    detail = ", ".join(f"{w} nm {100 * r:.0f} %" for w, r in rr.items()) \
                        if len(rr) <= 3 else ", ".join(f"{w} nm {100 * r:.0f} %" for w, r in odd.items())
                    msgs.append(f"{sensor} channels under the {led} LED changed unevenly ({detail} "
                                "of usual) - one channel/filter, something in its light path, or "
                                "an LED colour shift, rather than the LED as a whole")

        for key, label in (("trans_dark_max", "transmission"), ("scat_dark_max", "scatter")):
            r0, now = ref(key), row[key]
            if np.isfinite(now) and now > DARK_LIMIT and (not np.isfinite(r0) or now > 3 * max(r0, 1)):
                msgs.append(f"{label} dark is {now:.0f} counts (usual {r0:.0f}) "
                            "- light leak (cap, room light) or sensor fault")
    flags = [m for m in msgs if not m.startswith("baseline")]
    if show:
        print("   Health check: " + ("all normal" if not flags else f"{len(flags)} item(s) - "
                                      "see below and device_health.csv"))
        for m in msgs:
            print("     - " + m)
    for m in msgs:
        write("HLTH", m)
    if not msgs:
        write("HLTH", "all normal")
    counts["health_flags"] += len(flags)
    return msgs


# ---------------------------------------------------------------- backfill
def backfill():
    """Rebuild device_health.csv from older sessions (<session>.csv + <session>_settings.json).
    Uses the last dark/blank pair in each session (the one the settings file belongs to)."""
    wl = np.array([405, 425, 450, 475, 515, 550, 555, 600, 640, 690, 745, 855])
    if os.path.exists(HEALTH_FILE):
        sys.exit(f"{HEALTH_FILE} already exists - rename it first if you want to rebuild it.")
    n = 0
    found = glob.glob("session_*_settings.json") + glob.glob("session_*/session_*_settings.json")
    for sj in sorted(found, key=os.path.basename):
        stem = sj[: -len("_settings.json")]       # with its session folder, if any
        session = os.path.basename(stem)
        if not os.path.exists(stem + ".csv"):
            continue
        settings = json.load(open(sj))
        with open(stem + ".csv") as f:
            rows = list(csv.DictReader(f))
        darks = [r for r in rows if r.get("type") == "dark"]
        blanks = [r for r in rows if r.get("type") == "blank"]
        if not darks or not blanks:
            continue
        d, b = darks[-1], blanks[-1]
        get = lambda r, pre: np.array([_f(r.get(f"{pre}{w}")) for w in wl])
        G = get(b, "scat_gain_")
        # scatter blank, dark-subtracted and scaled to 2048x (dark only known at 2048x)
        S = np.where(G == 2048, (get(b, "scat_") - get(d, "scat_")), np.nan)
        SD = np.zeros(len(wl))
        scat = np.isfinite(S).any()
        state["scatter"] = "ok" if scat else "no_data"
        state["sketch"] = "unknown (backfilled)"
        when = datetime.fromisoformat(b["timestamp"]) if b.get("timestamp") else None
        record_blank(session, wl, settings, get(d, "raw_"), get(b, "raw_"),
                     SD if scat else None, S if scat else None, when=when, quiet=True)
        n += 1
        print(f"   {session}: added")
    print(f"Backfilled {n} session(s) into {HEALTH_FILE}")


if __name__ == "__main__":
    if "--backfill" in sys.argv:
        backfill()
    else:
        print(__doc__)
