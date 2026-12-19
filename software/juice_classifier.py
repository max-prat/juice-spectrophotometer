"""Juice identification from one AS7343 absorbance scan (vector / cosine model).

The model file (juice_model.json) is written by juice_classification.ipynb.

Idea (Beer-Lambert in vector form): over the model's channels (model["channels_nm"]; currently
the 8 channels 405-600 nm) a juice's absorbance is
    A = c * l * eps,     eps = extinction vector of that juice over those channels,
so the DIRECTION of A identifies the juice and its LENGTH along that direction gives the
concentration. For each juice the model stores a unit "characteristic vector" u (the mean of the
training unit vectors, renormalised) and the calibration  A.u = a + k*c,  fitted over the range
where Beer-Lambert holds for that juice (orange, pineapple 0-0.1; blackcurrant, apple 0.1-1.0
relative). eps_eff = k / l (A per unit relative concentration per cm). Concentrations are
relative to the undiluted juice (1 = neat).

Rules for what is quoted:
  * concentration only inside the calibrated range (else: dilute and remeasure); below the limit
    of detection LOD = 3 sd_blank / k it is "not detected". Below the limit of quantification
    LOQ = 10 sd_blank / k it is still reported, flagged "low concentration limit";
  * low concentration limit is also flagged (value still reported) when ANY model channel reads
    below its own LOQ in absorbance, model["channel_loq_A"] = 10 x the blank SD of that channel;
  * "not detected" (no juice, no value) when ALL model channels read below their own LOQ
    (model["channel_loq_A"]): an empty cuvette or a sample too dilute to measure;
  * the identity is always given as "most like ...", with a probability and an uncertainty flag.

classify(A, model) returns a dict; report(result) turns it into lines for the console.
"""
import json

import numpy as np

MODEL_WL = [405, 425, 450, 475, 515, 550, 555, 600, 640, 690, 745]
MIN_CHANNELS = 5          # fewest channels the cosine is computed on


def load_model(path):
    with open(path) as f:
        return json.load(f)


def _vector(A, wl=None, model_wl=None):
    """Pick the model's channels out of a scan (model_wl: the channels the model was trained on)."""
    A = np.asarray(A, float)
    model_wl = list(model_wl or MODEL_WL)
    if wl is None:
        wl = MODEL_WL if len(A) == len(MODEL_WL) else MODEL_WL + [855]
    lookup = dict(zip(wl, A))
    return np.array([lookup.get(w, np.nan) for w in model_wl], float)


def classify(A, model, wl=None, drop_saturated=False):
    mwl = list(model.get("channels_nm", MODEL_WL))     # channels the model uses
    x = _vector(A, wl, mwl)
    names = model["juice_order"]
    U = np.array([model["juices"][j]["vector"] for j in names], float)
    lim = model["limits"]
    finite = np.isfinite(x)
    res = {"juices": names, "missing_channels": [w for w, o in zip(mwl, finite) if not o]}
    if finite.sum() < MIN_CHANNELS:
        res.update(status="no_reading", best=None)
        return res

    # Cosine on the channels that have a usable reading. Channels with no light left are NaN.
    # By default every model channel is used, saturated or not (A > A_max still triggers
    # "dilute and remeasure"). drop_saturated=True leaves channels above A_max out of the shape.
    use = finite.copy()
    sat = finite & (x > lim["A_max"])
    if drop_saturated and sat.any() and (use & ~sat).sum() >= MIN_CHANNELS:
        use &= ~sat
    res["channels_used"] = [w for w, o in zip(mwl, use) if o]
    xs, Us = x[use], U[:, use]
    norm = np.linalg.norm(xs)
    cos = (Us @ xs) / (np.linalg.norm(Us, axis=1) * norm) if norm > 0 else np.zeros(len(names))
    theta = np.degrees(np.arccos(np.clip(cos, -1, 1)))
    w = np.exp(-0.5 * (theta / lim["sigma_deg"]) ** 2)          # Gaussian-on-the-sphere weight
    prob = w / w.sum() if w.sum() > 0 else np.full(len(names), 1 / len(names))
    order = np.argsort(theta)
    b, r = int(order[0]), int(order[1])
    best = names[b]
    J = model["juices"][best]

    proj = float(np.nansum(x * np.asarray(J["vector"])))         # A . u_best, all finite channels
    c_hat = (proj - J["intercept"]) / J["slope"]
    a_max = float(np.nanmax(x))

    flags = []
    out_of_range = bool(res["missing_channels"]) or a_max > lim["A_max"] or c_hat > J["c_limit"]
    if res["missing_channels"]:
        flags.append(f"no light left at {', '.join(map(str, res['missing_channels']))} nm (too concentrated)")
    if a_max > lim["A_max"]:
        flags.append(f"peak A = {a_max:.2f} > {lim['A_max']:g} (detector near its limit)")
    if len(res["channels_used"]) < finite.sum():
        flags.append(f"shape compared on {len(res['channels_used'])} unsaturated channels only")
    if c_hat > J["c_limit"] and not res["missing_channels"]:
        flags.append(f"above the calibrated range of {best} (<= {J['c_max_train']:g} relative)")
    below_lod = c_hat < J["lod_c"]
    below_loq = c_hat < J["loq_c"]
    # per-channel LOQ (absorbance): flag, but keep reporting the concentration
    ch_loq = model.get("channel_loq_A")
    low_ch = ([w for w, xi, q, f in zip(mwl, x, ch_loq, finite) if f and xi < q]
              if ch_loq is not None and len(ch_loq) == len(mwl) else [])
    low_limit = bool(below_loq or low_ch)
    all_below_loq = bool(ch_loq is not None and len(ch_loq) == len(mwl) and finite.all()
                         and np.all(x < np.asarray(ch_loq, float)))
    if below_loq:
        flags.append(f"LOW CONCENTRATION LIMIT: below the LOQ of {best} "
                     f"(LOQ = {J['loq_c']:.4f} relative); value reported but not reliable")
    if low_ch:
        flags.append(f"LOW CONCENTRATION LIMIT: A below the channel LOQ (10 x blank SD) at "
                     f"{', '.join(map(str, low_ch))} nm ({len(low_ch)} of {len(mwl)} channels); "
                     f"value reported but treat it as approximate")
    poor = theta[b] > lim["theta_accept_deg"]
    if poor:
        flags.append(f"shape is {theta[b]:.1f} deg from the closest juice (3 sigma = "
                     f"{lim['theta_accept_deg']:.1f} deg): not a close match to any known juice")
    ambiguous = prob[b] < lim["p_confident"] or theta[r] <= lim.get("theta_ambiguous_deg", 3 * lim["sigma_deg"])
    if ambiguous:
        flags.append(f"could also be {names[r]} ({100 * prob[r]:.0f} %, {theta[r]:.1f} deg away)")

    if out_of_range:
        status = "dilute"
    elif below_lod or all_below_loq:
        status = "not_detected"
    elif below_loq:
        status = "below_loq"
    else:
        status = "ok"
    res.update(best=best, runner_up=names[r],
               theta_deg=dict(zip(names, np.round(theta, 2).tolist())),
               prob=dict(zip(names, np.round(prob, 4).tolist())),
               projection=proj, a_max=a_max, c_hat=c_hat, out_of_range=bool(out_of_range),
               below_loq=bool(below_loq), low_channels=low_ch, low_limit=low_limit,
               all_below_loq=all_below_loq,
               poor_match=bool(poor), ambiguous=bool(ambiguous),
               confident=bool(status == "ok" and not poor and not ambiguous),
               flags=flags, status=status)
    if status in ("ok", "below_loq"):                          # below the LOQ: reported anyway, flagged
        res["c_report"] = c_hat
        res["c_unc"] = 2 * J["c_resid_sd"]                     # ~95 % from the calibration scatter
        if ambiguous:                                           # the concentration depends on the juice
            R = model["juices"][names[r]]
            c_r = (float(np.nansum(x * np.asarray(R["vector"]))) - R["intercept"]) / R["slope"]
            if R["lod_c"] <= c_r <= R["c_limit"]:
                res["c_alt"] = (names[r], c_r, 2 * R["c_resid_sd"])
    return res


def report(res):
    """Plain-text lines for the console / session log."""
    if res.get("best") is None:
        return ["   Juice ID: no usable reading (check the blank and the cuvette)."]
    best = res["best"]
    if res["status"] == "not_detected":
        return ["   Juice ID: nothing detected - absorbance is below the limit of detection "
                "(blank-like). Use a less diluted sample."]
    p = res["prob"][best]
    tag = "confident" if res["confident"] else ("provisional" if res["status"] == "dilute" else "uncertain")
    lines = [f"   Juice ID: most like {best.upper()} ({100 * p:.0f} %, "
             f"{res['theta_deg'][best]:.1f} deg from its reference shape) - {tag}"]
    st = res["status"]
    if st == "dilute":
        lines.append("   Concentration: NOT reported - outside the range where Beer-Lambert holds.")
        lines.append("   -> Dilute the sample (e.g. 1:10 with the blank solvent) and measure it again;"
                     " the identity above is provisional until then.")
    elif st == "not_detected":
        lines.append("   Concentration: not detected (below the limit of detection)."
                     " Use a less diluted sample.")
    else:
        lines.append(f"   Concentration: {res['c_report']:.4f} +/- {res['c_unc']:.4f} relative "
                     f"(x neat {best} juice, if it is {best}; multiply by any dilution you made)")
        if "c_alt" in res:
            j2, c2, u2 = res["c_alt"]
            lines.append(f"                  {c2:.3f} +/- {u2:.3f} relative if it is {j2}")
        if res.get("low_limit"):
            lines.append("   ! LOW CONCENTRATION LIMIT - value reported anyway; a less diluted sample"
                         " would give a more reliable reading.")
    for f in res["flags"]:
        lines.append(f"   ! {f}")
    return lines
