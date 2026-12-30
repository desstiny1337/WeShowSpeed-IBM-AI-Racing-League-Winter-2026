"""Fitness (to minimise) from episode metrics; track sets; theta <-> parameter overrides. Python 3.9."""
import numpy as np

from ws_pilot.expert.driver import BOUNDS, make_params, params_dict

TRAIN = {"corkscrew": 2.0, "aalborg": 1.0, "alpine-1": 1.0, "forza": 1.0, "e-track-3": 1.0, "g-track-2": 1.0,
         "ruudskogen": 1.0}
HELD_OUT = ["eroad", "e-track-6", "g-track-1", "wheel-1", "street-1"]
# lap-3 reference times (s) measured with default params (cluster == Windows within 0.35 s); others calibrated at start
T_REF = {"corkscrew": 79.83, "aalborg": 76.66, "alpine-1": 139.05, "forza": 87.48}
PENALTY = {"unfinished": 5.0, "unfinished_progress": 3.0, "damage": 0.002, "out": 0.3, "margin_start": 0.85,
           "margin": 2.0}


def tunable_names(tune=None):
    names = list(tune) if tune else list(BOUNDS)
    bad = [n for n in names if n not in BOUNDS]
    if bad:
        raise KeyError("not in BOUNDS: %s" % bad)
    return names


def default_theta(names):
    d = params_dict(make_params())
    return np.array([(d[n] - BOUNDS[n][0]) / (BOUNDS[n][1] - BOUNDS[n][0]) for n in names])


def theta_to_overrides(theta, names):
    return {n: BOUNDS[n][0] + float(min(1.0, max(0.0, t))) * (BOUNDS[n][1] - BOUNDS[n][0])
            for n, t in zip(names, theta)}


def lap_metric(res, laps):
    """Mean of laps 2..laps (lap 1 is a standing start); single lap -> that lap. None if not enough laps."""
    lt = res.get("lap_times") or []
    sel = lt[1:laps] if laps > 1 else lt[:1]
    return float(np.mean(sel)) if len(sel) == max(1, laps - 1) else None


def episode_cost(res, laps, t_ref, pen=None):
    p = dict(PENALTY)
    p.update(pen or {})
    lm = lap_metric(res, laps)
    dmg, outs = float(res.get("damage") or 0), float(res.get("outs") or 0)
    extra = p["damage"] * dmg + p["out"] * outs + p["margin"] * max(0.0, float(res.get("max_abs_trackPos") or 0)
                                                                    - p["margin_start"])
    if res.get("status") != "done" or lm is None or res.get("laps_done", 0) < laps:
        frac = min(len(res.get("lap_times") or []), laps) / float(laps)
        return p["unfinished"] + p["unfinished_progress"] * (1.0 - frac) + extra
    return lm / t_ref + extra


def aggregate(costs, weights):
    w = np.array([weights[t] for t in costs])
    return float(np.dot(w, [costs[t] for t in costs]) / w.sum())


# ---- per-track fitness (C09): lap 1 (standing start) counted separately, laps 2..N by mean/best, spread penalty -------------
PERTRACK_FIT = {"w_lap1": 2.0, "w_rest": 1.0, "best_frac": 0.5, "w_spread": 3.0, "min_laps": 3}
PERTRACK_PENALTY = {"unfinished": 5.0, "unfinished_progress": 3.0, "damage": 0.005, "out": 1.0, "margin_start": 0.9, "margin": 3.0}


def lap_ref(res, laps):
    """Reference {"l1", "rest"} from a finished baseline episode (rest = mean of laps 2..N); None if unfinished."""
    lt = res.get("lap_times") or []
    if res.get("status") != "done" or len(lt) < laps or laps < 2:
        return None
    return {"l1": float(lt[0]), "rest": float(np.mean(lt[1:laps]))}


def lap_stats(res, laps):
    lt = (res.get("lap_times") or [])[:laps]
    if len(lt) < laps:
        return None
    rest = np.array(lt[1:])
    return {"l1": float(lt[0]), "rest_mean": float(rest.mean()), "rest_best": float(rest.min()),
            "spread": float(rest.max() - rest.min())}


def episode_cost_pertrack(res, laps, ref, pen=None, fit=None):
    """Per-track cost, ~1.0 at the baseline. time term = (w1*l1/ref1 + w_rest*((1-bf)*mean + bf*best)/ref_rest)/(w1+w_rest);
    + w_spread*(max-min of laps 2..N)/ref_rest + the C07 safety penalties (damage, outs, |trackPos| margin) over the whole run."""
    p = dict(PERTRACK_PENALTY)
    p.update(pen or {})
    f = dict(PERTRACK_FIT)
    f.update(fit or {})
    dmg, outs = float(res.get("damage") or 0), float(res.get("outs") or 0)
    extra = p["damage"] * dmg + p["out"] * outs + p["margin"] * max(0.0, float(res.get("max_abs_trackPos") or 0) - p["margin_start"])
    st = lap_stats(res, laps) if res.get("status") == "done" else None
    if st is None:
        frac = min(len(res.get("lap_times") or []), laps) / float(laps)
        return p["unfinished"] + p["unfinished_progress"] * (1.0 - frac) + extra
    bf = f["best_frac"]
    rest = (1 - bf) * st["rest_mean"] + bf * st["rest_best"]
    time_term = (f["w_lap1"] * st["l1"] / ref["l1"] + f["w_rest"] * rest / ref["rest"]) / (f["w_lap1"] + f["w_rest"])
    return time_term + f["w_spread"] * st["spread"] / ref["rest"] + extra
