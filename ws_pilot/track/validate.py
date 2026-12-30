"""Validation of parsed track geometry against closure and telemetry logs."""
import csv
import glob
import math
import os

RUNS_DIR = r"C:\RaceYourCode\gym_torcs\runs"
CLOSE_DIST_M = 3.0      # allowed |end - start| (m)
CLOSE_HEAD_DEG = 2.0    # allowed heading mismatch (deg)
STEER_MIN = 0.2         # |steer| threshold for sign check
CURV_MIN = 1.0 / 300.0  # ignore near-straight points in sign check
V_MIN = 10.0            # m/s? log 'v' is speedX (km/h in SCR) -> only need moving


def closure_ok(tr):
    c = tr["closure"]
    return c["dist"] < CLOSE_DIST_M and abs(c["dheading_deg"]) < CLOSE_HEAD_DEG


def find_logs(name):
    """CSV telemetry files for a track in runs/ (name in file name or parent dir)."""
    out = []
    for p in glob.glob(os.path.join(RUNS_DIR, "**", "*.csv"), recursive=True):
        if name in os.path.basename(p) or name in os.path.basename(os.path.dirname(p)):
            out.append(p)
    return sorted(out)


def read_rows(path):
    """Rows as dicts with floats for dfs (distFromStart), steer, v; None-safe."""
    rows = []
    with open(path, "r") as f:
        for r in csv.DictReader(f):
            try:
                d = float(r.get("dfs", r.get("distFromStart")))
                st = float(r["steer"])
                v = float(r.get("v", r.get("speedX", 0)))
            except (TypeError, ValueError, KeyError):
                continue
            rows.append((d, st, v))
    return rows


def lap_length_from_logs(name):
    """max(distFromStart) over logs of this track, or None."""
    best = None
    for p in find_logs(name):
        try:
            rows = read_rows(p)
        except Exception:
            continue
        if rows:
            m = max(r[0] for r in rows)
            best = m if best is None else max(best, m)
    return best


def steer_sign_check(tr):
    """Fraction of (|steer|>0.2, curved) samples where sign(steer)==sign(curvature).

    Returns (fraction, n) or (None, 0) when no log.
    """
    agree = n = 0
    step = tr["step"]
    nn = len(tr["s"])
    for p in find_logs(tr["name"]):
        for d, st, v in read_rows(p):
            if d < 0 or abs(st) < STEER_MIN or v < 1.0:
                continue
            k = tr["curvature"][int(d / step) % nn]
            if abs(k) < CURV_MIN:
                continue
            n += 1
            if (k > 0) == (st > 0):
                agree += 1
    if n == 0:
        return None, 0
    return agree / float(n), n


def stats(tr):
    ks = [abs(k) for k in tr["curvature"] if abs(k) > 1e-9]
    return dict(min_radius=(1.0 / max(ks)) if ks else float("inf"),
                wmin=min(tr["width"]), wmax=max(tr["width"]))
