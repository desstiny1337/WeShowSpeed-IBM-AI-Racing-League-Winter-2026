"""CLI: build racing-line tables  data/<track>.<tag>.line.json  (offline, numpy).

  py -3.14 -m ws_pilot.track.make_line --tracks corkscrew --tag v1 [--config cfg.json] [--set mu=1.9]
  py -3.14 -m ws_pilot.track.make_line --all
cfg.json: {"overrides": {...MapParams offline fields...}}.
"""
import argparse
import json
import os
import sys
import time
from dataclasses import asdict

import numpy as np

from ws_pilot.expert.map_driver import OFFLINE, make_map_params, line_path
from ws_pilot.track import line as L
from ws_pilot.track import parse
from ws_pilot.track import speed as S
from ws_pilot.track import surface

SKIP = ("e-track-1",)


def build(name, cfg):
    tr = parse.load_track(name)
    g = L.grid(tr, 1.0)
    zpp = S.zpp_of(g["z"], g["h"], int(round(cfg["zpp_win"] / g["h"])))
    gr = np.gradient(g["z"], g["h"])
    fr = np.asarray(surface.friction_profile(name, list(g["s"])))
    mu = cfg["mu"] * (fr / cfg["surf_ref"]) ** cfg["surf_pow"]
    e, lo, hi = L.min_curvature(tr, g, cfg)
    k, seg = L.exact_curvature(g, e)
    v, lap = S.profile(k, seg, zpp, cfg, mu, gr)
    hist = [round(lap, 3)]
    for _ in range(int(cfg["opt_iters"])):
        w = (np.mean(v) / v) ** cfg["opt_pow"]
        w /= w.mean()
        e2, _lo, _hi = L.min_curvature(tr, g, cfg, weights=w, e_init=e)
        k2, seg2 = L.exact_curvature(g, e2)
        v2, lap2 = S.profile(k2, seg2, zpp, cfg, mu, gr)
        hist.append(round(lap2, 3))
        if lap2 < lap:
            e, seg, k, v, lap = e2, seg2, k2, v2, lap2
        else:
            break
    fk = float(cfg.get("fwd_k", 1.0))
    if fk != 1.0:
        # runtime target: the traction (forward) pass with fwd_k x the acceleration model. The P-loop tracking a
        # realistic forward curve lags behind it on every exit (C08: -1.2 s/lap on corkscrew without it); the car's
        # own TCS / power then limit the exit. lap_pred and the line weights keep the realistic model.
        cf = dict(cfg, p_mass=cfg["p_mass"] * fk, a_grip=cfg["a_grip"] * fk)
        v, _lap_rt = S.profile(k, seg, zpp, cf, mu, gr)
    out = {
        "name": name, "length": tr["length"], "step": g["h"], "width": g["width"],
        "lap_pred": round(lap, 3), "lap_hist": hist, "cfg": cfg,
        "e": [round(float(a), 3) for a in e], "v": [round(float(a), 3) for a in v],
        "k": [round(float(a), 5) for a in k], "cx": [round(float(a), 3) for a in g["x"]],
        "cy": [round(float(a), 3) for a in g["y"]], "hd": [round(float(a), 5) for a in g["heading"]],
        "mu": [round(float(a), 3) for a in mu],
        "lo": [round(float(a), 2) for a in lo], "hi": [round(float(a), 2) for a in hi],
    }
    return out


def build_for(name, overrides=None):
    """In-memory table of one track for MapParams offline overrides (no file written). Deterministic."""
    mp = asdict(make_map_params(**(overrides or {})))
    cfg = {k: mp[k] for k in OFFLINE}
    if mp.get("lane"):       # C21: only when asked for, so that existing tables / their cfg stay unchanged
        cfg.update(lane=mp["lane"], lane_off=mp["lane_off"])
    return build(name, cfg)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--tracks", nargs="*", default=[])
    ap.add_argument("--all", action="store_true")
    ap.add_argument("--tag", default="v1")
    ap.add_argument("--config", default=None)
    ap.add_argument("--set", nargs="*", default=[])
    a = ap.parse_args(argv)
    ov = {}
    if a.config:
        with open(a.config) as f:
            ov.update(json.load(f).get("overrides", {}))
    for kv in a.set:
        k, v = kv.split("=")
        ov[k] = int(v) if v.lstrip("-").isdigit() else float(v)
    mp = asdict(make_map_params(**ov))
    cfg = {k: mp[k] for k in OFFLINE}
    names = [n for n in parse.list_tracks() if n not in SKIP] if a.all else a.tracks
    for n in names:
        t0 = time.time()
        out = build(n, cfg)
        with open(line_path(n, a.tag), "w") as f:
            json.dump(out, f, separators=(",", ":"))
        e = np.array(out["e"])
        v = np.array(out["v"])
        print("%-11s L=%6.0f pred=%7.2fs hist=%s |e|max=%.2f vmin=%.0f vmax=%.0f km/h  %.1fs" % (
            n, out["length"], out["lap_pred"], out["lap_hist"], abs(e).max(), v.min() * 3.6, v.max() * 3.6,
            time.time() - t0), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
