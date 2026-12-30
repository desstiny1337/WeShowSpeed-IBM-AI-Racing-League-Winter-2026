"""ES driver of the expert parameters.  python -m ws_pilot.learn.es_run --config cfg.json [--backend mock|local|cluster]
Resumes automatically from <run_dir>/ckpt.json. Python 3.9."""
import argparse
import json
import os
import subprocess
import sys
import time

import numpy as np

from ws_pilot.learn import fitness as F
from ws_pilot.learn import map_space as MS
from ws_pilot.learn.backends import ClusterBackend, Evaluator, LocalBackend, MockBackend
from ws_pilot.learn.es import ES, optimize

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DEFAULTS = {
    "tag": "es_trial", "seed": 0, "backend": "mock", "tune": None, "train": {"corkscrew": 2.0, "aalborg": 1.0, "forza": 1.0},
    "heldout": F.HELD_OUT, "laps": 2, "pairs": 8, "sigma": 0.05, "lr": 0.03, "generations": 14, "elite_every": 4,
    "jitter": 0.01, "t_ref": {}, "penalty": {}, "max_steps": 30000, "run_dir": None, "models_dir": None,
    "exchange": None, "stall_s": 900, "deadline": None,
    "driver": "expert", "base_params": None,   # driver "map": MapParams searched, expert params fixed from base_params json
}


def git_commit():
    try:
        return subprocess.check_output(["git", "rev-parse", "--short", "HEAD"], cwd=ROOT).decode().strip()
    except Exception:
        return None


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", required=True)
    ap.add_argument("--backend")
    ap.add_argument("--run-dir")
    ap.add_argument("--exchange")
    ap.add_argument("--deadline", type=float, help="epoch seconds; stop after the generation that still fits")
    ap.add_argument("--generations", type=int)
    ap.add_argument("--heldout", action="store_true", help="after training: ONE held-out evaluation (refused if done)")
    a = ap.parse_args(argv)
    cfg = dict(DEFAULTS)
    with open(a.config) as f:
        cfg.update(json.load(f))
    for k, v in (("backend", a.backend), ("run_dir", a.run_dir), ("exchange", a.exchange), ("deadline", a.deadline),
                 ("generations", a.generations)):
        if v is not None:
            cfg[k] = v
    run_dir = cfg["run_dir"] or os.path.join(ROOT, "runs", "es", cfg["tag"])
    models = cfg["models_dir"] or os.path.join(ROOT, "ws_pilot", "models", cfg["tag"])
    os.makedirs(run_dir, exist_ok=True)
    os.makedirs(models, exist_ok=True)
    is_map = cfg["driver"] == "map"
    base = {}
    if is_map and cfg["base_params"]:
        bp = cfg["base_params"] if os.path.isabs(cfg["base_params"]) else os.path.join(ROOT, cfg["base_params"])
        with open(bp) as f:
            base = json.load(f).get("overrides", {})
    names = MS.tunable_names(cfg["tune"]) if is_map else F.tunable_names(cfg["tune"])
    theta0 = MS.default_theta(names) if is_map else F.default_theta(names)
    if cfg["backend"] == "mock":
        backend = MockBackend()
    elif cfg["backend"] == "local":
        backend = LocalBackend()
    elif cfg["backend"] == "cluster":
        backend = ClusterBackend(cfg["exchange"] or os.path.join(run_dir, "exchange"), stall_s=cfg["stall_s"])
        backend.reset()
    else:
        raise SystemExit("unknown backend")
    ev = Evaluator(backend, names, cfg["train"], cfg["laps"], cfg["t_ref"], cfg["penalty"], cfg["jitter"], cfg["max_steps"],
                   os.path.join(run_dir, "evals.jsonl"), cfg["driver"], base)
    tref_path = os.path.join(run_dir, "t_ref.json")
    if os.path.exists(tref_path):
        with open(tref_path) as f:
            ev.t_ref.update(json.load(f))
    ev.calibrate(theta0)
    with open(tref_path, "w") as f:
        json.dump(ev.t_ref, f)

    log_f = open(os.path.join(run_dir, "gens.jsonl"), "a")

    def log(rec):
        log_f.write(json.dumps(rec) + "\n")
        log_f.flush()
        print(json.dumps(rec), flush=True)

    es = ES(theta0, cfg["pairs"], cfg["sigma"], cfg["lr"], cfg["seed"])
    ck = optimize(es, ev, cfg["generations"], os.path.join(run_dir, "ckpt.json"), theta0=theta0,
                  elite_every=cfg["elite_every"], deadline=cfg["deadline"], log_fn=log)
    log_f.close()
    best = np.array(ck["best_theta"])
    row = ev.episodes([best, theta0], None)
    pt = {n: [ev.per_track(r)[n] for r in row] for n in cfg["train"]}
    out = {"tag": cfg["tag"], "git": git_commit(), "seed": cfg["seed"], "generations_done": es.gen,
           "names": names, "theta": ck["best_theta"], "driver": cfg["driver"],
           "overrides": base if is_map else F.theta_to_overrides(best, names),
           "map_overrides": MS.theta_to_overrides(best, names) if is_map else None,
           "best_score": ck["best_score"], "base_score": ck["base_score"], "best_gen": ck["best_gen"],
           "tracks_train": cfg["train"], "tracks_heldout": cfg["heldout"], "laps": cfg["laps"], "t_ref": ev.t_ref,
           "nominal_train": {tr: {"best": _brief(row[0][tr], cfg["laps"]), "default": _brief(row[1][tr], cfg["laps"])}
                             for tr in cfg["train"]}, "config": cfg, "time": time.strftime("%Y-%m-%d %H:%M:%S")}
    hp = os.path.join(models, "heldout.json")
    if a.heldout:
        if os.path.exists(hp):
            print("held-out already evaluated once (%s); refusing" % hp)
        else:
            hev = Evaluator(backend, names, {t: 1.0 for t in cfg["heldout"]}, cfg["laps"], {}, cfg["penalty"], 0.0,
                            cfg["max_steps"], None, cfg["driver"], base)
            hev.calibrate(theta0)          # baseline on held-out for t_ref (also the 'default' column)
            row = hev.episodes([best, theta0], None)
            h = {tr: {"best": _brief(row[0][tr], cfg["laps"]), "default": _brief(row[1][tr], cfg["laps"]),
                      "cost_best": hev.per_track(row[0])[tr], "cost_default": hev.per_track(row[1])[tr]}
                 for tr in cfg["heldout"]}
            with open(hp, "w") as f:
                json.dump(h, f, indent=1)
            out["heldout"] = h
    with open(os.path.join(models, "best.json"), "w") as f:
        json.dump(out, f, indent=1)
    print("best_score %.4f (baseline %.4f) gen %s -> %s" % (ck["best_score"], ck["base_score"], ck["best_gen"], models))
    return out


def _brief(r, laps):
    return {"status": r.get("status"), "laps_done": r.get("laps_done"), "lap_metric": F.lap_metric(r, laps),
            "lap_times": r.get("lap_times"), "damage": r.get("damage"), "outs": r.get("outs"),
            "max_abs_trackPos": r.get("max_abs_trackPos")}


if __name__ == "__main__":
    main(sys.argv[1:])
