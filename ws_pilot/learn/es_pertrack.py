"""Per-track ES of the MapDriver parameters (C09).  Python 3.9.
python -m ws_pilot.learn.es_pertrack --config ws_pilot/learn/configs/es_pertrack.json --tracks corkscrew aalborg [--backend mock|local|cluster]

One independent ES per track, starting from the general vector (es_map_best.json), small sigma, few generations. Several tracks run
concurrently (threads over one cluster exchange -> the 10 worker slots stay busy). Per track: ES (elite re-check inside es.optimize),
then a final validation of the best vector against the start vector: nominal repeats (determinism), common parameter-jitter variants;
accepted only if it is better in the nominal AND in the worst case with no more damage / outs. Accepted ->
models/es_map_per_track/<track>.json (resolved by ws_pilot.learn.track_params); rejected -> .../rejected/<track>.json and the
general vector stays in force. Resumes from run_dir/<track>/ckpt.json (+ validation.json)."""
import argparse
import json
import os
import subprocess
import sys
import threading
import time
import traceback
import zlib
from concurrent.futures import ThreadPoolExecutor

import numpy as np

from ws_pilot.learn import fitness as F
from ws_pilot.learn import map_space as MS
from ws_pilot.learn import track_params as TP
from ws_pilot.learn.backends import ClusterBackend, Evaluator, LocalBackend, MockBackend
from ws_pilot.learn.es import ES, optimize

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DEFAULTS = {
    "tag": "es_pertrack", "seed": 11, "backend": "mock", "driver": "map", "tracks": [], "laps": 3, "pairs": 8, "generations": 12,
    "elite_every": 4, "sigma": 0.03, "sigma_max": 0.08, "lr": 0.02, "jitter": 0.01, "tune": "auto",
    "start": "ws_pilot/models/es_map_best.json",   # general vector: expert base params + theta0 (+ fallback)
    "fit": {}, "penalty": {}, "max_steps": 30000, "max_steps_track": {"spring": 75000}, "parallel": 5,
    "validation": {"variants": [20001, 20002, 20003], "repeats": 1, "min_gain": 0.003, "max_extra_damage": 5.0, "det_tol_s": 0.05},
    "run_dir": None, "models_dir": None, "exchange": None, "stall_s": 1200, "deadline": None,
}
_lock = threading.Lock()


def git_commit():
    try:
        return subprocess.check_output(["git", "rev-parse", "--short", "HEAD"], cwd=ROOT).decode().strip()
    except Exception:
        return None


def _jdump(path, obj):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path + ".tmp", "w") as f:
        json.dump(obj, f, indent=1)
    os.replace(path + ".tmp", path)


def _brief(r, laps, cost):
    st = F.lap_stats(r, laps)
    return {"status": r.get("status"), "laps_done": r.get("laps_done"), "lap_times": r.get("lap_times"),
            "damage": r.get("damage"), "outs": r.get("outs"), "max_abs_trackPos": r.get("max_abs_trackPos"),
            "spread": None if st is None else round(st["spread"], 3), "cost": round(float(cost), 5)}


def validate(ev, track, best, theta0, vcfg):
    """best vs start (theta0) on: nominal x(1+repeats), then every jitter variant. -> dict with decision."""
    laps = ev.laps
    runs = {"nominal": [], "variants": {}}
    thetas = [best, theta0]
    for _ in range(1 + int(vcfg["repeats"])):
        row = ev.episodes(thetas, None)
        runs["nominal"].append([(r[track], ev.per_track(r)[track]) for r in row])
    for v in vcfg["variants"]:
        row = ev.episodes(thetas, v)
        runs["variants"][v] = [(r[track], ev.per_track(r)[track]) for r in row]

    def col(i):
        return [x[i] for x in runs["nominal"]] + [x[i] for x in runs["variants"].values()]
    cb, cs = [c for _, c in col(0)], [c for _, c in col(1)]                   # costs of best / start over all runs
    nb, ns = [x[0][1] for x in runs["nominal"]], [x[1][1] for x in runs["nominal"]]
    dev = 0.0                                                                  # determinism: repeated nominal lap times
    for i in (0, 1):
        a, b = runs["nominal"][0][i][0].get("lap_times") or [], runs["nominal"][-1][i][0].get("lap_times") or []
        dev = max([dev] + [abs(x - y) for x, y in zip(a, b)] + [0.0 if len(a) == len(b) else 99.0])
    rep_cost = max(abs(nb[0] - nb[-1]), abs(ns[0] - ns[-1]))
    gain_req = max(vcfg["min_gain"], 2.0 * rep_cost)
    rb, rs = [r for r, _ in col(0)], [r for r, _ in col(1)]
    ok_done = all(r.get("status") == "done" and (r.get("laps_done") or 0) >= laps for r in rb)
    dmg_ok = max(float(r.get("damage") or 0) for r in rb) <= max(float(r.get("damage") or 0) for r in rs) + vcfg["max_extra_damage"]
    outs_ok = max(float(r.get("outs") or 0) for r in rb) <= max(float(r.get("outs") or 0) for r in rs)
    nom_gain, worst_gain = float(np.mean(ns) - np.mean(nb)), float(max(cs) - max(cb))
    acc = bool(ok_done and dmg_ok and outs_ok and nom_gain >= gain_req and worst_gain >= 0.0)
    return {"accepted": acc, "nominal_gain": round(nom_gain, 5), "worst_gain": round(worst_gain, 5), "gain_required": round(gain_req, 5),
            "finished_all": ok_done, "damage_ok": dmg_ok, "outs_ok": outs_ok, "det_dev_s": round(dev, 4),
            "det_ok": dev <= vcfg["det_tol_s"], "cost_best": [round(c, 5) for c in cb], "cost_start": [round(c, 5) for c in cs],
            "best_nominal": _brief(runs["nominal"][0][0][0], laps, nb[0]), "start_nominal": _brief(runs["nominal"][0][1][0], laps, ns[0]),
            "n_runs": 2 * (len(runs["nominal"]) + len(runs["variants"]))}


def run_track(track, cfg, backend, names, base, start_ov, run_dir, models_dir, log=print):
    d = os.path.join(run_dir, track)
    os.makedirs(d, exist_ok=True)
    pen = dict(F.PERTRACK_PENALTY, **cfg["penalty"])
    fit = dict(F.PERTRACK_FIT, **cfg["fit"])
    ms = cfg["max_steps_track"].get(track, cfg["max_steps"])
    ev = Evaluator(backend, names, {track: 1.0}, cfg["laps"], {}, pen, cfg["jitter"], ms, os.path.join(d, "evals.jsonl"),
                   "map", base, fit=fit)
    tp = os.path.join(d, "t_ref.json")
    if os.path.exists(tp):
        with open(tp) as f:
            ev.t_ref.update(json.load(f))
    theta0 = MS.default_theta(names, start_ov)
    ev.calibrate(theta0)
    _jdump(tp, ev.t_ref)
    seed = cfg["seed"] + zlib.crc32(track.encode()) % 1000
    es = ES(theta0, cfg["pairs"], cfg["sigma"], cfg["lr"], seed, sigma_max=cfg["sigma_max"])
    gf = open(os.path.join(d, "gens.jsonl"), "a")

    def glog(rec):
        gf.write(json.dumps(rec) + "\n")
        gf.flush()
        log("[%s] %s" % (track, json.dumps(rec)))
    ck = optimize(es, ev, cfg["generations"], os.path.join(d, "ckpt.json"), theta0=theta0, elite_every=cfg["elite_every"],
                  deadline=cfg["deadline"], log_fn=glog)
    gf.close()
    best = np.array(ck["best_theta"])
    vp = os.path.join(d, "validation.json")
    if os.path.exists(vp):
        with open(vp) as f:
            val = json.load(f)
    else:
        val = validate(ev, track, best, theta0, cfg["validation"])
        _jdump(vp, val)
    out = {"track": track, "tag": cfg["tag"], "git": git_commit(), "seed": seed, "driver": "map", "names": names,
           "theta": ck["best_theta"], "theta_start": theta0.tolist(), "overrides": base,
           "map_overrides": MS.theta_to_overrides(best, names), "score": ck["best_score"], "base_score": ck["base_score"],
           "best_gen": ck["best_gen"], "generations_done": es.gen, "laps": cfg["laps"], "t_ref": ev.t_ref, "fit": fit,
           "penalty": pen, "validation": val, "accepted": val["accepted"], "start": cfg["start"],
           "time": time.strftime("%Y-%m-%d %H:%M:%S")}
    _jdump(os.path.join(models_dir, "rejected", track + ".json") if not val["accepted"] else TP.track_file(track, models_dir), out)
    if val["accepted"]:                                    # a stale rejected record must not outlive a newer acceptance
        rp = os.path.join(models_dir, "rejected", track + ".json")
        if os.path.exists(rp):
            os.remove(rp)
    elif os.path.exists(TP.track_file(track, models_dir)):
        os.remove(TP.track_file(track, models_dir))        # newer verdict: fall back to the general vector
    rec = {"accepted": val["accepted"], "score": ck["best_score"], "base_score": ck["base_score"], "nominal_gain": val["nominal_gain"],
           "worst_gain": val["worst_gain"], "det_ok": val["det_ok"], "generations_done": es.gen,
           "lap_times_best": val["best_nominal"]["lap_times"], "lap_times_start": val["start_nominal"]["lap_times"],
           "damage_best": val["best_nominal"]["damage"], "damage_start": val["start_nominal"]["damage"]}
    with _lock:
        sp = os.path.join(models_dir, "_summary.json")
        sm = {}
        if os.path.exists(sp):
            with open(sp) as f:
                sm = json.load(f)
        sm[track] = rec
        _jdump(sp, sm)
    log("[%s] done accepted=%s gain=%.4f worst_gain=%.4f" % (track, rec["accepted"], rec["nominal_gain"], rec["worst_gain"]))
    return rec


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", required=True)
    ap.add_argument("--tracks", nargs="*")
    ap.add_argument("--backend")
    ap.add_argument("--run-dir")
    ap.add_argument("--exchange")
    ap.add_argument("--models-dir")
    ap.add_argument("--deadline", type=float, help="epoch seconds; each track stops after the generation that still fits")
    ap.add_argument("--generations", type=int)
    ap.add_argument("--parallel", type=int)
    ap.add_argument("--laps", type=int)
    ap.add_argument("--pairs", type=int, help="antithetic pairs (population = 2*pairs candidates per generation)")
    a = ap.parse_args(argv)
    cfg = dict(DEFAULTS)
    with open(a.config) as f:
        cfg.update(json.load(f))
    for k, v in (("tracks", a.tracks), ("backend", a.backend), ("run_dir", a.run_dir), ("exchange", a.exchange),
                 ("models_dir", a.models_dir), ("deadline", a.deadline), ("generations", a.generations), ("parallel", a.parallel), ("pairs", a.pairs), ("laps", a.laps)):
        if v:
            cfg[k] = v
    if cfg["laps"] < F.PERTRACK_FIT["min_laps"]:
        raise SystemExit("per-track mode needs laps >= %d" % F.PERTRACK_FIT["min_laps"])
    if not cfg["tracks"]:
        raise SystemExit("no tracks")
    run_dir = cfg["run_dir"] or os.path.join(ROOT, "runs", "es", cfg["tag"])
    models_dir = cfg["models_dir"] or TP.PER_TRACK_DIR
    os.makedirs(run_dir, exist_ok=True)
    sp = cfg["start"] if os.path.isabs(cfg["start"]) else os.path.join(ROOT, cfg["start"])
    with open(sp) as f:
        sj = json.load(f)
    base, start_ov = sj.get("overrides", {}), sj.get("map_overrides") or {}
    names = MS.tunable_names(cfg["tune"])
    if cfg["backend"] == "mock":
        backend = MockBackend()
    elif cfg["backend"] == "local":
        backend, cfg["parallel"] = LocalBackend(), 1          # one TORCS at a time
    elif cfg["backend"] == "cluster":
        backend = ClusterBackend(cfg["exchange"] or os.path.join(run_dir, "exchange"), stall_s=cfg["stall_s"])
        backend.reset()
    else:
        raise SystemExit("unknown backend")
    _jdump(os.path.join(run_dir, "config_used.json"), dict(cfg, names=names, git=git_commit()))
    errs, results = [], {}

    def job(tr):
        try:
            results[tr] = run_track(tr, cfg, backend, names, base, start_ov, run_dir, models_dir,
                                    log=lambda m: print(m, flush=True))
        except Exception:
            errs.append((tr, traceback.format_exc()))
            print("[%s] FAILED\n%s" % (tr, errs[-1][1]), flush=True)
    with ThreadPoolExecutor(max_workers=max(1, int(cfg["parallel"]))) as ex:
        list(ex.map(job, cfg["tracks"]))
    acc = [t for t, r in results.items() if r["accepted"]]
    print("per-track done: accepted %d/%d %s; failed %s" % (len(acc), len(cfg["tracks"]), acc, [t for t, _ in errs]), flush=True)
    if errs:
        sys.exit(2)
    return results


if __name__ == "__main__":
    main(sys.argv[1:])
