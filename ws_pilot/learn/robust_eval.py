"""Ensemble evaluation of a line_opt file on perturbed episodes (C13): diagnosis and independent acceptance. Local TORCS pool.
  py -3.14 -m ws_pilot.learn.robust_eval --track wheel-1 --file ws_pilot/models/line_opt/cluster_lo_a/wheel-1.json \
      --ens-seed 9001 --m 8 --scale 1.0 --laps 2 --workers 5 --out runs/line_opt_robust/diag_wheel-1.json
--file none = base table. Output: one row per member (laps, damage, outs, max|tp|, skips) + summary (mean/worst cost)."""
import argparse
import json
import os
import time

from ws_pilot.learn import line_opt as LO
from ws_pilot.learn import perturb as PT


def run(track, params, specs, laps, workers, slot_base=1, backend=None, fit=None):
    """-> list of (spec, result, cost). spec None = nominal."""
    own = backend is None
    be = backend or LO.LocalPool(workers, slot_base)
    try:
        pb = LO.Problem(track, be, laps=laps, fit=fit, max_steps=LO.MAX_STEPS_TRACK.get(track, 30000))
        tasks = []
        for sp in specs:
            t = pb.task(params, laps=laps)
            if sp:
                t["perturb"] = sp
            tasks.append(t)
        res = be.run(tasks)
        return [(sp, r, LO.cost_of(r, laps, fit, None)) for sp, r in zip(specs, res)], pb
    finally:
        if own:
            be.close()


def summarize(rows, laps):
    ok = [r for _, r, _ in rows]
    return {"n": len(rows), "fail": sum(1 for r in ok if r.get("status") != "done" or len(r.get("lap_times") or []) < laps),
            "dmg_max": max(float(r.get("damage") or 0) for r in ok), "outs_sum": sum(int(r.get("outs") or 0) for r in ok),
            "tp_max": max(float(r.get("max_abs_trackPos") or 0) for r in ok),
            "lap1_mean": round(sum((r["lap_times"] or [0])[0] for r in ok) / len(ok), 2),
            "cost_mean": round(sum(c for _, _, c in rows) / len(rows), 3), "cost_worst": round(max(c for _, _, c in rows), 3)}


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--track", required=True)
    ap.add_argument("--file", default="none")
    ap.add_argument("--ens-seed", type=int, default=9001)
    ap.add_argument("--m", type=int, default=8)
    ap.add_argument("--scale", type=float, default=1.0)
    ap.add_argument("--laps", type=int, default=2)
    ap.add_argument("--workers", type=int, default=5)
    ap.add_argument("--slot-base", type=int, default=1)
    ap.add_argument("--no-nominal", action="store_true")
    ap.add_argument("--out", default=None)
    a = ap.parse_args(argv)
    params = None if a.file == "none" else LO.load(a.track, a.file)
    specs = ([] if a.no_nominal else [None]) + PT.ensemble(a.ens_seed, a.m, a.scale)
    t0 = time.time()
    rows, pb = run(a.track, params, specs, a.laps, a.workers, a.slot_base)
    for sp, r, c in rows:
        print("%-9s laps=%s dmg=%s outs=%s tp=%.3f skips=%s cost=%.2f%s" % (
            "nominal" if sp is None else "s%d" % sp["seed"], [round(x, 2) for x in r.get("lap_times", [])], r.get("damage"), r.get("outs"),
            r.get("max_abs_trackPos") or 0, r.get("skips"), c, "" if r.get("status") == "done" else " " + str(r.get("status"))), flush=True)
    s = summarize(rows, a.laps)
    print("SUMMARY", json.dumps(s), "wall %.0fs" % (time.time() - t0), flush=True)
    if a.out:
        os.makedirs(os.path.dirname(a.out) or ".", exist_ok=True)
        with open(a.out, "w") as f:
            json.dump({"args": vars(a), "summary": s, "rows": [{"spec": sp, "res": {k: v for k, v in r.items() if k != "trace"}, "cost": c}
                                                                for sp, r, c in rows]}, f, indent=1)


if __name__ == "__main__":
    main()
