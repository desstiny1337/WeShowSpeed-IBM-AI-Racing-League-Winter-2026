"""Final acceptance of a line_opt file across environments (C13). Python 3.9+, numpy.
Laptop side (needs local TORCS):
  py -3.14 -m ws_pilot.learn.cross_check run --track wheel-1 --file <params.json> --out runs/line_opt_robust/xc_wheel-1.json [--repeats 2]
     = (a) the standard command `evaluate --driver map --per-track --line-opt FILE --laps 3` `repeats` times (determinism),
       (b) base table (no line-opt) once, (c) INDEPENDENT ensemble (seed 424242, scale 1.5, m members, other than the training one), 3 laps.
Cluster side: run the same standard check there (hpc/sbatch/ws-all.sbatch: DRIVER=map PER_TRACK=1 LINE_OPT=1 LAPS=3 TRACKS=<track>, with the
  params file placed as models/line_opt/<track>.json on the cluster) and pass its stdout via --cluster-log.
  py -3.14 -m ws_pilot.learn.cross_check verdict --out runs/line_opt_robust/xc_wheel-1.json [--cluster-log cl.txt] [--install]
Acceptance (all required): on every laptop run and on every cluster run damage <= 1, outs = 0, max|tp| <= 0.92, 3 laps finished;
  every independent-ensemble member too (same limits); laptop repeats identical (<= 0.02 s); |laptop - cluster| < 0.3 s per lap.
  Without cluster data the verdict is 'laptop_ok, cluster pending'; --install copies the file to ws_pilot/models/line_opt/<track>.json only
  if the laptop part passes (and the cluster part, if given, too)."""
import argparse
import json
import os
import re
import shutil
import subprocess
import sys

LIM = {"damage": 1.0, "outs": 0, "tp": 0.92, "diff_s": 0.3, "repeat_s": 0.02}
LINE = re.compile(r"^(?P<track>\S+)\s+(?P<status>\S+)\s+laps=(?P<n>\d+)\s+times=\[(?P<times>[^\]]*)\]\s+dmg=(?P<dmg>[\d.]+)\s+outs=(?P<outs>\d+)\s+"
                  r"max\|tp\|=(?P<tp>[\d.]+)")


def parse_log(text, track=None):
    """Lines of ws_pilot.env.evaluate / ws_expert output -> list of dicts (laps, damage, outs, tp)."""
    out = []
    for ln in text.splitlines():
        m = LINE.match(ln.strip())
        if not m or (track and m.group("track") != track):
            continue
        out.append({"status": m.group("status"), "laps": [float(x) for x in m.group("times").split(",") if x.strip()],
                    "damage": float(m.group("dmg")), "outs": int(m.group("outs")), "tp": float(m.group("tp"))})
    return out


def ok_run(r, laps=3):
    """-> list of violations of one run (empty = ok)."""
    v = []
    if r.get("status") not in ("done", "ok") or len(r["laps"]) < laps:
        v.append("unfinished")
    if r["damage"] > LIM["damage"]:
        v.append("damage %.0f" % r["damage"])
    if r["outs"] > LIM["outs"]:
        v.append("outs %d" % r["outs"])
    if r["tp"] > LIM["tp"]:
        v.append("tp %.3f" % r["tp"])
    return v


def decide(xc, cluster=None):
    """xc = laptop file content; cluster = list of runs (parse_log) or None. -> verdict dict."""
    why = []
    runs = xc["laptop"]
    for i, r in enumerate(runs):
        why += ["laptop run %d: %s" % (i, x) for x in ok_run(r)]
    rep = 0.0
    for a, b in zip(runs[0]["laps"], runs[-1]["laps"]):
        rep = max(rep, abs(a - b))
    if len(runs) > 1 and (rep > LIM["repeat_s"] or len(runs[0]["laps"]) != len(runs[-1]["laps"])):
        why.append("laptop repeats differ by %.3f s" % rep)
    for j, r in enumerate(xc.get("ensemble") or []):
        why += ["ensemble member %d: %s" % (j, x) for x in ok_run(r)]
    laptop_ok = not why
    ws_ok, diff = None, None
    if cluster:
        cw = []
        for i, r in enumerate(cluster):
            cw += ["cluster run %d: %s" % (i, x) for x in ok_run(r)]
        diff = max([abs(a - b) for a, b in zip(runs[0]["laps"], cluster[0]["laps"])] + [0.0])
        if diff >= LIM["diff_s"]:
            cw.append("laptop-cluster difference %.2f s" % diff)
        ws_ok = not cw
        why += cw
    return {"laptop_ok": laptop_ok, "cluster_ok": ws_ok, "diff_s": diff, "repeat_dev_s": round(rep, 4), "why": why,
            "accepted": bool(laptop_ok and ws_ok is not False), "cluster_pending": cluster is None}


def _cli_run(track, file, laps):
    cmd = [sys.executable, "-m", "ws_pilot.env.evaluate", "--tracks", track, "--laps", str(laps), "--driver", "map", "--per-track",
           "--line-opt", file, "--tag", "xc"]
    p = subprocess.run(cmd, capture_output=True, text=True)
    rs = parse_log(p.stdout, track)
    warn = [ln for ln in (p.stdout + p.stderr).splitlines() if "WARNING" in ln]
    return (rs[0] if rs else {"status": "infra_fail", "laps": [], "damage": 0, "outs": 0, "tp": 0}), warn


def cmd_run(a):
    from ws_pilot.learn import line_opt as LO
    from ws_pilot.learn import perturb as PT
    from ws_pilot.learn import robust_eval as RE
    params = LO.load(a.track, a.file)
    assert params is not None, "no params file"
    out = {"track": a.track, "file": a.file, "laps": a.laps, "laptop": [], "warnings": [], "base": None, "ensemble": []}
    for _ in range(a.repeats):
        r, w = _cli_run(a.track, a.file, a.laps)
        out["laptop"].append(r)
        out["warnings"] += w
        print("laptop", json.dumps(r), flush=True)
    specs = PT.ensemble(a.ens_seed, a.m, a.scale)
    rows, _pb = RE.run(a.track, params, specs, a.laps, a.workers, a.slot_base)
    for sp, r, c in rows:
        out["ensemble"].append({"status": r.get("status"), "laps": [round(x, 2) for x in r.get("lap_times", [])], "damage": float(r.get("damage") or 0),
                                "outs": int(r.get("outs") or 0), "tp": float(r.get("max_abs_trackPos") or 0), "seed": sp["seed"]})
    rows0, _ = RE.run(a.track, None, [None] + specs[:2], a.laps, a.workers, a.slot_base)
    out["base"] = [{"laps": [round(x, 2) for x in r.get("lap_times", [])], "damage": float(r.get("damage") or 0), "outs": int(r.get("outs") or 0),
                    "tp": float(r.get("max_abs_trackPos") or 0)} for _, r, _ in rows0]
    out["ens_args"] = {"seed": a.ens_seed, "m": a.m, "scale": a.scale}
    os.makedirs(os.path.dirname(a.out) or ".", exist_ok=True)
    with open(a.out, "w") as f:
        json.dump(out, f, indent=1)
    print("saved", a.out, flush=True)
    return out


def cmd_verdict(a):
    with open(a.out) as f:
        xc = json.load(f)
    cl = None
    if a.cluster_log:
        with open(a.cluster_log, encoding="utf-8", errors="ignore") as f:
            cl = parse_log(f.read(), xc["track"]) or None
    v = decide(xc, cl)
    print(json.dumps(v, indent=1))
    if xc["laptop"]:
        print("laptop laps %s | ensemble worst lap1 %.2f, tp max %.3f | base laps %s" % (
            xc["laptop"][0]["laps"], max([r["laps"][0] for r in xc["ensemble"] if r["laps"]] + [0.0]),
            max([r["tp"] for r in xc["ensemble"]] + [0.0]), (xc.get("base") or [{}])[0].get("laps")))
    if a.install and v["accepted"]:
        from ws_pilot.learn import line_opt as LO
        dst = LO.path_for(xc["track"])
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        shutil.copyfile(xc["file"], dst)
        print("installed ->", dst)
    elif a.install:
        print("NOT installed:", v["why"][:3])
    xc["verdict"] = v
    with open(a.out, "w") as f:
        json.dump(xc, f, indent=1)
    return v


def main(argv=None):
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("--track", required=True)
    r.add_argument("--file", required=True)
    r.add_argument("--out", required=True)
    r.add_argument("--laps", type=int, default=3)
    r.add_argument("--repeats", type=int, default=2)
    r.add_argument("--m", type=int, default=8)
    r.add_argument("--scale", type=float, default=1.5)
    r.add_argument("--ens-seed", type=int, default=424242)
    r.add_argument("--workers", type=int, default=5)
    r.add_argument("--slot-base", type=int, default=1)
    v = sub.add_parser("verdict")
    v.add_argument("--out", required=True)
    v.add_argument("--cluster-log", default=None)
    v.add_argument("--install", action="store_true")
    a = ap.parse_args(argv)
    if a.cmd == "run":
        cmd_run(a)
    else:
        cmd_verdict(a)


if __name__ == "__main__":
    main()
