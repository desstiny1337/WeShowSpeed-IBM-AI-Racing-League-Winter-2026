"""Таблица масштабирования: python3 summarize_scale.py ~/ws_pilot/runs/ws-scale-<arrayjobid>  (Python 3.9, stdlib).
episodes/min считается по max(wall_s) воркеров (эпизоды стартуют одновременно); для "16" суммируются задачи t2 и t4."""
import glob
import json
import os
import sys

root = sys.argv[1]
rows = {}
for d in sorted(glob.glob(os.path.join(root, "n*_t*"))):
    ws = [json.load(open(p)) for p in sorted(glob.glob(d + "/w*.json"))]
    if not ws:
        rows[d] = None
        continue
    walls = [w["wall_s"] for w in ws]
    sps = [w["steps_per_s"] for w in ws]
    ok = sum(1 for w in ws if w["status"] == "done")
    mem_used = 0
    try:
        v = [list(map(int, l.split())) for l in open(d + "/mem.txt") if len(l.split()) == 4]
        mem_used = (v[0][3] - min(x[3] for x in v)) // 1024  # МБ: падение MemAvailable за время задания
    except Exception:
        pass
    rows[d] = dict(n=len(ws), ok=ok, wall_max=max(walls), wall_mean=sum(walls) / len(walls),
                   sps_mean=sum(sps) / len(sps), sps_total=sum(sps), mem=mem_used)
print("%-14s %3s %3s %8s %8s %10s %10s %9s %10s" % ("job", "N", "ok", "wall_max", "wall_avg", "steps/s/w", "steps/s", "RAM_MB", "episodes/min"))
for d, r in rows.items():
    if r:
        print("%-14s %3d %3d %8.1f %8.1f %10.1f %10.1f %9d %10.2f" % (
            os.path.basename(d), r["n"], r["ok"], r["wall_max"], r["wall_mean"], r["sps_mean"], r["sps_total"], r["mem"],
            r["n"] * 60.0 / r["wall_max"]))
a = [r for d, r in rows.items() if r and d.endswith("_t2")]
b = [r for d, r in rows.items() if r and d.endswith("_t4")]
if a and b:
    n = a[0]["n"] + b[0]["n"]
    wm = max(a[0]["wall_max"], b[0]["wall_max"])
    print("16 (t2+t4, 2 узла): N=%d wall_max=%.1f episodes/min=%.2f steps/s=%.1f" % (n, wm, n * 60.0 / wm, a[0]["sps_total"] + b[0]["sps_total"]))
