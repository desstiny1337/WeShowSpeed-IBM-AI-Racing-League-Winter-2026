"""Manual local end-to-end check of the cluster client (Windows, TORCS, numpy):
  py -3.14 -m ws_pilot.learn.test_map_local [--track corkscrew] [--runs 2] [--theta default|jitter]
Per run: task.json (driver map, expert base params, map overrides from a theta) -> es_client.py --build-only -> wtorcs -> es_client.py
--line-file -> result json. Prints metrics; with runs>=2 checks that the same theta gives bit-identical lap times."""
import argparse
import json
import os
import subprocess
import sys
import tempfile
import time

import numpy as np

from ws_pilot.env.evaluate import race_xml_for
from ws_pilot.env.runner import TORCS_DIR
from ws_pilot.learn import map_space as MS

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
CLIENT = os.path.join(ROOT, "hpc", "scripts", "es_client.py")


def one_run(track, laps, task, tmp, tag):
    tj, line, out = [os.path.join(tmp, "%s_%s" % (tag, n)) for n in ("task.json", "line.json", "out.json")]
    with open(tj, "w") as f:
        json.dump(task, f)
    env = dict(os.environ, PYTHONPATH=ROOT)
    t0 = time.time()
    subprocess.check_call([sys.executable, CLIENT, "--build-only", "--track", track, "--task", tj, "--line-out", line], env=env)
    build_s = time.time() - t0
    xml = race_xml_for(track, laps=laps)
    proc = subprocess.Popen([str(TORCS_DIR / "wtorcs.exe"), "-t", "1000000", "-r", str(xml).replace("\\", "/")],
                            cwd=str(TORCS_DIR), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        time.sleep(3)
        subprocess.call([sys.executable, CLIENT, "--port", "3001", "--track", track, "--laps", str(laps), "--max-steps", "30000",
                         "--out", out, "--task", tj, "--line-file", line], env=env)
    finally:
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                proc.kill()
    with open(out) as f:
        r = json.load(f)
    r["build_wall"] = round(build_s, 1)
    return r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--track", default="corkscrew")
    ap.add_argument("--laps", type=int, default=2)
    ap.add_argument("--runs", type=int, default=2)
    ap.add_argument("--theta", default="default")
    a = ap.parse_args()
    with open(os.path.join(ROOT, "ws_pilot", "models", "es_full2_best.json")) as f:
        base = json.load(f)["overrides"]
    names = MS.tunable_names(None)
    th = MS.default_theta(names)
    if a.theta == "jitter":
        th = np.clip(th + 0.05 * np.random.RandomState(3).randn(len(th)), 0, 1)
    task = {"track": a.track, "laps": a.laps, "overrides": base, "driver": "map",
            "map_overrides": MS.theta_to_overrides(th, names), "max_steps": 30000}
    res = []
    with tempfile.TemporaryDirectory() as tmp:
        for i in range(a.runs):
            r = one_run(a.track, a.laps, task, tmp, "r%d" % i)
            res.append(r)
            print("run %d: %s status=%s laps=%s dmg=%s outs=%s max|tp|=%s fb=%s build=%.1fs wall=%.0fs" % (
                i, a.track, r["status"], r["lap_times"], r["damage"], r["outs"], r["max_abs_trackPos"], r.get("fallbacks"),
                r.get("build_s", 0), r["wall_s"]), flush=True)
    if len(res) > 1:
        same = all(r["lap_times"] == res[0]["lap_times"] and r["damage"] == res[0]["damage"] for r in res[1:])
        print("DETERMINISTIC:", same)
    return res


if __name__ == "__main__":
    main()
