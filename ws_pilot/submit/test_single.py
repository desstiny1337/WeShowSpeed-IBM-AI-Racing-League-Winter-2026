"""Check the single-file submission against local TORCS.

  py -3.14 -m ws_pilot.submit.test_single inproc [--track corkscrew] [--laps 3] [--name unknown] [--file weshowspeed.py]
  py -3.14 -m ws_pilot.submit.test_single e2e    [--track corkscrew] [--laps 3] [--py py -3.14] [--args "-t corkscrew"]

inproc: imports the file and drives its Pilot through ws_pilot.env.runner (lockstep, same as evaluate).
e2e:    starts TORCS with a race of --laps laps and runs the file itself as a separate process (its own snakeoil client,
        --log CSV); lap times come from the CSV (lastLapTime changes), like the league would see them.
"""
import argparse
import csv
import importlib.util
import json
import shlex
import subprocess
import sys
import time
from pathlib import Path

from ws_pilot.env.evaluate import race_xml_for
from ws_pilot.env.runner import TORCS_DIR, run_episode

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "runs" / "single"


def load_module(path):
    spec = importlib.util.spec_from_file_location("submission_%d" % int(time.time() * 1000), str(path))
    mod = importlib.util.module_from_spec(spec)
    argv = sys.argv
    sys.argv = [str(path)]
    try:
        spec.loader.exec_module(mod)
    finally:
        sys.argv = argv
    return mod


class Stats:
    def __init__(self, ctrl, laps):
        self.ctrl, self.laps = ctrl, laps
        self.lap_times, self.prev_last = [], 0.0
        self.max_tp, self.outs, self.was_out, self.damage = 0.0, 0, False, 0.0

    def stop(self, s):
        last = s.get("lastLapTime", 0.0)
        if last > 0 and abs(last - self.prev_last) > 1e-6:
            self.lap_times.append(last)
        self.prev_last = last
        return len(self.lap_times) >= self.laps

    def __call__(self, s):
        tp = abs(s["trackPos"])
        self.max_tp = max(self.max_tp, tp)
        out = tp > 1.0
        if out and not self.was_out:
            self.outs += 1
        self.was_out = out
        self.damage = s.get("damage", 0.0)
        a = self.ctrl(s)
        # the snakeoil DriverAction sends 3 decimals: reproduce that quantisation
        return {"accel": round(a["accel"], 3), "brake": round(a["brake"], 3), "gear": int(a["gear"]),
                "steer": round(a["steer"], 3), "clutch": round(a["clutch"], 3)}


def inproc(track="corkscrew", laps=3, name="unknown", path=None, mod=None, quiet=False, slot=0, wrap=None):
    mod = mod or load_module(path or ROOT / "weshowspeed.py")
    pilot = mod.Pilot(name, verbose=not quiet)
    st = Stats(wrap(pilot) if wrap else pilot, laps)
    t0 = time.time()
    res = run_episode(st, port=3001 + slot, max_steps=20000 + 4000 * laps, race_xml=race_xml_for(track, laps=laps, slot=slot),
                      stop=st.stop)
    d = pilot.drv
    return {"track": track, "status": res["status"], "laps": [round(x, 3) for x in st.lap_times], "damage": st.damage,
            "outs": st.outs, "tp": round(st.max_tp, 3), "mode": pilot.mode, "fb": getattr(d, "n_fb", None),
            "wall": round(time.time() - t0, 1)}


def e2e(track="corkscrew", laps=3, py="py -3.14", args="", path=None, timeout=900):
    OUT.mkdir(parents=True, exist_ok=True)
    log = OUT / ("e2e_%s_%s.csv" % (track, time.strftime("%Y%m%d_%H%M%S")))
    xml = race_xml_for(track, laps=laps - 1)   # race_xml_for adds one lap; the race itself ends after `laps`
    proc = subprocess.Popen([str(TORCS_DIR / "wtorcs.exe"), "-t", "1000000", "-r", str(xml).replace("\\", "/")],
                            cwd=str(TORCS_DIR), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    t0 = time.time()
    try:
        time.sleep(3)
        cmd = shlex.split(py) + [str(path or ROOT / "weshowspeed.py"), "-l", str(log)] + shlex.split(args)
        r = subprocess.run(cmd, cwd=str(ROOT), capture_output=True, text=True, timeout=timeout)
        out = r.stdout
    finally:
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                proc.kill()
    laps_t, prev, dmg, tp_max, outs, was = [], None, 0.0, 0.0, 0, False
    with open(log, newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            last = float(row["lastLapTime"] or 0)
            if prev is not None and last != prev and last > 0:
                laps_t.append(round(last, 3))
            prev = last
            dmg = float(row["damage"] or 0)
            tp = abs(float(row["trackPos"] or 0))
            tp_max = max(tp_max, tp)
            if tp > 1.0 and not was:
                outs += 1
            was = tp > 1.0
    mode = [ln for ln in out.splitlines() if ln.startswith("WeShowSpeed pilot")]
    return {"track": track, "laps": laps_t, "damage": dmg, "outs": outs, "tp": round(tp_max, 3), "mode": mode,
            "rc": r.returncode, "wall": round(time.time() - t0, 1), "log": str(log), "stderr": r.stderr[-500:]}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=("inproc", "e2e"))
    ap.add_argument("--track", nargs="+", default=["corkscrew"])
    ap.add_argument("--laps", type=int, default=3)
    ap.add_argument("--name", default="unknown")
    ap.add_argument("--file", default=None)
    ap.add_argument("--py", default="py -3.14")
    ap.add_argument("--args", default="")
    ap.add_argument("--slot", type=int, default=0, help="inproc: parallel local TORCS, SCR port 3001+slot")
    a = ap.parse_args()
    res = []
    for tr in a.track:
        r = inproc(tr, a.laps, a.name, a.file, slot=a.slot) if a.what == "inproc" else e2e(tr, a.laps, a.py, a.args, a.file)
        print(json.dumps(r), flush=True)
        res.append(r)
        time.sleep(1)
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / ("%s_%s.json" % (a.what, time.strftime("%Y%m%d_%H%M%S")))).write_text(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
