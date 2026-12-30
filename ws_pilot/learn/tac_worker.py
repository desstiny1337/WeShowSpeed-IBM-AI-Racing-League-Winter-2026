"""C22: persistent race worker for the traffic-tactics search. Reads one job per stdin line, prints one result line.

job    : {"id": .., "params": {name: value}, "bots": [[module, idx], ..], "pos": grid slot of our car, "laps": 3}
result : "RES {json}" with lap_times, damage, outs, race_pos, status

Linux (cluster): one container with its own network namespace per worker, so SCR port 3001 is free in each; the
worker keeps one Xvfb and starts a fresh `torcs -r` per race.  Windows: the local TORCS copy, port 3001 + slot.
usage: python3 tac_worker.py --file weshowspeed.py --work DIR [--slot N]
"""
import argparse
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from ws_pilot.env.scr_client import SCRClient          # noqa: E402

TEMPLATE = ROOT / "runs" / "env" / "race_corkscrew.xml"
MAP_KEYS = ("off_k", "off_d", "dev_max", "fb_m", "ang_max")
OFFICIAL_SCR = "/usr/local/torcs/share/games/torcs/drivers/scr_server/scr_server.xml"


def race_xml(bots, pos, laps, slot):
    """bots in grid order, our car (scr_server idx `slot`) inserted at grid position pos."""
    order = [(m, int(i)) for m, i in bots]
    order.insert(max(0, min(int(pos), len(order))), ("scr_server", slot))
    drv = "\n".join('    <section name="%d">\n      <attnum name="idx" val="%d"/>\n      <attstr name="module" val="%s"/>\n'
                    '    </section>' % (k, i, m) for k, (m, i) in enumerate(order, 1))
    start = "\n".join('    <section name="%d">\n      <attstr name="module" val="%s"/>\n      <attnum name="idx" val="%d"/>\n'
                      '    </section>' % (k, m, i) for k, (m, i) in enumerate(order, 1))
    t = TEMPLATE.read_text(encoding="utf-8")
    t = re.sub(r'(<attnum name="laps" val=")[^"]*(")', r"\g<1>%d\2" % (laps + 1), t, count=1)
    t = re.sub(r'(<attstr name="display mode" val=")[^"]*(")', r"\g<1>results only\2", t, count=1)
    t = re.sub(r'(<attnum name="maximum number" val=")\d+(")(?=/>\s*<attstr name="focused)', r"\g<1>%d\2" % len(order), t)
    t = re.sub(r'(<section name="Drivers">.*?<attnum name="focused idx" val="\d+"/>\n).*?(\n  </section>)',
               lambda m: m.group(1) + drv + m.group(2), t, flags=re.S)
    t, n = re.subn(r'(<section name="Drivers Start List">\n).*?(\n  </section>)',
                   lambda m: m.group(1) + start + m.group(2), t, flags=re.S)
    if n != 1:
        raise RuntimeError("race template has no Drivers Start List")
    return t


class Sim:
    def __init__(self, work, slot):
        self.win = os.name == "nt"
        self.slot = slot if self.win else 0
        self.work = Path(work)
        self.work.mkdir(parents=True, exist_ok=True)
        self.xvfb = None
        if self.win:
            from ws_pilot.env.runner import TORCS_DIR
            self.torcs_dir = TORCS_DIR
        else:
            os.environ["HOME"] = str(self.work)
            race = self.work / ".torcs" / "config" / "raceman"
            race.mkdir(parents=True, exist_ok=True)
            if os.path.isfile(OFFICIAL_SCR):      # all SCR idx -> car1-ow1 (as es_episode.sh)
                d = self.work / ".torcs" / "drivers" / "scr_server"
                d.mkdir(parents=True, exist_ok=True)
                txt = Path(OFFICIAL_SCR).read_text(errors="ignore").replace("car1-trb1", "car1-ow1")
                (d / "scr_server.xml").write_text(txt)
            disp = 200 + slot
            self.xvfb = subprocess.Popen(["Xvfb", ":%d" % disp, "-screen", "0", "640x480x24", "-nolisten", "tcp"],
                                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            os.environ["DISPLAY"] = ":%d" % disp
            time.sleep(2)

    def start(self, xml):
        if self.win:
            p = ROOT / "runs" / "env" / ("race_tac_s%d.xml" % self.slot)
            p.write_text(xml, encoding="utf-8")
            return subprocess.Popen([str(self.torcs_dir / "wtorcs.exe"), "-t", "1000000", "-r", str(p).replace("\\", "/")],
                                    cwd=str(self.torcs_dir), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        p = self.work / ".torcs" / "config" / "raceman" / "practice.xml"
        p.write_text(xml, encoding="utf-8")
        return subprocess.Popen(["torcs", "-t", "1000000", "-r", str(p)], stdin=subprocess.DEVNULL,
                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)

    def stop(self, proc):
        if proc.poll() is None:
            if self.win:
                proc.terminate()
            else:
                os.killpg(proc.pid, signal.SIGKILL)
            try:
                proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                proc.kill()


def load_pilot(path):
    import importlib.util
    spec = importlib.util.spec_from_file_location("submission", str(path))
    mod = importlib.util.module_from_spec(spec)
    argv, sys.argv = sys.argv, [str(path)]
    try:
        spec.loader.exec_module(mod)
    finally:
        sys.argv = argv
    return mod


def race(sim, mod, job):
    params = job.get("params") or {}
    if not hasattr(mod, "_base"):     # the file's own values: a job overrides them, an empty job races the file as it is
        mod._base = dict(mod.TAC_TUNED), dict(mod.MAP_TRAFFIC)
    mod.TAC_TUNED = dict(mod._base[0], **dict((k, v) for k, v in params.items() if k not in MAP_KEYS))
    mod.MAP_TRAFFIC = dict(mod._base[1], **dict((k, params[k]) for k in MAP_KEYS if k in params))
    laps = int(job.get("laps", 3))
    res = {"id": job["id"], "status": "infra_fail", "lap_times": [], "damage": 0.0, "outs": 0, "race_pos": 9, "follow": 0.0}
    proc = sim.start(race_xml(job["bots"], job["pos"], laps, sim.slot))
    c = SCRClient(port=3001 + sim.slot)
    try:
        if sim.win:
            time.sleep(3)
        if not c.connect(tries=90):
            return res
        pilot = mod.Pilot("unknown", verbose=False)
        prev_last, was_out, steps, waits = 0.0, False, 0, 0
        while steps < 14000 + 6000 * laps:
            s = c.recv()
            if s is None:
                if steps == 0 and waits < 60:    # the cars after ours on the grid are still loading
                    waits += 1
                    continue
                res["status"] = "infra_fail"
                return res
            if "_shutdown" in s or "_restart" in s:
                res["status"] = "server_end"
                break
            steps += 1
            last = s.get("lastLapTime", 0.0)
            if last > 0 and abs(last - prev_last) > 1e-6:
                res["lap_times"].append(round(last, 3))
            prev_last = last
            res["damage"] = s.get("damage", 0.0)
            res["race_pos"] = int(s.get("racePos", 9))
            out = abs(s["trackPos"]) > 1.0
            if out and not was_out:
                res["outs"] += 1
            was_out = out
            if min((s.get("opponents") or [200.0] * 36)[16:20]) < 15.0:   # s stuck right behind a car
                res["follow"] = round(res["follow"] + 0.02, 2)
            if len(res["lap_times"]) >= laps:
                res["status"] = "done"
                break
            a = pilot(s)
            # the snakeoil DriverAction sends 3 decimals: reproduce that quantisation
            c.send(accel=round(a["accel"], 3), brake=round(a["brake"], 3), gear=int(a["gear"]),
                   steer=round(a["steer"], 3), clutch=round(a["clutch"], 3))
        else:
            res["status"] = "unfinished"
        c.send(meta=1)
    finally:
        c.close()
        sim.stop(proc)
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--file", default=str(ROOT / "weshowspeed.py"))
    ap.add_argument("--work", required=True)
    ap.add_argument("--slot", type=int, default=0)
    a = ap.parse_args()
    out = sys.stdout
    sys.stdout = sys.stderr             # anything the pilot prints must not corrupt the result stream
    sim = Sim(a.work, a.slot)
    mod = load_pilot(a.file)
    out.write("READY\n")
    out.flush()
    try:
        for line in sys.stdin:
            job = json.loads(line)
            res = None
            for _attempt in range(3):
                try:
                    res = race(sim, mod, job)
                except Exception as e:           # a crash of the pilot with these parameters is a failed race
                    res = {"id": job["id"], "status": "crash", "error": repr(e)[:300], "lap_times": [], "damage": 0.0,
                           "outs": 0, "race_pos": 9}
                if res["status"] != "infra_fail":
                    break
            out.write("RES " + json.dumps(res) + "\n")
            out.flush()
    finally:
        if sim.xvfb is not None:
            sim.xvfb.kill()
        elif sim.win:
            shutil.rmtree(a.work, ignore_errors=True)


if __name__ == "__main__":
    main()
