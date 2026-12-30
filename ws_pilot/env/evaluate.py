"""Run the expert for N laps on one or more tracks; print a short table and save JSON (+ optional CSV log).

python -m ws_pilot.env.evaluate --tracks corkscrew aalborg --laps 3 [--set mu=1.6 a_brake=15] [--csv]
"""
import argparse
import csv
import json
import re
import statistics
import time
from pathlib import Path

from ws_pilot.env.runner import run_episode
from ws_pilot.expert.driver import ExpertDriver, make_params, params_dict
from ws_pilot.expert.map_driver import load_line, make_map_params, map_params_dict, MapDriver

ROOT = Path(__file__).resolve().parents[2]
ENV_DIR = ROOT / "runs" / "env"
EVAL_DIR = ROOT / "runs" / "eval"
TEMPLATE = ENV_DIR / "race_corkscrew.xml"


def race_xml_for(track, category="road", laps=3, display="results only", slot=0):
    """Copy of the corkscrew race config with another track / lap count / display mode. slot>0: driver idx = slot (SCR port 3001+slot),
    own file (parallel local TORCS instances, C12)."""
    txt = TEMPLATE.read_text(encoding="utf-8")
    txt = re.sub(r'(<attstr name="name" val=")corkscrew(")', r"\g<1>%s\2" % track, txt, count=1)
    txt = re.sub(r'(<attstr name="category" val=")[^"]*(")', r"\g<1>%s\2" % category, txt, count=1)
    txt = re.sub(r'(<attnum name="laps" val=")[^"]*(")', r"\g<1>%d\2" % (laps + 1), txt, count=1)
    txt = re.sub(r'(<attstr name="display mode" val=")[^"]*(")', r"\g<1>%s\2" % display, txt, count=1)
    if slot:
        txt = re.sub(r'(<attnum name="idx" val=")\d+(")', r"\g<1>%d\2" % slot, txt)   # Drivers + Drivers Start List; "focused idx" has no digits-only match issue
    out = ENV_DIR / ("race_%s_eval%s.xml" % (track, "_s%d" % slot if slot else ""))
    out.write_text(txt, encoding="utf-8")
    return out


class Monitor:
    """Wraps the controller: lap detection by lastLapTime changes, safety metrics, optional per-step log."""

    def __init__(self, driver, laps, log_rows=None):
        self.d = driver
        self.laps = laps
        self.lap_times = []
        self.prev_last = 0.0
        self.max_tp = 0.0
        self.outs = 0
        self.was_out = False
        self.damage = 0.0
        self.speeds = []
        self.rows = log_rows
        self.n = 0
        self.skips = 0
        self.prev_t = None

    def stop(self, s):
        last = s.get("lastLapTime", 0.0)
        if last > 0 and abs(last - self.prev_last) > 1e-6:
            self.lap_times.append(last)
        self.prev_last = last
        return len(self.lap_times) >= self.laps

    def __call__(self, s):
        self.n += 1
        t = s.get("curLapTime", 0.0)
        if self.prev_t is not None and t - self.prev_t > 0.03:
            self.skips += 1  # server advanced >1 sim step without our action (late reply)
        self.prev_t = t
        tp = abs(s["trackPos"])
        self.max_tp = max(self.max_tp, tp)
        out = tp > 1.0
        if out and not self.was_out:
            self.outs += 1
        self.was_out = out
        self.damage = s.get("damage", 0.0)
        if self.n > 250:
            self.speeds.append(s["speedX"])
        a = self.d(s)
        if self.rows is not None:
            dbg = self.d.dbg
            self.rows.append([self.n, round(s.get("curLapTime", 0), 3), round(s["distFromStart"], 1), round(s["speedX"], 1), round(s["trackPos"], 3),
                              round(s["angle"], 3), s["gear"], round(s["rpm"]), round(dbg.get("vt", 0) * 3.6, 1),
                              round(dbg.get("dist", 0), 1), round(dbg.get("phi", 0), 3), round(a["steer"], 3),
                              round(a["accel"], 2), round(a["brake"], 2), round(s["damage"]),
                              dbg.get("mode", -1), round(dbg.get("dev", 0.0), 2)])
        return a


def evaluate(track, laps=3, overrides=None, log_csv=False, max_steps=60000, driver="expert", map_overrides=None,
             line_tag="v1", csv_tag="", rebuild_line=False, line_opt=None, table=None, slot=0, trace=None, perturb=None):
    """line_opt: dict of ws_pilot.learn.line_opt (applied on top of the table). table: prebuilt table (skips build / load).
    slot: parallel local instance (SCR port 3001+slot). trace: line_opt.TraceWrap kwargs dict -> out["trace"] (per-node telemetry).
    perturb: learn.perturb spec (C13): table speed/line perturbation + wrapped driver (action noise, held frames, delayed start)."""
    p = make_params(**(overrides or {}))
    rows = [] if log_csv else None
    mp = None
    if driver == "map":
        mp = make_map_params(**(map_overrides or {}))
        if table is not None:
            tab = table
        elif rebuild_line:   # table for these offline MapParams built in memory (numpy), same code as the cluster worker
            from ws_pilot.track.make_line import build_for
            tab = build_for(track, map_overrides)
        else:
            tab = load_line(track, line_tag)
        if tab is None:
            print("WARNING: no line table for %s (tag %s) -> sensor expert" % (track, line_tag), flush=True)
        if line_opt is not None and tab is not None:
            from ws_pilot.learn.line_opt import apply_to_table
            tab = apply_to_table(tab, line_opt)
        if perturb and tab is not None:
            from ws_pilot.learn.perturb import perturb_table
            tab = perturb_table(tab, perturb)
        drv = MapDriver(p, mp, tab)
    else:
        drv = ExpertDriver(p)
    tw = None
    inner = drv
    if perturb and driver == "map":
        from ws_pilot.learn.perturb import PerturbWrap
        inner = PerturbWrap(drv, perturb)
    if trace is not None and driver == "map" and drv.tab is not None:
        from ws_pilot.learn.line_opt import TraceWrap
        tw = TraceWrap(inner, **trace)
    mon = Monitor(tw or inner, laps, rows)
    t0 = time.time()
    res = run_episode(mon, port=3001 + slot, max_steps=max_steps, race_xml=race_xml_for(track, laps=laps, slot=slot), stop=mon.stop)
    sp = mon.speeds or [0.0]
    out = {
        "track": track, "status": res["status"], "laps_done": len(mon.lap_times), "lap_times": mon.lap_times,
        "damage": mon.damage, "outs": mon.outs, "max_abs_trackPos": round(mon.max_tp, 3),
        "v_min_kmh": round(min(sp), 1), "v_med_kmh": round(statistics.median(sp), 1), "steps": res["steps"], "skips": mon.skips, "drained": res.get("drained", 0),
        "wall_s": round(time.time() - t0, 1),
        "rpm_lim_learned": round(mon.d.rpm_lim), "ratios_learned": {g: round(e[0], 2) for g, e in sorted(mon.d.ratio.items())}, "params": params_dict(p),
        "driver": driver,
    }
    if mp is not None:
        out["map_params"] = map_params_dict(mp)
        out["line_tag"] = line_tag
        out["fallbacks"] = mon.d.n_fb
    if tw is not None:
        out["trace"] = tw.reduce()
    if rows is not None:
        path = EVAL_DIR / ("log_%s%s.csv" % (track, csv_tag))
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["n", "t", "dfs", "v", "tp", "ang", "gear", "rpm", "vt", "dist", "phi", "steer", "acc", "brk", "dmg", "mode", "dev"])
            w.writerows(rows)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tracks", nargs="+", default=["corkscrew"])
    ap.add_argument("--laps", type=int, default=3)
    ap.add_argument("--set", nargs="*", default=[], help="param overrides name=value")
    ap.add_argument("--csv", action="store_true")
    ap.add_argument("--tag", default="run")
    ap.add_argument("--params", default=None, help="json with key overrides (e.g. ws_pilot/models/es_full2_best.json)")
    ap.add_argument("--driver", choices=("expert", "map"), default="expert")
    ap.add_argument("--line-tag", default="v1", help="racing-line table tag (--driver map)")
    ap.add_argument("--mset", nargs="*", default=[], help="MapParams runtime overrides name=value")
    ap.add_argument("--max-steps", type=int, default=60000)
    ap.add_argument("--rebuild-line", action="store_true", help="build the table in memory from the map overrides (numpy)")
    ap.add_argument("--per-track", action="store_true",
                    help="driver map: per-track vector models/es_map_per_track/<track>.json if present, else the general --params "
                         "(default models/es_map_best.json)")
    ap.add_argument("--per-track-dir", default=None)
    ap.add_argument("--line-opt", nargs="?", const="auto", default=None,
                    help="C12: apply ws_pilot/models/line_opt/<track>.json (or the given file) on top of the table (driver map)")
    a = ap.parse_args()
    ov = {}
    mov = {}
    if a.params:
        with open(a.params) as f:
            pj = json.load(f)
        ov.update(pj.get("overrides", {}))
        if a.driver == "map" and pj.get("map_overrides"):   # ES result of ws_pilot.learn (driver "map")
            mov.update(pj["map_overrides"])
            a.rebuild_line = True
    for src, dst in ((a.set, ov), (a.mset, mov)):
        for kv in src:
            k, v = kv.split("=")
            dst[k] = int(v) if v.lstrip("-").isdigit() else float(v)
    EVAL_DIR.mkdir(parents=True, exist_ok=True)
    results = []
    for tr in a.tracks:
        ov_t, mov_t, rb = ov, mov, a.rebuild_line
        if a.per_track and a.driver == "map":
            from ws_pilot.learn.track_params import resolve
            rs = resolve(tr, general=a.params, per_track_dir=a.per_track_dir)
            ov_t, mov_t = dict(rs["overrides"], **ov), dict(rs["map_overrides"], **mov)
            rb = rb or bool(mov_t)
            print("%s: %s vector (%s)" % (tr, rs["source"], rs["path"]), flush=True)
        lo = None
        if a.line_opt and a.driver == "map":
            from ws_pilot.learn import line_opt as LO
            lo = LO.load(tr, None if a.line_opt == "auto" else a.line_opt)
            print("%s: line-opt %s" % (tr, "file found (K=%d)" % lo["K"] if lo else "none"), flush=True)
        r = evaluate(tr, a.laps, ov_t, a.csv, a.max_steps, a.driver, mov_t, a.line_tag,
                     "" if a.driver == "expert" else "_map", rb, line_opt=lo)
        results.append(r)
        print("%-12s %-6s laps=%d times=%s dmg=%d outs=%d max|tp|=%.2f vmin=%.0f vmed=%.0f skips=%d/%d fb=%s wall=%.0fs" % (
            tr, r["status"], r["laps_done"], [round(x, 2) for x in r["lap_times"]], r["damage"], r["outs"],
            r["max_abs_trackPos"], r["v_min_kmh"], r["v_med_kmh"], r["skips"], r["drained"], r.get("fallbacks", "-"), r["wall_s"]), flush=True)
        time.sleep(1)
    with open(EVAL_DIR / ("%s_%s.json" % (a.tag, time.strftime("%Y%m%d_%H%M%S"))), "w") as f:
        json.dump(results, f, indent=1)


if __name__ == "__main__":
    main()
