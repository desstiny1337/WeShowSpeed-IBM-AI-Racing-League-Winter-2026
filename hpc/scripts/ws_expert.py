"""Кластерный раннер эксперта: подключается к уже запущенному torcs на порту, едет N кругов, пишет JSON.
Импортирует ExpertDriver/Monitor/SCRClient из ws_pilot (PYTHONPATH=$CODE). Python 3.9, stdlib.
python3 ws_expert.py --port 3001 --track corkscrew --laps 3 --max-steps 20000 --out w0.json"""
import argparse
import json
import statistics
import sys
import time

from ws_pilot.env.scr_client import SCRClient
from ws_pilot.env.evaluate import Monitor
from ws_pilot.expert.driver import ExpertDriver, make_params, params_dict


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, required=True)
    ap.add_argument("--track", default="corkscrew")
    ap.add_argument("--laps", type=int, default=3)
    ap.add_argument("--max-steps", type=int, default=20000)
    ap.add_argument("--out", required=True)
    ap.add_argument("--driver", choices=("expert", "map"), default="expert")
    ap.add_argument("--line-tag", default="v1")
    ap.add_argument("--params", default=None, help="json с ключом overrides (напр. models/es_full2_best.json)")
    ap.add_argument("--per-track", action="store_true",
                    help="driver map: models/es_map_per_track/<track>.json если есть, иначе --params, иначе models/es_map_best.json")
    ap.add_argument("--line-opt", action="store_true", help="driver map: ws_pilot/models/line_opt/<track>.json (C12) on top of the table")
    a = ap.parse_args()
    ov, mov = {}, {}
    if a.params:
        with open(a.params) as f:
            pj = json.load(f)
        ov = pj.get("overrides", {})
        mov = pj.get("map_overrides") or {}     # ES result of the map driver: table rebuilt in memory (numpy: in the image)

    if a.per_track and a.driver == "map":
        from ws_pilot.learn.track_params import resolve
        rs = resolve(a.track, general=a.params)
        ov, mov = rs["overrides"] or ov, rs["map_overrides"] or mov
        print("%s vector for %s (%s)" % (rs["source"], a.track, rs["path"]), flush=True)
    p = make_params(**ov)
    if a.driver == "map":
        from ws_pilot.expert.map_driver import load_line, make_map_params, MapDriver
        if mov:
            from ws_pilot.track.make_line import build_for
            tab = build_for(a.track, mov)
        else:
            tab = load_line(a.track, a.line_tag)
        if a.line_opt:
            from ws_pilot.learn import line_opt as LO
            lo = LO.load(a.track)
            print("line_opt %s" % ("K=%d" % lo["K"] if lo else "no file"), flush=True)
            tab = LO.apply_to_table(tab, lo, warn=False) if lo and tab is not None else tab
        drv = MapDriver(p, make_map_params(**mov), tab)
    else:
        drv = ExpertDriver(p)
    mon = Monitor(drv, a.laps)
    c = SCRClient(port=a.port)
    status, steps = "infra_fail", 0
    t_conn = time.time()
    drained = 0
    try:
        if c.connect(tries=60):
            t0 = time.time()  # старт эпизода (после рукопожатия)
            status = "ok"
            while steps < a.max_steps:
                s = c.recv()
                if s is None:
                    status = "infra_timeout"
                    break
                if "_shutdown" in s or "_restart" in s:
                    status = "server_end"
                    break
                steps += 1
                if mon.stop(s):
                    status = "done"
                    break
                c.send(**mon(s))
            else:
                status = "max_steps"
            if status in ("ok", "done", "max_steps"):
                c.send(meta=1)
            if status == "ok":
                status = "done"
        else:
            t0 = time.time()
    finally:
        drained = c.drained
        c.close()
    wall = time.time() - t0
    sp = mon.speeds or [0.0]
    out = {
        "track": a.track, "port": a.port, "status": status, "laps_done": len(mon.lap_times),
        "lap_times": mon.lap_times, "damage": mon.damage, "outs": mon.outs,
        "max_abs_trackPos": round(mon.max_tp, 3), "v_min_kmh": round(min(sp), 1),
        "v_med_kmh": round(statistics.median(sp), 1), "steps": steps, "skips": mon.skips,
        "drained": drained, "wall_s": round(wall, 2), "steps_per_s": round(steps / wall, 1) if wall > 0 else 0,
        "connect_s": round(t_conn and (t0 - t_conn), 2), "params": params_dict(make_params(**ov)),
    }
    with open(a.out, "w") as f:
        json.dump(out, f, indent=1)
    print("%s status=%s laps=%d times=%s dmg=%s outs=%d steps=%d wall=%.1fs (%.0f steps/s)" % (
        a.track, status, out["laps_done"], [round(x, 2) for x in mon.lap_times], mon.damage, mon.outs,
        steps, wall, out["steps_per_s"]), flush=True)
    sys.exit(0 if status == "done" else 3)


if __name__ == "__main__":
    main()
