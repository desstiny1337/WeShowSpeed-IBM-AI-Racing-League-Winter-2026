"""ES-клиент: один эпизод с переопределёнными параметрами (из --task JSON).
driver "expert" (по умолчанию): {"overrides": {...}} -> ExpertDriver(make_params(**overrides)).
driver "map": {"driver": "map", "overrides": <эксперт, фиксирован>, "map_overrides": {...MapParams}} -> MapDriver; таблица линии
пересчитывается в памяти (numpy, внутри образа) для офлайн-части map_overrides: либо в этом процессе, либо заранее отдельным
вызовом --build-only --line-out F (es_episode.sh делает это параллельно запуску TORCS) и затем --line-file F.
Python 3.9. PYTHONPATH=$CODE."""
import argparse
import json
import statistics
import sys
import time

from ws_pilot.env.scr_client import SCRClient
from ws_pilot.env.evaluate import Monitor
from ws_pilot.expert.driver import ExpertDriver, make_params
from ws_pilot.expert.map_driver import MapDriver, make_map_params


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=3001)
    ap.add_argument("--track", default="corkscrew")
    ap.add_argument("--laps", type=int, default=3)
    ap.add_argument("--max-steps", type=int, default=30000)
    ap.add_argument("--out", default=None)
    ap.add_argument("--task", required=True)
    ap.add_argument("--build-only", action="store_true", help="only build the line table (--line-out) and exit")
    ap.add_argument("--line-out", default=None)
    ap.add_argument("--line-file", default=None, help="prebuilt table json (from --build-only)")
    a = ap.parse_args()
    if not a.build_only and not a.out:
        ap.error("--out required")
    with open(a.task) as f:
        task = json.load(f)
    ov = task.get("overrides", {})
    t_build = 0.0
    if task.get("driver") == "map":
        mov = task.get("map_overrides", {})
        t0 = time.time()
        if a.line_file:
            with open(a.line_file) as f:
                tab = json.load(f)
        else:
            from ws_pilot.track.make_line import build_for
            tab = build_for(a.track, mov)
        t_build = time.time() - t0
        if a.build_only:
            with open(a.line_out + ".tmp", "w") as f:
                json.dump(tab, f, separators=(",", ":"))
            import os
            os.replace(a.line_out + ".tmp", a.line_out)
            print("table %s built in %.1fs" % (a.track, t_build), flush=True)
            return
        if task.get("line_opt"):       # C12: per-node speed / offset corrections on top of the table (numpy, in the image)
            from ws_pilot.learn.line_opt import apply_to_table
            tab = apply_to_table(tab, task["line_opt"], warn=False)
        if task.get("perturb"):        # C13: perturbed episode (robust line_opt)
            from ws_pilot.learn.perturb import perturb_table
            tab = perturb_table(tab, task["perturb"])
        drv = MapDriver(make_params(**ov), make_map_params(**mov), tab)
    else:
        drv = ExpertDriver(make_params(**ov))
    tw = None
    inner = drv
    if task.get("perturb") and task.get("driver") == "map":
        from ws_pilot.learn.perturb import PerturbWrap
        inner = PerturbWrap(drv, task["perturb"])
    if task.get("trace") and task.get("line_opt") and task.get("driver") == "map":
        from ws_pilot.learn.line_opt import TraceWrap
        tw = TraceWrap(inner, task["line_opt"]["K"], tab["length"])
    mon = Monitor(tw or inner, a.laps)
    c = SCRClient(port=a.port)
    status, steps = "infra_fail", 0
    t0 = time.time()
    try:
        if c.connect(tries=60):
            t0 = time.time()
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
    finally:
        drained = c.drained
        c.close()
    wall = time.time() - t0
    sp = mon.speeds or [0.0]
    out = {"track": a.track, "port": a.port, "status": status, "laps_done": len(mon.lap_times),
           "lap_times": mon.lap_times, "damage": mon.damage, "outs": mon.outs,
           "max_abs_trackPos": round(mon.max_tp, 3), "v_min_kmh": round(min(sp), 1),
           "v_med_kmh": round(statistics.median(sp), 1), "steps": steps, "skips": mon.skips,
           "drained": drained, "wall_s": round(wall, 2)}
    if task.get("driver") == "map":
        out.update(driver="map", fallbacks=drv.n_fb, build_s=round(t_build, 2))
    if tw is not None:
        out["trace"] = tw.reduce()
    with open(a.out, "w") as f:
        json.dump(out, f)
    print("%s status=%s laps=%d times=%s dmg=%s outs=%d steps=%d wall=%.1fs" % (
        a.track, status, out["laps_done"], [round(x, 2) for x in mon.lap_times], mon.damage, mon.outs, steps, wall),
        flush=True)
    sys.exit(0 if status in ("done", "max_steps") else 3)   # max_steps = real (bad) result, not infra


if __name__ == "__main__":
    main()
