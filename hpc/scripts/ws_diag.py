"""Диагностика эксперта: CSV по шагам (работает на кластере и на Windows). Python 3.9, stdlib. ws_pilot не меняется.
Кластер (torcs уже запущен): python3 ws_diag.py --port 3001 --steps 1500 --out diag.csv
Windows (сам запускает wtorcs): python -m hpc.scripts.ws_diag --windows --steps 1500 --out diag_win.csv   (из C:\\RaceYourCode\\gym_torcs)
Колонки: n, t_sim (curLapTime), t_wall (perf_counter), v, rpm, gear, accel, brake, steer, angle, trackPos, track0/9/18, vt_kmh (целевая скорость), dist, phi."""
import argparse
import csv
import sys
import time

from ws_pilot.expert.driver import ExpertDriver, make_params


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=3001)
    ap.add_argument("--steps", type=int, default=1500)
    ap.add_argument("--out", required=True)
    ap.add_argument("--windows", action="store_true", help="запустить wtorcs через ws_pilot.env.runner")
    a = ap.parse_args()

    d = ExpertDriver(make_params())
    rows = []
    t0 = time.perf_counter()

    def ctrl(s):
        act = d(s)
        tr = s.get("track") or [0.0] * 19
        g = d.dbg if isinstance(getattr(d, "dbg", None), dict) else {}
        rows.append([len(rows) + 1, round(s.get("curLapTime", 0), 3), round(time.perf_counter() - t0, 3),
                     round(s["speedX"], 2), round(s["rpm"]), s["gear"], round(act["accel"], 3), round(act["brake"], 3),
                     round(act["steer"], 3), round(s["angle"], 4), round(s["trackPos"], 4),
                     round(tr[0], 1), round(tr[9], 1), round(tr[18], 1),
                     round(g.get("vt", 0) * 3.6, 1), round(g.get("dist", 0), 1), round(g.get("phi", 0), 3)])
        return act

    if a.windows:
        from ws_pilot.env.runner import run_episode
        res = run_episode(ctrl, max_steps=a.steps)
        print("status", res["status"], "steps", res["steps"])
    else:
        from ws_pilot.env.scr_client import SCRClient
        c = SCRClient(port=a.port)
        if not c.connect(tries=60):
            print("connect failed"); sys.exit(3)
        t0 = time.perf_counter()
        n = 0
        while n < a.steps:
            s = c.recv()
            if s is None or "_shutdown" in s or "_restart" in s:
                break
            n += 1
            c.send(**ctrl(s))
        c.send(meta=1)
        c.close()
    wall = time.perf_counter() - t0
    with open(a.out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["n", "t_sim", "t_wall", "v", "rpm", "gear", "accel", "brake", "steer", "angle", "trackPos",
                    "track0", "track9", "track18", "vt_kmh", "dist", "phi"])
        w.writerows(rows)
    vmax = max([r[3] for r in rows] or [0])
    print("rows=%d wall=%.2fs vmax=%.1f (speedX, единицы сенсора) t_sim_end=%s" % (
        len(rows), wall, vmax, rows[-1][1] if rows else None))


if __name__ == "__main__":
    main()
