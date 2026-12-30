"""Сводка по w*.json из каталога: круги/урон/вылеты и сравнение с Windows. Python 3.9, stdlib."""
import glob
import json
import sys

WIN = {"corkscrew": [85.92, 80.03, 79.73], "aalborg": [84.22, 76.96, 76.90]}  # damage 0 на Windows

for p in sorted(glob.glob(sys.argv[1] + "/w*.json")):
    r = json.load(open(p))
    t = r["lap_times"]
    line = "%-10s %-12s laps=%d times=%s dmg=%s outs=%d max|tp|=%.2f vmed=%.0f steps=%d wall=%.0fs" % (
        r["track"], r["status"], r["laps_done"], [round(x, 2) for x in t], r["damage"], r["outs"],
        r["max_abs_trackPos"], r["v_med_kmh"], r["steps"], r["wall_s"])
    print(line)
    w = WIN.get(r["track"])
    if w and t:
        print("   Windows %s -> разница (кластер-Windows): %s" % (w, [round(a - b, 2) for a, b in zip(t, w)]))
