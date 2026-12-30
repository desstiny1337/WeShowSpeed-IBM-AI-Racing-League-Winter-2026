"""Cost estimate of the per-track ES on PERUN from the logs of the C07 run.  Python 3.9, stdlib.
python -m ws_pilot.learn.budget [--tracks ...] [--pairs 8 --gens 12 --elite-every 4 --laps 3] [--group-min 95]

Model: episode slot-time = A + B * (sim time of the race), sim = lap1 + (laps-1)*lap2 of the track (ws-all summary, job 199670).
A = fixed per-episode overhead of es_episode.sh (Xvfb 2 s + TORCS 5 s + cleanup 2.5 s + port checks ~ 10 s, ASSUMED);
B is solved from the C07 ES log: median wall of a normal generation (153 episodes on 10 slots) -> slot-s per episode.
Node: 256 cores, --exclusive; core-hours = 256 * node hours."""
import argparse
import json
import math
import os
import re
import statistics

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
GENS_LOG = os.path.join(ROOT, "runs", "es_map_gens.jsonl")
SUMMARY = os.path.join(ROOT, "runs", "ws-all-map-199670-summary.txt")
C07_TRACKS = ["corkscrew", "aalborg", "e-track-3", "g-track-2", "ole-road-1", "e-track-4", "brondehach", "alpine-2", "wheel-2"]
ALL_TRACKS = ["corkscrew", "aalborg", "alpine-1", "alpine-2", "brondehach", "e-track-2", "e-track-3", "e-track-4", "e-track-6", "eroad",
              "forza", "g-track-1", "g-track-2", "g-track-3", "ole-road-1", "ruudskogen", "spring", "street-1", "wheel-1", "wheel-2"]
CORE_H_PER_NODE_H = 256.0
SLOTS, STARTUP_S, PACK_EFF = 10, 180.0, 0.95


def lap_table(path=SUMMARY):
    """track -> (lap1, lap2) of the general vector, 3-lap cluster run."""
    t = {}
    with open(path, encoding="utf-8") as f:
        for ln in f:
            m = re.match(r"^(\S+)\s+done\s+laps=3 times=\[([\d.]+), ([\d.]+), ([\d.]+)\]", ln)
            if m:
                t[m.group(1)] = (float(m.group(2)), float(m.group(3)))
    return t


def calibrate(laps_tab, a_s=10.0, gens_log=GENS_LOG, c07_laps=2):
    g = [json.loads(x) for x in open(gens_log, encoding="utf-8")]
    gens = [r for r in g if r.get("event") == "gen"]
    normal = statistics.median(r["wall_s"] for r in gens if "elite_scores" not in r)
    eps_gen = len(C07_TRACKS) * (2 * 8 + 1)                       # 8 pairs -> 16 candidates + mean, 9 tracks
    slot_s = normal * SLOTS / eps_gen
    sim = statistics.mean(laps_tab[t][0] + (c07_laps - 1) * laps_tab[t][1] for t in C07_TRACKS)
    b = (slot_s - a_s) / sim
    return {"slot_s_per_ep_c07": slot_s, "normal_gen_wall_s": normal, "mean_sim_s_c07": sim, "A": a_s, "B": b,
            "c07_total_gen_wall_s": sum(r["wall_s"] for r in gens), "c07_gens": len(gens)}


def ep_seconds(track, laps, tab, cal):
    l1, l2 = tab[track]
    return cal["A"] + cal["B"] * (l1 + (laps - 1) * l2)


def eps_per_track(pairs, gens, elite_every, variants=3, repeats=1):
    n_elite = gens // elite_every + (1 if gens % elite_every else 0)
    return {"calib": 1, "baseline": 2, "gens": gens * (2 * pairs + 1), "elite": 4 * n_elite, "validation": 2 * (1 + repeats + variants)}


def estimate(tracks, pairs, gens, elite_every, laps, tab, cal):
    e = eps_per_track(pairs, gens, elite_every)
    n = sum(e.values())
    per = {t: n * ep_seconds(t, laps, tab, cal) for t in tracks}          # slot-seconds per track
    return e, n, per


def pack(per, group_s):
    """Greedy LPT into the fewest jobs whose slot-time/SLOTS/PACK_EFF + startup <= group_s."""
    cap = (group_s - STARTUP_S) * SLOTS * PACK_EFF
    k = max(1, math.ceil(sum(per.values()) / cap))
    while True:
        bins = [[0.0, []] for _ in range(k)]
        for t in sorted(per, key=per.get, reverse=True):
            b = min(bins, key=lambda x: x[0])
            b[0] += per[t]
            b[1].append(t)
        if max(b[0] for b in bins) <= cap or k >= len(per):
            return bins
        k += 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tracks", nargs="*", default=ALL_TRACKS)
    ap.add_argument("--pairs", type=int)
    ap.add_argument("--gens", type=int)
    ap.add_argument("--elite-every", type=int, default=4)
    ap.add_argument("--laps", type=int, default=3)
    ap.add_argument("--group-min", type=float, default=95.0, help="max node time of one job incl. start-up (minutes)")
    ap.add_argument("--a", type=float, default=10.0, help="assumed fixed per-episode overhead, s")
    a = ap.parse_args()
    tab = lap_table()
    cal = calibrate(tab, a.a)
    print("calibration (C07 log): %d gens, normal gen %.0f s -> %.2f slot-s/episode (2 laps, mean sim %.0f s); A=%.1f B=%.4f"
          % (cal["c07_gens"], cal["normal_gen_wall_s"], cal["slot_s_per_ep_c07"], cal["mean_sim_s_c07"], cal["A"], cal["B"]))
    variants = [("cheap", 5, 8), ("full", 8, 12)] if a.pairs is None else [("custom", a.pairs, a.gens or 12)]
    for name, pairs, gens in variants:
        e, n, per = estimate(a.tracks, pairs, gens, a.elite_every, a.laps, tab, cal)
        tot = sum(per.values())
        wall_s = tot / SLOTS / PACK_EFF + STARTUP_S
        bins = pack(per, a.group_min * 60)
        node_s = sum(b[0] / SLOTS / PACK_EFF + STARTUP_S for b in bins)
        print("\n== %s: %d tracks, pairs=%d (POP=%d), gens=%d, elite_every=%d, laps=%d" % (name, len(a.tracks), pairs, 2 * pairs, gens, a.elite_every, a.laps))
        print("   episodes/track: %s = %d; total %d" % (e, n, n * len(a.tracks)))
        print("   node time %.1f min (%d job(s)) = %.0f core-h  [single job would be %.1f min]" % (
            node_s / 60, len(bins), node_s / 3600 * CORE_H_PER_NODE_H, wall_s / 60))
        for i, b in enumerate(bins):
            ws = b[0] / SLOTS / PACK_EFF + STARTUP_S
            print("   job %d: %.0f min ~ %.0f core-h  TRACKS=\"%s\"" % (i, ws / 60, ws / 3600 * CORE_H_PER_NODE_H, " ".join(b[1])))


if __name__ == "__main__":
    main()
