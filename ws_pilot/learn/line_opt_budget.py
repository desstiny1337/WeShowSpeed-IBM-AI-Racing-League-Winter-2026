"""PERUN core-hour estimate of the per-track line optimisation (C12).  Python 3.9, stdlib. Nothing is submitted.
python -m ws_pilot.learn.line_opt_budget [--tracks ...] [--a 10] [--eff 0.85]

Model (same calibration as ws_pilot.learn.budget): episode slot-time = A + B * sim time; 2-lap search episodes (sim = lap1 + lap2 of
the track), 3-lap validation episodes. A = per-episode overhead of es_episode.sh (Xvfb + TORCS start + cleanup ~10 s, ASSUMED),
B from the C07 ES log. Node = 256 cores, 10 episode slots (ports 3001-3010), 1 node-hour = 256 core-hours. `eff` = share of the slots
that are really busy (several tracks run concurrently over one exchange; one `seg` iteration alone is 6 + 2 episodes on 10 slots).
Episodes per track:
  seg : 1 baseline + iters * (m + 2)   [m = 6 phase episodes + 2 confirm episodes per iteration] + final (2 x 3-lap + 4 robust)
  cma : 5 (baseline + robust) + gens * (lam + 1) + gens/3 * 8 (elite fragility checks) + final
"""
import argparse
import math

from ws_pilot.learn import budget as B

SLOTS, STARTUP_S, NODE_CORES = 10, 180.0, 256.0


def episodes(algo, n, m=6, lam=23, M=1):
    """Total episodes per track (M = ensemble members, C13: robust mode; the last 2 (M=1) / 18 (robust) of them are 3-lap validation runs)."""
    if M > 1:
        final = 2 + 16                      # nominal x2 + independent ensemble (8 members) x (base, result)
        if algo == "seg":
            return M * (1 + n * (m + 3)) + final
        return M * (1 + n * (lam + 1)) + n * 2 * M + final
    final = 2 + 4
    if algo == "seg":
        return 1 + n * (m + 2) + final
    return 5 + n * (lam + 1) + int(n / 3.0) * 8 + final


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tracks", nargs="*", default=B.ALL_TRACKS)
    ap.add_argument("--a", type=float, default=10.0)
    ap.add_argument("--eff", type=float, default=0.85)
    ap.add_argument("--robust-m", type=int, default=1, help="C13: ensemble members per evaluation (1 = the old non-robust plans)")
    ap.add_argument("--iters", type=int, nargs=2, default=[12, 24], help="robust plans A / B: seg iterations per track")
    ap.add_argument("--group-min", type=float, default=100.0, help="max node time of one job (minutes, incl. start-up)")
    a = ap.parse_args()
    tab = B.lap_table()
    cal = B.calibrate(tab, a.a)
    print("calibration: A=%.1f s, B=%.4f s/s; slot-s per 2-lap episode: min %.0f, median %.0f, max %.0f (%s)" % (
        cal["A"], cal["B"], *[f(B.ep_seconds(t, 2, tab, cal) for t in a.tracks) for f in (min, lambda x: sorted(x)[len(a.tracks) // 2], max)],
        max(a.tracks, key=lambda t: B.ep_seconds(t, 2, tab, cal))))
    plans = [("cheap: seg, 10 iterations/track", "seg", 10), ("full: seg, 24 iterations/track", "seg", 24),
             ("alt: sep-CMA-ES, 12 gens (lam 23)/track", "cma", 12)]
    M = a.robust_m
    if M > 1:
        plans = [("robust A: seg, M=%d, %d iterations/track" % (M, a.iters[0]), "seg", a.iters[0]),
                 ("robust B: seg, M=%d, %d iterations/track" % (M, a.iters[1]), "seg", a.iters[1])]
    for name, algo, n in plans:
        ne = episodes(algo, n, M=M)
        n3 = 18 if M > 1 else 2
        per = {}
        for t in a.tracks:
            e2, e3 = ne - n3, n3                                           # the 3-lap validation episodes
            per[t] = e2 * B.ep_seconds(t, 2, tab, cal) + e3 * B.ep_seconds(t, 3, tab, cal)
        tot = sum(per.values())
        cap = (a.group_min * 60 - STARTUP_S) * SLOTS * a.eff
        k = max(1, math.ceil(tot / cap))
        node_s = tot / SLOTS / a.eff + k * STARTUP_S
        print("\n== %s: %d episodes/track, %d total" % (name, ne, ne * len(a.tracks)))
        print("   slot time %.1f h -> node time %.1f min in %d job(s) = %.0f core-h  (1 job: %.0f min; limit without a separate OK: 500 core-h)" % (
            tot / 3600, node_s / 60, k, node_s / 3600 * NODE_CORES, (tot / SLOTS / a.eff + STARTUP_S) / 60))
        bins = B.pack(per, a.group_min * 60)
        for i, b in enumerate(bins):
            ws = b[0] / SLOTS / a.eff + STARTUP_S
            print("   job %d: %.0f min ~ %.0f core-h  TRACKS=\"%s\"" % (i, ws / 60, ws / 3600 * NODE_CORES, " ".join(b[1])))


if __name__ == "__main__":
    main()
