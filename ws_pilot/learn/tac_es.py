"""C22: diagonal CMA-ES over the traffic parameters of weshowspeed.py (tactics + traffic map params). stdlib only.

Fitness = mean race cost over a set of scenarios (random bots and grid slot), the same set for every candidate of a
generation and a new set each generation. A fixed hold-out set (never used for the search) scores the starting point
and, every --val-every generations, the current mean.
cost of a race: sum of lap times + 10 per off + 0.01 per damage point + 4 per lost place; unfinished: 600 + 150/lap.

search : python3 -m ws_pilot.learn.tac_es search --run-dir D --workers 120 --minutes 80 [--sif torcs-env.sif]
compare: py -3.14 -m ws_pilot.learn.tac_es compare --workers 6 --n 96 --params a.json b.json   ('-' = defaults)
"""
import argparse
import json
import math
import os
import queue
import random
import subprocess
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]

# name: (start, lo, hi)
SPEC = {
    "d0": (4.0, 1.5, 8.0), "rho": (0.15, 0.0, 0.6), "a_us": (16.0, 8.0, 25.0), "a_o": (18.0, 8.0, 30.0),
    "k_gap": (1.0, 0.3, 3.0), "k_vsd": (1.0, 0.0, 2.0), "lat_m": (0.5, 0.0, 1.5), "t_c_max": (2.0, 1.0, 5.0),
    "t_now": (0.5, 0.0, 1.5), "len_side": (6.5, 5.5, 9.0), "lat_keep": (2.8, 2.5, 4.5), "dv_sq": (2.0, 0.5, 6.0),
    "engage_d": (35.0, 20.0, 120.0), "dv_pass": (1.0, -2.0, 4.0), "sep_min": (2.8, 2.3, 3.6),
    "t_tr": (1.6, 0.6, 2.8), "a_tr": (3.0, 1.5, 7.0), "ret_gap": (4.0, 1.0, 15.0), "t_inf": (2.0, 0.2, 5.0),
    "t_commit": (12.0, 3.0, 30.0), "t_abort": (1.0, 0.2, 3.0), "x_pass0": (200.0, 0.0, 1000.0),
    "v_pass_min": (12.0, 5.0, 40.0), "lane_k": (0.95, 0.85, 1.0), "tran_k": (0.9, 0.7, 1.0),
    "k_commit": (0.006, 0.002, 0.03), "sim_t": (9.0, 4.0, 16.0), "sim_acc": (8.0, 3.0, 12.0),
    "sim_brk": (18.0, 8.0, 25.0), "lat_v": (0.8, 0.3, 4.0), "acc_sd": (10.0, 3.0, 25.0), "lp_x": (0.15, 0.03, 1.0),
    "off_k": (0.05, 0.0, 0.2), "off_d": (1.0, 0.3, 3.0), "dev_max": (20.0, 3.0, 25.0), "fb_m": (30.0, 10.0, 150.0),
    "sim_hyp": (0.6, 0.0, 1.2),   # C24; the C23 p_* settings are not searched (direct=0 is installed)
}
NAMES = sorted(SPEC)

# drivers with road cars of comparable size; (module, idx)
POOL = [("inferno", 1), ("inferno", 2), ("inferno", 3), ("tita", 1), ("tita", 3), ("lliaw", 1), ("lliaw", 3),
        ("olethros", 2), ("olethros", 3), ("bt", 1), ("bt", 3), ("bt", 4), ("berniw", 1), ("berniw", 4), ("berniw", 6), ("berniw3", 3)]


def scenario(rng):
    n = rng.choice((3, 4, 4, 4, 5))
    bots = rng.sample(POOL, n)
    u = rng.random()
    pos = n if u < 0.6 else (rng.randrange(1, n) if u < 0.85 else 0)
    return {"bots": [list(b) for b in bots], "pos": pos}


def scenarios(seed, n):
    rng = random.Random(seed)
    return [scenario(rng) for _ in range(n)]


def cost(r, laps=3):
    lt = r.get("lap_times") or []
    pen = 10.0 * r.get("outs", 0) + 0.2 * r.get("follow", 0.0) + 0.01 * r.get("damage", 0.0) + 4.0 * max(r.get("race_pos", 9) - 1, 0)
    if len(lt) < laps:
        return 600.0 + 150.0 * (laps - len(lt)) + min(pen, 300.0)
    return sum(lt) + min(pen, 400.0)


def stats(rs):
    n = max(len(rs), 1)
    done = [r for r in rs if len(r.get("lap_times") or []) >= 3]
    return {"n": len(rs), "cost": round(sum(cost(r) for r in rs) / n, 2),
            "time": round(sum(sum(r["lap_times"]) for r in done) / max(len(done), 1), 2),
            "lap1": round(sum(r["lap_times"][0] for r in done) / max(len(done), 1), 2),
            "outs": round(sum(r.get("outs", 0) for r in rs) / n, 3),
            "damage": round(sum(r.get("damage", 0) for r in rs) / n, 1),
            "pos": round(sum(r.get("race_pos", 9) for r in rs) / n, 3), "unfinished": len(rs) - len(done)}


class Farm:
    """N persistent tac_worker processes fed from one queue."""

    def __init__(self, n, file, work, sif=None, py=None):
        self.jobs, self.res = queue.Queue(), queue.Queue()
        self.n, self.file, self.work, self.sif, self.py = n, str(file), Path(work), sif, py
        self.work.mkdir(parents=True, exist_ok=True)
        self.threads = [threading.Thread(target=self._serve, args=(i,), daemon=True) for i in range(n)]
        for t in self.threads:
            t.start()

    def _cmd(self, i):
        w = self.work / ("w%03d" % i)
        w.mkdir(parents=True, exist_ok=True)
        worker = str(ROOT / "ws_pilot" / "learn" / "tac_worker.py")
        slot = i if self.sif else i + 2          # Windows: ports 3003.. (0/1 left to other work)
        args = [worker, "--file", self.file, "--work", str(w), "--slot", str(slot)]
        if self.sif:
            return ["apptainer", "exec", "--net", "--network", "none", "--cleanenv", "--home", str(w),
                    "--bind", "%s:%s" % (ROOT.parent, ROOT.parent), "--bind", "%s:%s" % (w, w), self.sif, "python3"] + args
        return (self.py or [sys.executable]) + args

    def _spawn(self, i):
        log = open(self.work / ("w%03d.err" % i), "a")
        p = subprocess.Popen(self._cmd(i), stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=log, text=True, bufsize=1)
        while True:
            line = p.stdout.readline()
            if not line:
                p.wait()
                return None
            if line.startswith("READY"):
                return p

    def _serve(self, i):
        p = None
        fails = 0
        while True:
            job = self.jobs.get()
            if job is None:
                break
            if p is None:
                p = self._spawn(i)
            line = ""
            if p is not None:
                timer = threading.Timer(600.0, p.kill)
                timer.start()
                try:
                    p.stdin.write(json.dumps(job) + "\n")
                    p.stdin.flush()
                    line = p.stdout.readline()
                    while line and not line.startswith("RES "):
                        line = p.stdout.readline()
                except (BrokenPipeError, OSError):
                    line = ""
                finally:
                    timer.cancel()
            if line.startswith("RES "):
                fails = 0
                self.res.put(json.loads(line[4:]))
                continue
            if p is not None:
                p.kill()
                p = None
            fails += 1
            job["tries"] = job.get("tries", 0) + 1
            if job["tries"] < 3:
                self.jobs.put(job)
            else:
                self.res.put({"id": job["id"], "status": "infra_fail", "lap_times": [], "damage": 0.0, "outs": 0, "race_pos": 9})
            if fails >= 5:
                print("worker %d gives up" % i, flush=True)
                break
        if p is not None:
            p.stdin.close()
            p.wait()

    def run(self, cands, scns):
        """cands: list of param dicts -> list (per candidate) of race results (per scenario, same order)."""
        jobs = [dict(scns[k], id="%d_%d" % (c, k), params=cands[c], laps=3) for c in range(len(cands)) for k in range(len(scns))]
        for j in jobs:
            self.jobs.put(j)
        got = {}
        while len(got) < len(jobs):
            r = self.res.get(timeout=1800)
            got[r["id"]] = r
        out = [[got["%d_%d" % (c, k)] for k in range(len(scns))] for c in range(len(cands))]
        bad = sum(r["status"] in ("infra_fail", "crash") for rs in out for r in rs)
        if bad > 0.2 * len(jobs):
            raise SystemExit("%d of %d races failed: %s" % (bad, len(jobs), [r for rs in out for r in rs
                                                                          if r["status"] in ("infra_fail", "crash")][:3]))
        return out

    def close(self):
        for _ in self.threads:
            self.jobs.put(None)


def decode(x):
    return dict((k, SPEC[k][1] + min(max(u, 0.0), 1.0) * (SPEC[k][2] - SPEC[k][1])) for k, u in zip(NAMES, x))


def encode(p):
    return [(p.get(k, SPEC[k][0]) - SPEC[k][1]) / (SPEC[k][2] - SPEC[k][1]) for k in NAMES]


class SepCMA:
    """Diagonal CMA-ES (Ros & Hansen 2008) in [0, 1]^n; bounds by clipping with a quadratic penalty."""

    def __init__(self, x0, sigma, lam, seed):
        self.n, self.lam, self.mean, self.sigma = len(x0), lam, list(x0), sigma
        self.rng = random.Random(seed)
        mu = lam // 2
        w = [math.log(mu + 0.5) - math.log(i + 1) for i in range(mu)]
        self.w = [v / sum(w) for v in w]
        self.mueff = 1.0 / sum(v * v for v in self.w)
        n = float(self.n)
        self.cs = (self.mueff + 2) / (n + self.mueff + 5)
        self.ds = 1 + 2 * max(0.0, math.sqrt((self.mueff - 1) / (n + 1)) - 1) + self.cs
        self.cc = (4 + self.mueff / n) / (n + 4 + 2 * self.mueff / n)
        c1 = 2 / ((n + 1.3) ** 2 + self.mueff)
        cmu = min(1 - c1, 2 * (self.mueff - 2 + 1 / self.mueff) / ((n + 2) ** 2 + self.mueff))
        self.c1, self.cmu = min(1.0, c1 * (n + 2) / 3), min(1 - c1 * (n + 2) / 3, cmu * (n + 2) / 3)
        self.C, self.ps, self.pc = [1.0] * self.n, [0.0] * self.n, [0.0] * self.n
        self.chi = math.sqrt(n) * (1 - 1 / (4 * n) + 1 / (21 * n * n))
        self.gen = 0

    def ask(self):
        self.y = [[math.sqrt(self.C[i]) * self.rng.gauss(0, 1) for i in range(self.n)] for _ in range(self.lam)]
        return [[self.mean[i] + self.sigma * y[i] for i in range(self.n)] for y in self.y]

    @staticmethod
    def penalty(x):
        return sum(max(0.0, -v) ** 2 + max(0.0, v - 1.0) ** 2 for v in x)

    def tell(self, fit):
        self.gen += 1
        order = sorted(range(self.lam), key=lambda k: fit[k])[:len(self.w)]
        n = self.n
        yw = [sum(w * self.y[k][i] for w, k in zip(self.w, order)) for i in range(n)]
        self.mean = [min(max(self.mean[i] + self.sigma * yw[i], 0.0), 1.0) for i in range(n)]
        a = math.sqrt(self.cs * (2 - self.cs) * self.mueff)
        self.ps = [(1 - self.cs) * self.ps[i] + a * yw[i] / math.sqrt(self.C[i]) for i in range(n)]
        norm = math.sqrt(sum(v * v for v in self.ps))
        hs = 1.0 if norm / math.sqrt(1 - (1 - self.cs) ** (2 * self.gen)) < (1.4 + 2 / (n + 1)) * self.chi else 0.0
        b = math.sqrt(self.cc * (2 - self.cc) * self.mueff)
        self.pc = [(1 - self.cc) * self.pc[i] + hs * b * yw[i] for i in range(n)]
        for i in range(n):
            rank_mu = sum(w * self.y[k][i] ** 2 for w, k in zip(self.w, order))
            self.C[i] = ((1 - self.c1 - self.cmu) * self.C[i]
                         + self.c1 * (self.pc[i] ** 2 + (1 - hs) * self.cc * (2 - self.cc) * self.C[i]) + self.cmu * rank_mu)
        self.sigma *= math.exp(min(0.3, (self.cs / self.ds) * (norm / self.chi - 1)))


def load_params(path):
    if path == "-":
        return {}
    with open(path) as f:
        d = json.load(f)
    return d.get("params", d)


def search(a):
    run = Path(a.run_dir)
    run.mkdir(parents=True, exist_ok=True)
    farm = Farm(a.workers, a.file, a.work or (run / "work"), sif=a.sif)
    es = SepCMA(encode(load_params(a.start)), a.sigma0, a.lam, a.seed)
    val = scenarios(999, a.val_n)
    t_end = time.time() + 60.0 * a.minutes
    log = open(run / "log.jsonl", "a")

    def validate(x, tag):
        rs = farm.run([decode(x)], val)[0]
        st = stats(rs)
        rec = {"val": tag, "gen": es.gen, "stats": st, "params": decode(x)}
        log.write(json.dumps(rec) + "\n")
        log.flush()
        print(time.strftime("%H:%M:%S"), "VAL", tag, es.gen, st, flush=True)
        (run / ("val_%s_g%03d.json" % (tag, es.gen))).write_text(json.dumps(rec, indent=1))
        return st["cost"]

    best = validate(es.mean, "start")
    (run / "best.json").write_text(json.dumps({"cost": best, "gen": 0, "params": decode(es.mean)}, indent=1))
    while time.time() < t_end:
        t0 = time.time()
        xs = es.ask()
        scns = scenarios(10000 + a.seed * 1000 + es.gen, a.scn)
        out = farm.run([decode(x) for x in xs] + [decode(es.mean)], scns)
        fit = [stats(rs)["cost"] + 50.0 * SepCMA.penalty(x) for rs, x in zip(out, xs)]
        mean_st = stats(out[-1])
        es.tell(fit)
        rec = {"gen": es.gen, "best": round(min(fit), 2), "median": sorted(fit)[len(fit) // 2], "mean_point": mean_st,
               "sigma": round(es.sigma, 4), "wall_s": round(time.time() - t0, 1)}
        log.write(json.dumps(rec) + "\n")
        log.flush()
        print(time.strftime("%H:%M:%S"), rec, flush=True)
        if es.gen % a.val_every == 0 or time.time() >= t_end:
            c = validate(es.mean, "mean")
            if c < best:
                best = c
                (run / "best.json").write_text(json.dumps({"cost": c, "gen": es.gen, "params": decode(es.mean)}, indent=1))
    farm.close()


def compare(a):
    py = [sys.executable]
    farm = Farm(a.workers, a.file, a.work or (ROOT / "runs" / "tactics" / "farm"), sif=a.sif, py=py)
    scns = scenarios(a.seed, a.n)
    cands = [load_params(p) for p in a.params]
    for name, rs in zip(a.params, farm.run(cands, scns)):
        print(os.path.basename(name), stats(rs), flush=True)
    farm.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=("search", "compare"))
    ap.add_argument("--file", default=str(ROOT / "weshowspeed.py"))
    ap.add_argument("--work", default=None)
    ap.add_argument("--sif", default=None)
    ap.add_argument("--workers", type=int, default=6)
    ap.add_argument("--run-dir", default=str(ROOT / "runs" / "tactics" / "es"))
    ap.add_argument("--minutes", type=float, default=80)
    ap.add_argument("--lam", type=int, default=40)
    ap.add_argument("--scn", type=int, default=24)
    ap.add_argument("--val-n", type=int, default=240)
    ap.add_argument("--val-every", type=int, default=4)
    ap.add_argument("--sigma0", type=float, default=0.15)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--start", default="-")
    ap.add_argument("--n", type=int, default=96)
    ap.add_argument("--params", nargs="*", default=["-"])
    a = ap.parse_args()
    (search if a.mode == "search" else compare)(a)


if __name__ == "__main__":
    main()
