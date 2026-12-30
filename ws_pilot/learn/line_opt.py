"""Direct optimisation of the racing line / speed profile per track from simulator lap times (C12).

Works ON TOP of the MapDriver table (only fields "e" = offset and "v" = target speed are touched; "lo"/"hi" used if present):
  v_new(s) = v(s) * exp(vk(s)),   e_new(s) = clip(e(s) + dk(s), lo + extra, hi - extra)
vk (log speed multiplier) and dk (offset shift, m) are values at K nodes (every ~ds m along the centre line) joined by a periodic
Catmull-Rom spline (local support: one node changes ~4 neighbouring segments). File: ws_pilot/models/line_opt/<track>.json.
  apply_to_table(tab, params) -> new table (input untouched)     load(track) / save(track, params)
Algorithms (same fitness, same backends):
  cma : sep-CMA-ES (diagonal covariance, own numpy code, mirrored nothing, rank weights), n = 2K variables
  seg : segment-wise iterative learning: perturb every m-th node (disjoint windows, one episode per phase), credit the time of each
        node's own window (+ safety in the window) -> keep what helped locally -> confirm the merged vector (greedy, adaptive step)
Backends: mock (analytic), local (parallel TORCS processes, slot s -> SCR port 3001+s), cluster (ClusterBackend; es_client.py
understands the task keys line_opt / trace). Python 3.9 compatible, numpy.
  py -3.14 -m ws_pilot.learn.line_opt --track corkscrew --algo seg --backend local --workers 5 --minutes 40 --run-dir runs/line_opt/seg
"""
import argparse
import json
import math
import os
import sys
import time
import zlib

import numpy as np

MODELS_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "models", "line_opt")
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
VK_BOUNDS = (-0.30, 0.15)     # log speed multiplier (exp -> 0.74 .. 1.16)
DK_BOUNDS = (-2.0, 2.0)       # m
SV, SD = 0.05, 0.5            # natural scales of vk / dk (CMA coordinates are in these units)
EDGE_EXTRA = 0.3              # m kept between the shifted line and the table bounds lo/hi
V_ABS_MAX = 95.0
ROBUST = {"vk_hi": 0.06, "dk": 1.0, "edge": 0.5, "tp_soft": 0.88}     # C13: tighter bounds / margin for the robust mode


def set_bounds(vk_hi=None, dk=None, edge=None):
    """Process-wide limits of the parameters (robust mode: less speed headroom, smaller line shifts, more distance to the edge).
    Cluster workers (es_client) read the params as they are: bounds only matter where params are created / clamped."""
    global VK_BOUNDS, DK_BOUNDS, EDGE_EXTRA
    if vk_hi is not None:
        VK_BOUNDS = (VK_BOUNDS[0], float(vk_hi))
    if dk is not None:
        DK_BOUNDS = (-float(dk), float(dk))
    if edge is not None:
        EDGE_EXTRA = float(edge)

DEFAULT_FIT = {"w_lap1": 1.0, "w_rest": 0.3, "dmg": 0.05, "dmg_any": 1.0, "out": 15.0, "tp_soft": 0.9, "tp_k": 60.0,
               "unfinished": 300.0, "unfinished_lap": 60.0, "reg": 0.003, "frag": 0.3}


# ---------------------------------------------------------------------------------------------------------- params / io
def path_for(track, base=None):
    return os.path.join(base or MODELS_DIR, "%s.json" % track)


def zero_params(track, K, length, sig=None):
    return {"version": 1, "track": track, "K": int(K), "length": float(length), "v": [0.0] * int(K), "d": [0.0] * int(K),
            "sig": sig, "meta": {}}


def clamp(p):
    p["v"] = [float(min(VK_BOUNDS[1], max(VK_BOUNDS[0], x))) for x in p["v"]]
    p["d"] = [float(min(DK_BOUNDS[1], max(DK_BOUNDS[0], x))) for x in p["d"]]
    return p


def from_vector(x, like):
    """x = [vk (K), dk (K)] in natural units -> params dict (copy of `like` with new v / d)."""
    K = like["K"]
    p = dict(like, v=[float(a) for a in x[:K]], d=[float(a) for a in x[K:]], meta=dict(like.get("meta") or {}))
    return clamp(p)


def to_vector(p):
    return np.array(list(p["v"]) + list(p["d"]), dtype=float)


def load(track, file=None, base=None):
    """params dict or None (no file / unreadable)."""
    f = file or path_for(track, base)
    if not os.path.isfile(f):
        return None
    try:
        with open(f, "r", encoding="utf-8") as fh:
            p = json.load(fh)
        assert p["K"] == len(p["v"]) == len(p["d"])
        return p
    except Exception:
        return None


def save(track, params, base=None, file=None):
    f = file or path_for(track, base)
    os.makedirs(os.path.dirname(f), exist_ok=True)
    with open(f + ".tmp", "w", encoding="utf-8") as fh:
        json.dump(params, fh, indent=1)
    os.replace(f + ".tmp", f)
    return f


def resample(p, K, n, step):
    """Same vk(s), dk(s) curves on K nodes (least squares on the n-point table grid) -> new params dict; K unchanged -> p."""
    K0 = int(p["K"])
    if K0 == int(K):
        return p
    A = basis(n, K0, step, float(p["length"]))
    B = basis(n, int(K), step, float(p["length"]))
    q = dict(p, K=int(K), meta=dict(p.get("meta") or {}, resampled_from=K0))
    for key in ("v", "d"):
        q[key] = [float(x) for x in np.linalg.lstsq(B, A @ np.asarray(p[key], dtype=float), rcond=None)[0]]
    return clamp(q)


def table_sig(tab):
    """Short signature of the table the params were tuned on (offset + speed profile)."""
    b = ",".join("%.2f" % x for x in tab["e"][::7]) + "|" + ",".join("%.1f" % x for x in tab["v"][::7])
    return "%08x" % (zlib.crc32(b.encode()) & 0xffffffff)


_BASIS = {}


def basis(n, K, step, length):
    """(n, K) periodic Catmull-Rom weights: values at n table points from K node values (nodes every length/K metres)."""
    key = (n, K, round(step, 6), round(length, 3))
    B = _BASIS.get(key)
    if B is None:
        ds = length / K
        x = (np.arange(n) * step) / ds
        i0 = np.floor(x).astype(int)
        f = x - i0
        f2, f3 = f * f, f * f * f
        w = [(-0.5 * f3 + f2 - 0.5 * f), (1.5 * f3 - 2.5 * f2 + 1.0), (-1.5 * f3 + 2.0 * f2 + 0.5 * f), (0.5 * f3 - 0.5 * f2)]
        B = np.zeros((n, K))
        rows = np.arange(n)
        for off, wk in zip((-1, 0, 1, 2), w):
            np.add.at(B, (rows, (i0 + off) % K), wk)
        if len(_BASIS) > 8:
            _BASIS.clear()
        _BASIS[key] = B
    return B


def curves(tab, p):
    """(vk(s), dk(s)) on the table grid."""
    n = len(tab["e"])
    B = basis(n, int(p["K"]), float(tab["step"]), float(tab["length"]))
    return B @ np.asarray(p["v"], dtype=float), B @ np.asarray(p["d"], dtype=float)


def apply_to_table(tab, p, warn=True):
    """New table with e / v modified by the line-opt params p (None -> tab itself). Only 'e' and 'v' (and 'line_opt') change."""
    if p is None:
        return tab
    if warn and p.get("sig") and p["sig"] != table_sig(tab):
        print("WARNING: line_opt for %s was tuned on another table (sig %s != %s); check the lap" % (
            p.get("track"), p["sig"], table_sig(tab)), file=sys.stderr, flush=True)
    vk, dk = curves(tab, p)
    e0 = np.asarray(tab["e"], dtype=float)
    e = e0 + dk
    if "lo" in tab and "hi" in tab and len(tab["lo"]) == len(e0):
        lo = np.asarray(tab["lo"], dtype=float) + EDGE_EXTRA
        hi = np.asarray(tab["hi"], dtype=float) - EDGE_EXTRA
        mid = 0.5 * (lo + hi)
        lo, hi = np.minimum(lo, mid), np.maximum(hi, mid)
        e = np.minimum(np.maximum(e, np.minimum(lo, e0)), np.maximum(hi, e0))   # never pushes a point that already was outside further out
    else:
        half = 0.5 * float(tab.get("width", 10.0))
        e = np.clip(e, -half + 1.5, half - 1.5)
    v = np.minimum(np.asarray(tab["v"], dtype=float) * np.exp(vk), V_ABS_MAX)
    out = dict(tab)
    out["e"] = e.tolist()
    out["v"] = v.tolist()
    out["line_opt"] = True
    return out


# ---------------------------------------------------------------------------------------------------------- telemetry
class TraceWrap:
    """Driver wrapper recording one sample per step; reduce() -> per-segment telemetry (segment g = lap*K + node, lap 0 = first
    line crossing). Attributes of the wrapped driver stay reachable (dbg, n_fb, ...)."""

    def __init__(self, drv, K, length):
        self._d, self.K, self.L = drv, int(K), float(length)
        self.rec = []

    def __getattr__(self, name):
        return getattr(self._d, name)

    def __call__(self, s):
        a = self._d(s)
        dbg = self._d.dbg
        self.rec.append((s.get("distFromStart", 0.0), s.get("curLapTime", 0.0), s["speedX"] / 3.6, s["trackPos"],
                         s.get("damage", 0.0), dbg.get("mode", 0), dbg.get("vt", 0.0)))
        return a

    def reduce(self):
        return reduce_trace(np.array(self.rec, dtype=float), self.K, self.L)


def reduce_trace(R, K, L):
    ds = L / K
    if len(R) < 5:
        return {"K": K, "ds": ds, "nseg": 0, "Tf": [], "tp": [], "dmg": [], "out": [], "fb": [], "ratio": []}
    dfs, t, v, tp, dmg, mode, vt = [R[:, i] for i in range(7)]
    pos = dfs % L
    d = np.diff(pos)
    d = np.where(d < -0.5 * L, d + L, np.where(d > 0.5 * L, d - L, d))
    p0 = pos[0] - L if pos[0] > 0.5 * L else pos[0]          # on the grid before the line
    u = np.concatenate([[p0], p0 + np.cumsum(d)])
    dt = np.diff(t)
    dt = np.where(dt < 0, 0.02, dt)
    T = np.concatenate([[0.0], np.cumsum(dt)])
    um = np.maximum.accumulate(u)
    nseg = int(math.floor(um[-1] / ds))
    if nseg < 1:
        return {"K": K, "ds": ds, "nseg": 0, "Tf": [], "tp": [], "dmg": [], "out": [], "fb": [], "ratio": []}
    ub = np.arange(nseg + 1) * ds
    Tf = np.interp(ub, um, T, left=np.nan)
    seg = np.floor(u / ds).astype(int)
    ok = (seg >= 0) & (seg < nseg)
    seg = seg[ok]
    out = {"tp": np.zeros(nseg), "dmg": np.zeros(nseg), "out": np.zeros(nseg), "fb": np.zeros(nseg)}
    np.maximum.at(out["tp"], seg, np.abs(tp[ok]))
    dd = np.concatenate([[0.0], np.maximum(np.diff(dmg), 0.0)])
    np.add.at(out["dmg"], seg, dd[ok])
    np.maximum.at(out["out"], seg, (np.abs(tp[ok]) > 1.0).astype(float))
    np.maximum.at(out["fb"], seg, (mode[ok] >= 1).astype(float))
    rs = np.zeros(nseg)
    cnt = np.zeros(nseg)
    r = np.where(vt > 1.0, v / np.maximum(vt, 1.0), 1.0)
    np.add.at(rs, seg, r[ok])
    np.add.at(cnt, seg, 1.0)
    ratio = np.where(cnt > 0, rs / np.maximum(cnt, 1.0), 1.0)
    f = lambda a: [None if (isinstance(x, float) and x != x) else round(float(x), 4) for x in a]
    return {"K": K, "ds": ds, "nseg": nseg, "Tf": f(Tf), "tp": f(out["tp"]), "dmg": f(out["dmg"]), "out": f(out["out"]),
            "fb": f(out["fb"]), "ratio": f(ratio)}


# ---------------------------------------------------------------------------------------------------------- fitness
def cost_of(res, laps, fit=None, p=None):
    """Seconds-like cost (minimise). Time = weighted mean of lap 1 (from the grid) and laps 2..N; hard penalties for damage, outs,
    |trackPos| beyond tp_soft (margin to the edge); unfinished = 300 + 60 per missing lap; tiny roughness regulariser of the vector."""
    f = dict(DEFAULT_FIT, **(fit or {}))
    lt = res.get("lap_times") or []
    dmg, outs, tpm = float(res.get("damage") or 0), float(res.get("outs") or 0), float(res.get("max_abs_trackPos") or 0)
    pen = f["dmg"] * dmg + (f["dmg_any"] if dmg > 0 else 0.0) + f["out"] * outs + f["tp_k"] * max(0.0, tpm - f["tp_soft"])
    reg = 0.0
    if p is not None and f["reg"] > 0:
        v, d = np.asarray(p["v"]), np.asarray(p["d"])
        d2v, d2d = np.roll(v, -1) - 2 * v + np.roll(v, 1), np.roll(d, -1) - 2 * d + np.roll(d, 1)
        reg = f["reg"] * (np.mean((d2v / SV) ** 2) + np.mean((d2d / SD) ** 2))
    if res.get("status") != "done" or len(lt) < laps:
        return f["unfinished"] + f["unfinished_lap"] * (laps - min(len(lt), laps)) + pen + reg
    if laps == 1:
        t = lt[0]
    else:
        t = (f["w_lap1"] * lt[0] + f["w_rest"] * float(np.mean(lt[1:laps]))) / (f["w_lap1"] + f["w_rest"])
    return float(t + pen + reg)


def trouble(res):
    return float(res.get("damage") or 0) > 0 or float(res.get("outs") or 0) > 0 or float(res.get("max_abs_trackPos") or 0) > 0.95


def brief(res, laps, c):
    return {"status": res.get("status"), "laps": [round(x, 2) for x in (res.get("lap_times") or [])[:laps]],
            "damage": res.get("damage"), "outs": res.get("outs"), "max_tp": res.get("max_abs_trackPos"), "cost": round(float(c), 4)}


# ---------------------------------------------------------------------------------------------------------- backends
def mock_episode(task):
    """Analytic stand-in: node-wise time = ds/v0 * exp(-vk) + quadratic in (dk - d*); damage once vk exceeds a hidden node limit."""
    p = task["line_opt"] or zero_params(task["track"], 60, 3600.0)
    K, L = p["K"], p["length"]
    rs = np.random.RandomState(zlib.crc32(task["track"].encode()) % 10000)
    vlim = 0.06 + 0.10 * rs.rand(K)            # max safe log multiplier per node
    if task.get("perturb"):                    # "other machine": the safe limit of every node moves by up to 0.05 (per episode seed)
        vlim = vlim - 0.05 * np.random.RandomState(int(task["perturb"]["seed"]) % 100003).rand(K) * task["perturb"].get("amp", 1.0)
    dopt = 0.8 * rs.randn(K)
    ds = L / K
    v0 = 40.0 + 20.0 * rs.rand(K)
    vk, dk = np.asarray(p["v"]), np.asarray(p["d"])
    seg = ds / v0 * np.exp(-np.minimum(vk, vlim + 0.1)) * (1.0 + 0.02 * ((dk - dopt) / 1.0) ** 2) + 0.0
    laps = task["laps"]
    over = np.maximum(vk - vlim, 0.0)
    dmg = float(np.sum(over > 0.02) * 40.0)
    outs = int(np.sum(over > 0.06))
    lap = float(seg.sum())
    lts = [lap + 4.0] + [lap] * (laps - 1)
    res = {"status": "done", "laps_done": laps, "lap_times": lts, "damage": dmg, "outs": outs,
           "max_abs_trackPos": round(0.6 + float(over.max()) * 3.0, 3), "wall_s": 0.0, "steps": 1}
    if task.get("trace"):
        n = laps * K
        Tf = np.concatenate([[0.0], np.cumsum(np.tile(seg, laps))]) + 4.0
        tp = np.tile(0.6 + 3.0 * over, laps)
        res["trace"] = {"K": K, "ds": ds, "nseg": n, "Tf": [round(float(x), 4) for x in Tf], "tp": [round(float(x), 4) for x in tp],
                        "dmg": [float(x) for x in np.tile((over > 0.02) * 40.0, laps)], "out": [float(x) for x in np.tile(over > 0.06, laps)],
                        "fb": [0.0] * n, "ratio": [1.0] * n}
    return res


class MockBackend:
    def run(self, tasks):
        return [mock_episode(t) for t in tasks]


_SLOT = [0]
_TABS = {}


def _init_worker(q):
    _SLOT[0] = q.get()


def _run_task(task):
    """Worker process: one episode. Table cache per process (build_for ~5 s); retries on infrastructure failures."""
    from ws_pilot.env.evaluate import evaluate
    key = (task["track"], json.dumps(task.get("map_overrides") or {}, sort_keys=True))
    tab = _TABS.get(key)
    if tab is None:
        from ws_pilot.track.make_line import build_for
        tab = build_for(task["track"], task.get("map_overrides") or None)
        _TABS.clear()
        _TABS[key] = tab
    res = None
    for attempt in range(3):
        try:
            res = evaluate(task["track"], task["laps"], task.get("overrides") or {}, max_steps=task.get("max_steps", 30000),
                           driver="map", map_overrides=task.get("map_overrides") or {}, table=tab, line_opt=task.get("line_opt"),
                           perturb=task.get("perturb"), slot=_SLOT[0], trace=({"K": task["line_opt"]["K"], "length": tab["length"]}
                                                  if task.get("trace") and task.get("line_opt") else None))
        except Exception as e:  # infra problem, not a driving result
            res = {"status": "infra_fail", "error": repr(e), "laps_done": 0, "lap_times": []}
        # late replies (skips / drained datagrams, e.g. a cold start under load) make an episode non-deterministic -> repeat
        if res.get("status") not in ("infra_fail", "infra_timeout", "server_end") and (res.get("skips") or 0) <= 1 and not res.get("drained"):
            break
        time.sleep(3)
    for k in ("params", "map_params", "ratios_learned"):
        res.pop(k, None)
    res["attempts"] = attempt + 1
    return res


class LocalPool:
    """N parallel TORCS instances (own processes; slot s = SCR port 3001+s, slot_base 1 keeps port 3001 for other users)."""

    def __init__(self, workers=4, slot_base=1):
        import multiprocessing as mp
        from concurrent.futures import ProcessPoolExecutor
        ctx = mp.get_context("spawn")
        q = ctx.Queue()
        for i in range(workers):
            q.put(slot_base + i)
        self.workers = workers
        self.ex = ProcessPoolExecutor(max_workers=workers, mp_context=ctx, initializer=_init_worker, initargs=(q,))

    def run(self, tasks):
        return list(self.ex.map(_run_task, tasks))

    def close(self):
        self.ex.shutdown()


class Counter:
    """Wraps a backend: counts episodes, wall time per batch; logs every episode to a jsonl."""

    def __init__(self, backend, log_path=None):
        self.b, self.n, self.wall, self.log_path = backend, 0, 0.0, log_path

    def run(self, tasks):
        t = time.time()
        out = self.b.run(tasks)
        self.wall += time.time() - t
        self.n += len(tasks)
        return out


# ---------------------------------------------------------------------------------------------------------- problem
class Extra:
    """C20: controller parameters optimised together with the line. p["x"] = {"m": MapParams, "e": expert Params}."""
    SPEC = {  # kind, lo, hi
        "v_scale": ("m", 0.95, 1.08), "look_t": ("m", 0.1, 0.8), "look_min": ("m", 4.0, 16.0), "k_e": ("m", 0.005, 0.15),
        "k_ang": ("m", -0.3, 1.0), "t_lead": ("m", 0.0, 0.3), "k_acc_m": ("m", 1.0, 6.0), "k_brk_m": ("m", 0.2, 1.5),
        "brake_dead_m": ("m", 0.0, 1.5), "tc_slip": ("m", 0.15, 0.8), "tc_slip_run": ("m", 0.08, 0.35),
        "tc_steer": ("m", 0.0, 1.0), "tc_ki": ("m", 0.5, 4.0), "up_rpm_m": ("m", 17500.0, 18650.0),
        "abs_slip_m": ("m", 0.05, 0.3), "launch_slip": ("m", 3.0, 40.0), "launch_nodown": ("m", 50.0, 300.0),
        "launch_clutch": ("m", 0.2, 0.9), "launch_clutch_t": ("m", 0.1, 1.2), "launch_look_min": ("m", 2.0, 12.0),
        "launch_d": ("m", 80.0, 250.0), "brk_full": ("m", 0.5, 8.0), "steer_rate": ("e", 0.06, 0.25), "k_fc": ("e", 0.0, 0.5),
        "down_rpm": ("e", 13500.0, 16800.0), "shift_hold": ("e", 3.0, 25.0), "wheelbase": ("e", 2.2, 3.8),
    }
    UNIT = 0.15      # one CMA unit = this share of the range

    def __init__(self, overrides, map_overrides, start=None):
        from ws_pilot.expert.driver import make_params
        from ws_pilot.expert.map_driver import make_map_params
        e, m = make_params(**overrides), make_map_params(**map_overrides)
        self.names = list(self.SPEC)
        x0 = []
        for n in self.names:
            kind, lo, hi = self.SPEC[n]
            v = float(getattr(e if kind == "e" else m, n))
            if n == "abs_slip_m" and v <= 0:
                v = float(e.abs_slip)
            if n == "brk_full" and v <= 0:
                v = hi      # off: the speed error practically never reaches it
            v = float((start or {}).get(kind, {}).get(n, v))
            x0.append(min(max(v, lo), hi))
        self.x0 = np.array(x0)
        self.span = np.array([(self.SPEC[n][2] - self.SPEC[n][1]) * self.UNIT for n in self.names])
        self.lo = (np.array([self.SPEC[n][1] for n in self.names]) - self.x0) / self.span
        self.hi = (np.array([self.SPEC[n][2] for n in self.names]) - self.x0) / self.span

    def params(self, z):
        out = {"m": {}, "e": {}}
        for n, v in zip(self.names, self.x0 + np.asarray(z) * self.span):
            kind = self.SPEC[n][0]
            out[kind][n] = int(round(v)) if n == "shift_hold" else float(v)
        return out


class Problem:
    """Track + controller vector + fitness; evaluate(list of params dicts, trace) -> list of (cost, result)."""

    def __init__(self, track, backend, laps=2, fit=None, max_steps=30000, ds_target=55.0, tab=None, base=None, log=print, ens=None,
                 mset=None):
        from ws_pilot.learn.track_params import resolve
        self.track, self.backend, self.laps, self.fit, self.max_steps, self.log = track, backend, laps, fit, max_steps, log
        rs = base or resolve(track)
        self.overrides, self.map_overrides = rs["overrides"], rs["map_overrides"]
        if tab is None:
            from ws_pilot.track.make_line import build_for
            offline = {k: v for k, v in (mset or {}).items() if k in ("lane", "lane_off")}   # C21: they change the table
            tab = build_for(track, dict(self.map_overrides or {}, **offline) or None)
        if mset:       # runtime MapParams on top of the vector (as build_single --mset); the table is built without them
            self.map_overrides = dict(self.map_overrides or {}, **mset)
        self.tab = tab
        self.L = float(tab["length"])
        self.K = max(8, int(round(self.L / ds_target)))
        self.sig = table_sig(tab)
        self.n_eval = 0
        # C13 robust mode: ens = {"m": 4, "scale": 1.0, "seed": 1, "lam": 0.5, "worst_tol": 0.15}; specs = members of the CURRENT ensemble
        self.ens = ens
        self.specs = []
        if ens:
            self.fit = dict({"tp_soft": ROBUST["tp_soft"]}, **(fit or {}))
            self.new_ens(0)

    def zero(self):
        return zero_params(self.track, self.K, self.L, self.sig)

    def task(self, p, trace=False, laps=None, spec=None):
        x = (p or {}).get("x") or {}
        t = {"track": self.track, "laps": laps or self.laps, "overrides": dict(self.overrides, **x.get("e", {})),
             "map_overrides": dict(self.map_overrides or {}, **x.get("m", {})),
             "driver": "map", "line_opt": p, "max_steps": self.max_steps, "trace": bool(trace)}
        if spec:
            t["perturb"] = spec
        return t

    def new_ens(self, key):
        """Fresh members for iteration `key` (shared by all candidates of the iteration; deterministic in (seed, key))."""
        if self.ens:
            from ws_pilot.learn import perturb as PT
            self.specs = PT.ensemble(int(self.ens["seed"]) * 1000003 + int(key), int(self.ens["m"]), float(self.ens.get("scale", 1.0)))
        return self.specs

    def evaluate(self, plist, trace=False, laps=None, specs=None, nominal=False):
        """-> [(cost, result)]. With an ensemble every params dict is run on all members; cost = (mean + lam*worst)/(1+lam) over the
        member costs (hard penalties are inside each member cost, so they enter through the worst one); result = aggregate (damage / outs /
        max|tp| = max over members, lap times = member mean, 'worst_cost', 'traces')."""
        lp = laps or self.laps
        specs = [] if nominal else (self.specs if specs is None else specs)
        if not specs:
            res = self.backend.run([self.task(p, trace, laps) for p in plist])
            self.n_eval += len(plist)
            return [(cost_of(r, lp, self.fit, p), r) for p, r in zip(plist, res)]
        M = len(specs)
        res = self.backend.run([self.task(p, trace, laps, sp) for p in plist for sp in specs])
        self.n_eval += len(res)
        lam = float((self.ens or {}).get("lam", 0.5))
        out = []
        for j, p in enumerate(plist):
            out.append(aggregate(res[j * M:(j + 1) * M], lp, self.fit, p, lam))
        return out

    def robust(self, p, n=3, seed=77, jv=0.01, jd=0.1):
        """Fragility check: p and n slightly perturbed copies (node-wise gaussian jitter). -> (nominal cost, [variant costs], results)."""
        rng = np.random.RandomState(seed)
        ps = [p]
        for _ in range(n):
            x = to_vector(p)
            x = x + np.concatenate([jv * rng.randn(p["K"]), jd * rng.randn(p["K"])])
            ps.append(from_vector(x, p))
        out = self.evaluate(ps)
        return out[0][0], [c for c, _ in out[1:]], [r for _, r in out]


def aggregate(mem, laps, fit, p, lam):
    """Members (results of one params dict on M perturbed episodes) -> (cost, aggregate result)."""
    cs = [cost_of(r, laps, fit, None) for r in mem]
    reg = (cost_of(mem[0], laps, fit, p) - cs[0]) if p is not None else 0.0
    mean, worst = float(np.mean(cs)), float(np.max(cs))
    nl = min(len(r.get("lap_times") or []) for r in mem)
    done = all(r.get("status") == "done" for r in mem)
    agg = {"status": "done" if done else next(r.get("status") for r in mem if r.get("status") != "done"),
           "lap_times": [float(np.mean([r["lap_times"][i] for r in mem])) for i in range(nl)],
           "lap_worst": [float(max(r["lap_times"][i] for r in mem)) for i in range(nl)],
           "damage": max(float(r.get("damage") or 0) for r in mem), "outs": max(float(r.get("outs") or 0) for r in mem),
           "max_abs_trackPos": max(float(r.get("max_abs_trackPos") or 0) for r in mem),
           "skips": max(int(r.get("skips") or 0) for r in mem), "mean_cost": mean, "worst_cost": worst,
           "member_costs": [round(c, 3) for c in cs]}
    if all(r.get("trace") for r in mem):
        agg["traces"] = [r["trace"] for r in mem]
    return (1.0 * (mean + lam * worst) / (1.0 + lam) + reg, agg)


def robust_cost(nom, var, frag):
    return nom + frag * max(0.0, (max(var) if var else nom) - nom)


# ---------------------------------------------------------------------------------------------------------- sep-CMA-ES
class SepCMA:
    """Separable CMA-ES (Ros & Hansen 2008), minimisation, box constraints by repair (clipping; y recomputed from the repaired x)."""

    def __init__(self, x0, sigma, lo, hi, lam=None, seed=0):
        n = len(x0)
        self.n = n
        self.lam = int(lam or 4 + int(3 * math.log(n)))
        self.mu = self.lam // 2
        w = np.log(self.mu + 0.5) - np.log(np.arange(1, self.mu + 1))
        self.w = w / w.sum()
        self.mueff = 1.0 / np.sum(self.w ** 2)
        mu_eff = self.mueff
        self.cs = (mu_eff + 2) / (n + mu_eff + 5)
        self.ds = 1 + 2 * max(0.0, math.sqrt((mu_eff - 1) / (n + 1)) - 1) + self.cs
        self.cc = (4 + mu_eff / n) / (n + 4 + 2 * mu_eff / n)
        c1 = 2.0 / ((n + 1.3) ** 2 + mu_eff)
        cmu = min(1 - c1, 2 * (mu_eff - 2 + 1 / mu_eff) / ((n + 2) ** 2 + mu_eff))
        boost = (n + 2) / 3.0                                   # separable CMA: faster learning of the diagonal
        self.c1, self.cmu = min(1.0, c1 * boost), min(1.0, cmu * boost)
        if self.c1 + self.cmu > 1.0:
            sc = 1.0 / (self.c1 + self.cmu)
            self.c1, self.cmu = self.c1 * sc, self.cmu * sc
        self.chi = math.sqrt(n) * (1 - 1 / (4 * n) + 1 / (21 * n * n))
        self.m = np.array(x0, dtype=float)
        self.sigma = float(sigma)
        self.C = np.ones(n)
        self.ps, self.pc = np.zeros(n), np.zeros(n)
        self.lo, self.hi = np.asarray(lo, dtype=float), np.asarray(hi, dtype=float)
        self.gen = 0
        self.rng = np.random.RandomState(seed)
        self._y = None
        self._x = None

    def ask(self):
        z = self.rng.randn(self.lam, self.n)
        x = self.m + self.sigma * np.sqrt(self.C) * z
        x = np.minimum(np.maximum(x, self.lo), self.hi)
        self._x = x
        self._y = (x - self.m) / self.sigma
        return x.copy()

    def tell(self, f):
        idx = np.argsort(np.asarray(f), kind="stable")[: self.mu]
        y = self._y[idx]
        yw = self.w @ y
        self.m = self.m + self.sigma * yw
        self.m = np.minimum(np.maximum(self.m, self.lo), self.hi)
        self.gen += 1
        self.ps = (1 - self.cs) * self.ps + math.sqrt(self.cs * (2 - self.cs) * self.mueff) * yw / np.sqrt(self.C)
        hs = 1.0 if np.linalg.norm(self.ps) / math.sqrt(1 - (1 - self.cs) ** (2 * self.gen)) / self.chi < 1.4 + 2.0 / (self.n + 1) else 0.0
        self.pc = (1 - self.cc) * self.pc + hs * math.sqrt(self.cc * (2 - self.cc) * self.mueff) * yw
        self.C = ((1 - self.c1 - self.cmu) * self.C + self.c1 * (self.pc ** 2 + (1 - hs) * self.cc * (2 - self.cc) * self.C)
                  + self.cmu * (self.w @ (y ** 2)))
        self.C = np.maximum(self.C, 1e-6)
        self.sigma *= math.exp(min(1.0, (self.cs / self.ds) * (np.linalg.norm(self.ps) / self.chi - 1)))
        self.sigma = float(min(max(self.sigma, 1e-3), 3.0))

    def state(self):
        k = self.rng.get_state()
        return {"m": self.m.tolist(), "sigma": self.sigma, "C": self.C.tolist(), "ps": self.ps.tolist(), "pc": self.pc.tolist(),
                "gen": self.gen, "rng": [k[0], k[1].tolist(), int(k[2]), int(k[3]), float(k[4])]}

    def load(self, s):
        self.m, self.C, self.ps, self.pc = [np.array(s[k]) for k in ("m", "C", "ps", "pc")]
        self.sigma, self.gen = s["sigma"], s["gen"]
        k = s["rng"]
        self.rng.set_state((k[0], np.array(k[1], dtype=np.uint32), k[2], k[3], k[4]))


def _jdump(path, obj):
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(path + ".tmp", "w") as f:
        json.dump(obj, f)
    os.replace(path + ".tmp", path)


def _bounds_vec(K):
    return (np.concatenate([np.full(K, VK_BOUNDS[0]), np.full(K, DK_BOUNDS[0])]),
            np.concatenate([np.full(K, VK_BOUNDS[1]), np.full(K, DK_BOUNDS[1])]))


def _stamp(p, **meta):
    p = dict(p, meta=dict(p.get("meta") or {}, **meta))
    return p


def run_cma(pb, run_dir, minutes=60.0, max_gens=10 ** 9, lam=None, sigma0=0.5, seed=1, robust_every=3, log=print, start=None, extra=None):
    """sep-CMA-ES in natural units / (SV, SD). One batch per generation = lam candidates + the mean (logged). Elite re-check on 3 jitter
    variants; the best CONFIRMED (robust) vector is saved. Resumes from run_dir/ckpt.json. -> best params dict."""
    K = pb.K
    scale = np.concatenate([np.full(K, SV), np.full(K, SD)])
    lo, hi = _bounds_vec(K)
    lo, hi = lo / scale, hi / scale
    p0 = start or pb.zero()
    x0 = to_vector(p0) / scale
    n2 = 2 * K
    if extra is not None:
        lo, hi = np.concatenate([lo, extra.lo]), np.concatenate([hi, extra.hi])
        x0 = np.concatenate([x0, np.zeros(len(extra.names))])
        p0 = dict(p0, x=extra.params(np.zeros(len(extra.names))))

    def unpack(z):
        q = from_vector(z[:n2] * scale, p0)
        if extra is not None:
            q = dict(q, x=extra.params(z[n2:]))
        return q
    es = SepCMA(x0, sigma0, lo, hi, lam=lam, seed=seed)
    fit = pb.fit
    frag = dict(DEFAULT_FIT, **(fit or {}))["frag"]
    ck_path = os.path.join(run_dir, "ckpt.json")
    hist = open(os.path.join(run_dir, "gens.jsonl"), "a")
    ck = {"best": None, "base": None}
    if os.path.exists(ck_path):
        with open(ck_path) as f:
            ck = json.load(f)
        es.load(ck["es"])
        log("resumed at gen %d" % es.gen)
    t_start = time.time()
    if ck["base"] is None:
        (c0, r0), = pb.evaluate([p0])
        rc, var = (c0, []) if pb.ens else pb.robust(p0)[:2]            # robust mode: the ensemble replaces the jitter check
        ck["base"] = {"cost": c0, "robust": robust_cost(c0, var, frag), "res": brief(r0, pb.laps, c0)}
        ck["best"] = {"robust": ck["base"]["robust"], "nominal": c0, "params": p0, "res": ck["base"]["res"], "gen": 0}
        log("baseline %s robust %.3f" % (ck["base"]["res"], ck["best"]["robust"]))
    last = None
    while es.gen < max_gens:
        if last is not None and time.time() - t_start + 1.3 * last > minutes * 60:
            log("time budget reached")
            break
        tg = time.time()
        pb.new_ens(es.gen + 1)             # no-op without an ensemble; same members for all candidates of the generation
        X = es.ask()
        plist = [unpack(x) for x in X] + [unpack(es.m)]
        out = pb.evaluate(plist)
        f = np.array([c for c, _ in out[:-1]])
        cm, rm = out[-1]
        es.tell(f)
        i = int(np.argmin(f))
        rec = {"gen": es.gen, "best": round(float(f[i]), 3), "median": round(float(np.median(f)), 3), "mean_cost": round(float(cm), 3),
               "mean_laps": brief(rm, pb.laps, cm)["laps"], "best_laps": brief(out[i][1], pb.laps, f[i])["laps"],
               "sigma": round(es.sigma, 4), "n_eval": pb.n_eval}
        # elite: best candidate or mean, if it beats the confirmed best nominally, gets the fragility check
        cand = [(float(f[i]), plist[i], out[i][1], "cand"), (float(cm), plist[-1], rm, "mean")]
        if pb.ens:      # head-to-head on a fresh ensemble (other seed than the batch): best of cand / mean vs the confirmed best
            good = [x for x in cand if not trouble(x[2])]
            c, p, r, tag = min(good, key=lambda x: x[0]) if good else (None, None, None, None)
            if p is not None:
                from ws_pilot.learn import perturb as PT
                sp = PT.ensemble(int(pb.ens["seed"]) * 7919 + es.gen, int(pb.ens["m"]), float(pb.ens.get("scale", 1.0)))
                (cn_, rn_), (cb_, rb_) = pb.evaluate([p, ck["best"]["params"]], specs=sp)
                rec["confirm"] = [round(cn_, 3), round(cb_, 3)]
                if cn_ < cb_ - 1e-6 and not trouble(rn_) and rn_["worst_cost"] <= rb_["worst_cost"] + float(pb.ens.get("worst_tol", 0.15)):
                    ck["best"] = {"robust": cn_, "nominal": cn_, "params": _stamp(p, algo="cma", gen=es.gen), "res": brief(rn_, pb.laps, cn_),
                                  "gen": es.gen}
                    rec["new_best"] = tag
            cand = []
        for c, p, r, tag in cand:
            if (c < ck["best"]["nominal"] - 1e-6 or es.gen % robust_every == 0) and not trouble(r):
                nom, var, _ = pb.robust(p)
                rb = robust_cost(nom, var, frag)
                rec.setdefault("robust", []).append([tag, round(nom, 3), [round(x, 3) for x in var], round(rb, 3)])
                if rb < ck["best"]["robust"] - 1e-6:
                    ck["best"] = {"robust": rb, "nominal": nom, "params": _stamp(p, algo="cma", gen=es.gen), "res": brief(r, pb.laps, nom),
                                  "gen": es.gen}
                    rec["new_best"] = tag
        ck["es"] = es.state()
        _jdump(ck_path, ck)
        last = time.time() - tg
        rec["wall_s"] = round(last, 1)
        rec["best_confirmed"] = ck["best"]["res"]["laps"]
        hist.write(json.dumps(rec) + "\n")
        hist.flush()
        log(json.dumps(rec))
        _jdump(os.path.join(run_dir, "best.json"), ck["best"]["params"])
    hist.close()
    return ck["best"]["params"], ck


# ---------------------------------------------------------------------------------------------------------- segment method
def _flat_get(a, g):
    return a[g] if 0 <= g < len(a) else None


def node_window(K, i, lap, before=2, after=4):
    """Boundary / segment index range of node i in lap `lap`: boundaries [g-before, g+after] (flat), segments g-before .. g+after-1."""
    g = lap * K + i
    return max(0, g - before), g + after


def window_gain(tb, tc, K, i, lap_w, before=2, after=4):
    """Sum over laps of weight*(time of the node window, candidate - base); None if missing. < 0 = candidate is faster."""
    tot, got = 0.0, False
    for lap, w in enumerate(lap_w):
        a, b = node_window(K, i, lap, before, after)
        b = min(b, len(tb["Tf"]) - 1, len(tc["Tf"]) - 1)      # window of the last nodes: clamp to the end of the run
        if b <= a:
            continue
        ta, tbb = _flat_get(tb["Tf"], a), _flat_get(tb["Tf"], b)
        ca, cb = _flat_get(tc["Tf"], a), _flat_get(tc["Tf"], b)
        if None in (ta, tbb, ca, cb):
            continue
        tot += w * ((cb - ca) - (tbb - ta))
        got = True
    return tot if got else None


def window_ratio(tr, K, i, nlaps, before=2, after=3):
    """Mean of v / v_target over the node window (all laps); 1.0 when unknown."""
    vals = []
    for lap in range(nlaps):
        a, b = node_window(K, i, lap, before, after)
        vals += [x for x in tr["ratio"][a:b] if x is not None]
    return float(np.mean(vals)) if vals else 1.0


def window_trouble(tr, K, i, lap_w, before=2, after=4):
    """(bad, tp_max): damage / out / fallback or |tp| > 0.95 anywhere in the window of node i (all laps)."""
    bad, tpm = False, 0.0
    for lap in range(len(lap_w)):
        a, b = node_window(K, i, lap, before, after)
        for g in range(a, min(b, len(tr["tp"]))):
            tpm = max(tpm, tr["tp"][g] or 0.0)
            if (tr["dmg"][g] or 0) > 0 or (tr["out"][g] or 0) > 0 or (tr["fb"][g] or 0) > 0 or (tr["tp"][g] or 0) > 0.95:
                bad = True
    return bad, tpm


def trs(r):
    """List of member traces of an (aggregate) result: robust mode -> r['traces'], else [r['trace']]."""
    return r.get("traces") or ([r["trace"]] if r.get("trace") else [])


def run_seg(pb, run_dir, minutes=60.0, max_iters=10 ** 9, m=6, dv0=0.04, dd0=0.4, seed=1, log=print, start=None, workers=4):
    """Segment-wise iterative learning (see module doc). Iteration = one perturbation type (v or d, alternating), m episodes (one per
    phase: nodes i = phase mod m, disjoint windows [g-2, g+4] boundaries), per-node acceptance by its window's time and safety, merged
    vector confirmed by one more episode (greedy). Returns (best params, state)."""
    K = pb.K
    rng = np.random.RandomState(seed)
    laps = pb.laps
    fitd = dict(DEFAULT_FIT, **(pb.fit or {}))
    lap_w = [fitd["w_lap1"]] + [fitd["w_rest"] / max(1, laps - 1)] * (laps - 1) if laps > 1 else [1.0]
    hist = open(os.path.join(run_dir, "gens.jsonl"), "a")
    cur = start or pb.zero()
    ens = pb.ens
    wtol = float((ens or {}).get("worst_tol", 0.15))
    tp_lim = ROBUST["tp_soft"] if ens else 0.92
    (cb, rb), = pb.evaluate([cur], trace=True)
    trbs = trs(rb)
    log("baseline %s" % json.dumps(brief(rb, laps, cb)))
    t_start = time.time()
    dv, dd = dv0, dd0
    sign_mem = np.zeros(K)                 # last successful offset direction per node
    last, it = None, 0
    best_conf = None
    while it < max_iters:
        if last is not None and time.time() - t_start + 1.3 * last > minutes * 60:
            log("time budget reached")
            break
        tg = time.time()
        if ens and it > 0:                  # fresh members for this iteration; the current vector is re-measured on them
            pb.new_ens(it)
            (cb, rb), = pb.evaluate([cur], trace=True)
            trbs = trs(rb)
        kind = "v" if it % 2 == 0 else "d"
        cands, sets, signs = [], [], []
        x0 = to_vector(cur)
        for ph in range(m):
            nodes = list(range(ph, K, m))
            x = x0.copy()
            sg = np.zeros(K)
            for i in nodes:
                if kind == "v":
                    wts = [window_trouble(tb_, K, i, lap_w) for tb_ in trbs]
                    bad, tpm = any(w_[0] for w_ in wts), max(w_[1] for w_ in wts)
                    mr = min(window_ratio(tb_, K, i, len(lap_w)) for tb_ in trbs)
                    if bad:
                        s_ = -1.0
                    elif mr >= 0.95 and tpm < 0.8:
                        s_ = 1.0
                    else:
                        s_ = 1.0 if rng.rand() < 0.5 else -1.0
                    sg[i] = s_
                    x[i] += s_ * dv * (1.5 if bad else 1.0)
                else:
                    s_ = sign_mem[i] if (sign_mem[i] != 0 and rng.rand() < 0.7) else (1.0 if rng.rand() < 0.5 else -1.0)
                    sg[i] = s_
                    x[K + i] += s_ * dd
            cands.append(from_vector(x, cur))
            sets.append(nodes)
            signs.append(sg)
        out = pb.evaluate(cands, trace=True)
        accepted = []           # (gain, node, value-vector index, new value)
        n_test = 0
        xm = x0.copy()
        for (c, r), p, nodes, sg in zip(out, cands, sets, signs):
            tcs = trs(r)
            xc = to_vector(p)
            for i in nodes:
                n_test += 1
                if len(tcs) != len(trbs) or not all(tc_.get("Tf") for tc_ in tcs):
                    continue
                gains = [window_gain(tb_, tc_, K, i, lap_w) for tb_, tc_ in zip(trbs, tcs)]
                if any(g_ is None for g_ in gains):
                    continue
                gain, worst_g = float(np.mean(gains)), max(gains)
                wc = [window_trouble(tc_, K, i, lap_w) for tc_ in tcs]
                wb = [window_trouble(tb_, K, i, lap_w) for tb_ in trbs]
                bad_new = any(c_[0] and not b_[0] for c_, b_ in zip(wc, wb))
                bad_b, bad_c = any(b_[0] for b_ in wb), any(c_[0] for c_ in wc)
                tp_c, tp_b = max(c_[1] for c_ in wc), max(b_[1] for b_ in wb)
                if bad_new:
                    continue
                if tp_c > max(tp_lim, tp_b + 0.03):
                    continue
                eps = 0.004
                if kind == "d" and bad_b and not bad_c:
                    gain -= 0.05
                if ens and worst_g > 0.08 and not (bad_b and not bad_c):    # the worst member must not lose in this window
                    continue
                if gain < -eps or (bad_b and not bad_c):
                    accepted.append((gain, i, i if kind == "v" else K + i, xc[i if kind == "v" else K + i], sg[i]))
        acc_gain = sum(a[0] for a in accepted)
        rec = {"it": it, "kind": kind, "dv": round(dv, 4), "dd": round(dd, 3), "tested": n_test, "accepted": len(accepted),
               "pred_gain": round(float(acc_gain), 3), "n_eval": pb.n_eval}
        confirmed = False
        trial_list = []
        if accepted:
            acc_sorted = sorted(accepted, key=lambda a: a[0])
            trial_list = [acc_sorted, acc_sorted[: max(1, len(acc_sorted) // 2)]]
        if trial_list:
            pns = []
            for trial in trial_list:           # full merge and the better half, confirmed in one parallel batch
                x = x0.copy()
                for g_, i, idx, val, s_ in trial:
                    x[idx] = val
                pns.append(from_vector(x, cur))
            outc = pb.evaluate(pns, trace=True)
            for ti, (cn, rn) in enumerate(outc):
                rec["confirm%d" % ti] = brief(rn, laps, cn)
            okc = [ti for ti, (cn, rn) in enumerate(outc) if cn < cb - 1e-3 and not (trouble(rn) and not trouble(rb))
                   and (not ens or rn["worst_cost"] <= rb["worst_cost"] + wtol)]
            if okc:
                ti = min(okc, key=lambda j: outc[j][0])
                trial = trial_list[ti]
                cn, rn = outc[ti]
                cur, cb, rb, trbs = _stamp(pns[ti], algo="seg", it=it), cn, rn, trs(rn)
                if kind == "d":
                    for g_, i, idx, val, s_ in trial:
                        sign_mem[i] = s_
                confirmed = True
                rec["frac_ok"] = round(len(trial) / max(1, n_test), 3)
        if confirmed:
            dv, dd = min(dv * 1.15, 0.12), min(dd * 1.15, 1.0)
        else:
            dv, dd = max(dv * 0.8, 0.02), max(dd * 0.8, 0.2)
            if kind == "d":
                sign_mem[:] = 0.0
        rec["cost"] = round(float(cb), 3)
        rec["laps"] = brief(rb, laps, cb)["laps"]
        if ens:
            rec["lap_worst"] = [round(x, 2) for x in rb.get("lap_worst", [])[:laps]]
            rec["worst_cost"] = round(rb["worst_cost"], 3)
            rec["tp"] = rb.get("max_abs_trackPos")
        last = time.time() - tg
        rec["wall_s"] = round(last, 1)
        hist.write(json.dumps(rec) + "\n")
        hist.flush()
        log(json.dumps(rec))
        _jdump(os.path.join(run_dir, "cur.json"), cur)
        it += 1
    hist.close()
    return cur, {"cost": cb, "res": brief(rb, laps, cb), "iters": it}


# ---------------------------------------------------------------------------------------------------------- CLI
def make_backend(a):
    if a.backend == "mock":
        return MockBackend()
    if a.backend == "local":
        return LocalPool(a.workers, a.slot_base)
    from ws_pilot.learn.backends import ClusterBackend
    be = ClusterBackend(a.exchange, stall_s=1200)
    be.token = "%s_%d_%d" % (a.track, os.getpid(), int(time.time()))      # several coordinators (one per track) share one exchange
    return be


MAX_STEPS_TRACK = {"spring": 75000}


def accepted(fin, min_gain=0.05):
    """Install rule: 3-lap run finished, no damage / outs / |tp| > 0.95 beyond the baseline, lap 1 and the weighted time faster by
    min_gain s, and none of the jittered variants is worse than the baseline's cost or shows damage / outs."""
    b, o = fin["baseline"], fin["optimised"]
    if o["status"] != "done" or len(o["laps"]) < 3 or len(b["laps"]) < 3:
        return False, "unfinished"
    if (o["damage"] or 0) > (b["damage"] or 0) or (o["outs"] or 0) > (b["outs"] or 0) or (o["max_tp"] or 0) > max(0.95, b["max_tp"] or 0):
        return False, "safety"
    if o["laps"][0] > b["laps"][0] - min_gain or o["cost"] > b["cost"] - min_gain:
        return False, "no gain"
    for v in fin["robust_variants"]:
        if v["status"] != "done" or (v["damage"] or 0) > (b["damage"] or 0) or (v["outs"] or 0) > (b["outs"] or 0) or v["cost"] > b["cost"]:
            return False, "fragile"
    return True, "ok"


def finalize(pb, params, run_dir, label, validate_laps=3, log=print):
    """Final numbers: baseline (no line-opt) vs the result on validate_laps laps + 3 jitter variants; saved to run_dir/final_<label>.json."""
    base, = pb.evaluate([None], laps=validate_laps)
    new, = pb.evaluate([params], laps=validate_laps)
    nom, var, rs = pb.robust(params)
    fin = {"label": label, "baseline": brief(base[1], validate_laps, base[0]), "optimised": brief(new[1], validate_laps, new[0]),
           "robust_nominal_cost": nom, "robust_variants": [brief(r, pb.laps, c) for r, c in zip(rs[1:], var)], "n_eval_total": pb.n_eval}
    _jdump(os.path.join(run_dir, "final_%s.json" % label), fin)
    log("FINAL %s" % json.dumps(fin))
    return fin


def finalize_robust(pb, params, run_dir, label, ens_seed=424242, m=8, scale=1.5, laps=3, log=print):
    """C13 final numbers: baseline vs result nominally (laps) and on an INDEPENDENT, wider ensemble (other seed, scale 1.5 of the
    training ensemble amplitudes; m members), same members for both."""
    from ws_pilot.learn import perturb as PT
    sp = PT.ensemble(ens_seed, m, scale)
    base, = pb.evaluate([None], laps=laps, nominal=True)
    new, = pb.evaluate([params], laps=laps, nominal=True)
    eb, en = pb.evaluate([None, params], laps=laps, specs=sp)
    fin = {"label": label, "baseline": brief(base[1], laps, base[0]), "optimised": brief(new[1], laps, new[0]),
           "ens_baseline": dict(brief(eb[1], laps, eb[0]), worst=eb[1]["worst_cost"], mean=eb[1]["mean_cost"], lap_worst=eb[1]["lap_worst"]),
           "ens_optimised": dict(brief(en[1], laps, en[0]), worst=en[1]["worst_cost"], mean=en[1]["mean_cost"], lap_worst=en[1]["lap_worst"],
                                 members=en[1]["member_costs"]),
           "ens": {"seed": ens_seed, "m": m, "scale": scale}, "n_eval_total": pb.n_eval}
    _jdump(os.path.join(run_dir, "final_%s.json" % label), fin)
    log("FINAL %s" % json.dumps(fin))
    return fin


def accepted_robust(fin, min_gain=0.05):
    """Internal gate of the robust mode (the real gate is cross_check): no unfinished / out / damage > 1 / |tp| > 0.92 on any member of
    the independent ensemble, mean cost better than the baseline's by min_gain, worst member not worse by more than 0.3 s."""
    b, o = fin["ens_baseline"], fin["ens_optimised"]
    if o["status"] != "done" or len(o["laps"]) < 3:
        return False, "unfinished"
    if (o["damage"] or 0) > max(1.0, b["damage"] or 0) or (o["outs"] or 0) > (b["outs"] or 0) or (o["max_tp"] or 0) > max(0.92, b["max_tp"] or 0):
        return False, "safety"
    if o["mean"] > b["mean"] - min_gain:
        return False, "no gain"
    if o["worst"] > b["worst"] + 0.3:
        return False, "worst member worse"
    return True, "ok"


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--track", required=True)
    ap.add_argument("--algo", choices=("cma", "seg"), required=True)
    ap.add_argument("--backend", choices=("mock", "local", "cluster"), default="mock")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--slot-base", type=int, default=1)
    ap.add_argument("--exchange", default=None)
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--minutes", type=float, default=60.0)
    ap.add_argument("--laps", type=int, default=2)
    ap.add_argument("--ds", type=float, default=55.0, help="node spacing, m")
    ap.add_argument("--lam", type=int, default=None, help="CMA population (default: 3*workers-1 style, see code)")
    ap.add_argument("--sigma0", type=float, default=0.5)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--max-steps", type=int, default=None, help="default 30000 (75000 on spring)")
    ap.add_argument("--models-dir", default=None, help="where --install writes (default ws_pilot/models/line_opt)")
    ap.add_argument("--fresh", action="store_true", help="seg: ignore run-dir/cur.json (default: resume from it)")
    ap.add_argument("--max-iters", type=int, default=10 ** 9)
    ap.add_argument("--start", default=None, help="params json to start from")
    ap.add_argument("--install", action="store_true", help="write the result to models/line_opt/<track>.json if the validation accepts it")
    ap.add_argument("--no-final", action="store_true")
    ap.add_argument("--robust", action="store_true", help="C13: evaluate every candidate on an ensemble of perturbed episodes")
    ap.add_argument("--ens-m", type=int, default=4)
    ap.add_argument("--ens-scale", type=float, default=1.0)
    ap.add_argument("--ens-seed", type=int, default=1)
    ap.add_argument("--lam-worst", type=float, default=0.5, help="cost = (mean + lam*worst)/(1+lam)")
    ap.add_argument("--worst-tol", type=float, default=0.15, help="worst member may be at most this much worse than the base (s)")
    ap.add_argument("--vk-hi", type=float, default=None, help="upper bound of vk (robust default %.2f)" % ROBUST["vk_hi"])
    ap.add_argument("--dk-max", type=float, default=None, help="bound of |dk| m (robust default %.1f)" % ROBUST["dk"])
    ap.add_argument("--edge", type=float, default=None, help="m kept to the table bounds (robust default %.1f)" % ROBUST["edge"])
    ap.add_argument("--mset", nargs="*", default=[], help="runtime MapParams name=value on top of the vector (as build_single --mset)")
    ap.add_argument("--w-rest", type=float, default=None, help="weight of laps 2..N against lap 1 (default %.1f)" % DEFAULT_FIT["w_rest"])
    ap.add_argument("--extra", action="store_true", help="C20 (cma): optimise controller parameters together with the line")
    a = ap.parse_args(argv)
    if a.robust:
        set_bounds(a.vk_hi if a.vk_hi is not None else ROBUST["vk_hi"], a.dk_max if a.dk_max is not None else ROBUST["dk"],
                   a.edge if a.edge is not None else ROBUST["edge"])
    os.makedirs(a.run_dir, exist_ok=True)
    be = make_backend(a)
    if a.backend == "cluster":      # several coordinators of ONE track may share the exchange: run-dir name keeps the ids apart
        be.token = "%s_%s" % (os.path.basename(os.path.normpath(a.run_dir)), be.token)
    mset = {}
    for kv in a.mset:
        k, v = kv.split("=")
        mset[k] = float(v)
    fit = None if a.w_rest is None else {"w_rest": a.w_rest}
    logf = open(os.path.join(a.run_dir, "log.txt"), "a")

    def log(m):
        line = "%s %s" % (time.strftime("%H:%M:%S"), m)
        print(line, flush=True)
        logf.write(line + "\n")
        logf.flush()
    tab = None
    ens = {"m": a.ens_m, "scale": a.ens_scale, "seed": a.seed * 100 + a.ens_seed, "lam": a.lam_worst, "worst_tol": a.worst_tol} if a.robust else None
    pb = Problem(a.track, be, laps=a.laps, fit=fit, mset=mset, max_steps=a.max_steps or MAX_STEPS_TRACK.get(a.track, 30000), ds_target=a.ds, tab=tab, log=log,
                 ens=ens)
    if mset:
        log("mset %s" % json.dumps(mset))
    log("track %s L=%.0f K=%d sig=%s algo=%s backend=%s workers=%d" % (a.track, pb.L, pb.K, pb.sig, a.algo, a.backend, a.workers))
    start = load(a.track, a.start) if a.start else None
    if a.start and start is None:
        raise SystemExit("cannot read --start %s" % a.start)
    cur_file = os.path.join(a.run_dir, "cur.json")
    if a.algo == "seg" and not a.fresh and os.path.exists(cur_file):        # resume wins over --start
        start = load(a.track, cur_file)
        log("resume seg from cur.json")
    if start is not None:
        start = resample(start, pb.K, len(pb.tab["e"]), float(pb.tab["step"]))
        start["sig"] = pb.sig            # warm start: from here on the vector is tuned on the CURRENT table
    t0 = time.time()
    if a.algo == "cma":
        lam = a.lam or max(a.workers * 4 - 1, 11)
        extra = Extra(pb.overrides, pb.map_overrides or {}, (start or {}).get("x")) if a.extra else None
        params, _ = run_cma(pb, a.run_dir, a.minutes, lam=lam, sigma0=a.sigma0, seed=a.seed, log=log, start=start, extra=extra)
    else:
        params, _ = run_seg(pb, a.run_dir, a.minutes, max_iters=a.max_iters, seed=a.seed, log=log, start=start, workers=a.workers)
    params = _stamp(params, wall_s=round(time.time() - t0), n_eval=pb.n_eval, algo=a.algo, laps=a.laps)
    save(a.track, params, file=os.path.join(a.run_dir, "result_%s.json" % a.algo))
    if not a.no_final:
        if a.robust:
            fin = finalize_robust(pb, params, a.run_dir, a.algo, log=log)
            ok, why = accepted_robust(fin)
        else:
            fin = finalize(pb, params, a.run_dir, a.algo, log=log)
            ok, why = accepted(fin)
        fin["accepted"], fin["reason"] = ok, why
        _jdump(os.path.join(a.run_dir, "final_%s.json" % a.algo), fin)
        log("accepted=%s (%s)" % (ok, why))
        if a.install and ok:
            log("installed -> %s" % save(a.track, params, base=a.models_dir))
    if hasattr(be, "close"):
        be.close()


if __name__ == "__main__":
    main()
