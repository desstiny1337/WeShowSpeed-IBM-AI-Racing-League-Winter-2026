"""Episode backends (mock / local Windows / cluster file exchange) and the Evaluator (theta list -> fitness list).

A task is a dict {track, laps, overrides, max_steps}; a backend maps list[task] -> list[result dict] with the keys
of ws_pilot.env.evaluate.evaluate (status, laps_done, lap_times, damage, outs, max_abs_trackPos). Python 3.9.
"""
import json
import os
import threading
import time
import zlib

import numpy as np

from ws_pilot.expert.driver import BOUNDS
from ws_pilot.learn import fitness as F
from ws_pilot.learn import map_space as MS
from ws_pilot.expert.map_driver import BOUNDS as MBOUNDS


def mock_episode(task):
    """Synthetic 'simulator': lap time grows with distance of the normalised params from a hidden optimum."""
    is_map = task.get("driver") == "map"
    ov, tr = (task["map_overrides"] if is_map else task["overrides"]), task["track"]
    bounds = MBOUNDS if is_map else BOUNDS
    shift = (zlib.crc32(tr.encode()) % 100) / 1000.0
    d2 = 0.0
    for i, k in enumerate(sorted(bounds)):
        if k in ov:
            lo, hi = bounds[k]
            tgt = 0.35 + 0.3 * ((i * 7919) % 13) / 13.0 + shift
            d2 += ((ov[k] - lo) / (hi - lo) - tgt) ** 2
    base = {"corkscrew": 80.0, "aalborg": 77.0, "forza": 88.0, "alpine-1": 140.0}.get(tr, 90.0)
    lap = base * (1.0 + 0.1 * d2)
    laps = task["laps"]
    if d2 > 4.0:
        return {"status": "max_steps", "laps_done": 1, "lap_times": [lap * 1.1], "damage": 300, "outs": 5,
                "max_abs_trackPos": 1.3}
    bad = max(0.0, d2 - 1.0)
    return {"status": "done", "laps_done": laps, "lap_times": [lap * 1.07] + [lap] * (laps - 1),
            "damage": int(200 * bad), "outs": int(3 * bad), "max_abs_trackPos": round(0.6 + 0.1 * d2, 3)}


class MockBackend:
    def run(self, tasks):
        return [mock_episode(t) for t in tasks]


class LocalBackend:
    """Sequential Windows runs through ws_pilot.env.evaluate (needs TORCS; do not use while it is busy)."""
    def run(self, tasks):
        from ws_pilot.env.evaluate import evaluate
        out = []
        for t in tasks:
            try:
                if t.get("driver") == "map":   # offline overrides -> table rebuilt in memory (needs numpy)
                    out.append(evaluate(t["track"], t["laps"], t["overrides"], max_steps=t.get("max_steps", 60000),
                                        driver="map", map_overrides=t["map_overrides"], rebuild_line=True))
                else:
                    out.append(evaluate(t["track"], t["laps"], t["overrides"], max_steps=t.get("max_steps", 60000)))
            except Exception as e:  # infrastructure problem, not a driving result
                out.append({"status": "infra_fail", "error": repr(e), "laps_done": 0, "lap_times": []})
            time.sleep(1)
        return out


class ClusterBackend:
    """File exchange on a shared FS: <ex>/tasks/<id>.json -> workers (es_worker.py) -> <ex>/results/<id>.json."""
    def __init__(self, exchange, poll=1.0, stall_s=900.0, log=print):
        self.ex, self.poll, self.stall_s, self.log = exchange, poll, stall_s, log
        for d in ("tasks", "claimed", "results"):
            os.makedirs(os.path.join(exchange, d), exist_ok=True)
        self.batch = 0
        self.token = "%d" % int(time.time())
        self._lock = threading.Lock()      # per-track ES runs several optimisers in threads over one exchange

    def reset(self):
        """Drop leftovers of a previous (killed) coordinator."""
        for d in ("tasks", "claimed", "results"):
            for n in os.listdir(os.path.join(self.ex, d)):
                try:
                    os.remove(os.path.join(self.ex, d, n))
                except OSError:
                    pass

    def run(self, tasks):
        with self._lock:
            self.batch += 1
            b = self.batch
        ids = ["%s_b%04d_%04d" % (self.token, b, i) for i in range(len(tasks))]
        for i, t in zip(ids, tasks):
            tmp = os.path.join(self.ex, "tasks", i + ".tmp")
            with open(tmp, "w") as f:
                json.dump(dict(t, id=i), f)
            os.replace(tmp, os.path.join(self.ex, "tasks", i + ".json"))   # workers only see *.json
        res, last = {}, time.time()
        while len(res) < len(ids):
            for i in ids:
                if i in res:
                    continue
                p = os.path.join(self.ex, "results", i + ".json")
                if os.path.exists(p):
                    with open(p) as f:
                        res[i] = json.load(f)
                    os.remove(p)
                    last = time.time()
            if len(res) < len(ids):
                if time.time() - last > self.stall_s:
                    raise RuntimeError("no result for %.0f s (%d/%d done): workers dead?" % (
                        self.stall_s, len(res), len(ids)))
                time.sleep(self.poll)
        return [res[i] for i in ids]


class Evaluator:
    """fit_fn for es.optimize. variant None = nominal; int = common parameter jitter (std = jitter, unit cube)."""
    def __init__(self, backend, names, tracks, laps, t_ref, pen=None, jitter=0.01, max_steps=30000, log_path=None,
                 driver="expert", base_overrides=None, fit=None):
        """fit (dict) switches to the per-track fitness (lap 1 weighted separately, spread penalty; t_ref[track] = {"l1","rest"})."""
        self.driver, self.base = driver, dict(base_overrides or {})
        self.fit = fit
        self.backend, self.names, self.tracks, self.laps = backend, names, dict(tracks), laps
        self.t_ref, self.pen, self.jitter, self.max_steps, self.log_path = dict(t_ref), pen, jitter, max_steps, log_path
        self.n_eval = 0

    def _theta(self, theta, variant):
        th = np.asarray(theta, dtype=float)
        if variant is not None and self.jitter > 0:
            th = th + self.jitter * np.random.RandomState(variant).randn(len(th))
        return np.clip(th, 0.0, 1.0)

    def episodes(self, thetas, variant, tracks=None):
        """Run every (theta, track) once (identical pairs deduplicated); -> list of {track: result} per theta."""
        tracks = list(tracks or self.tracks)
        tasks, keys, index = [], {}, []
        for th in thetas:
            th_u = self._theta(th, variant)
            if self.driver == "map":     # expert params fixed (base), MapParams searched
                ov, mov = self.base, MS.theta_to_overrides(th_u, self.names)
            else:
                ov, mov = F.theta_to_overrides(th_u, self.names), None
            row = {}
            for tr in tracks:
                k = (tr, tuple(sorted((mov or ov).items())))
                if k not in keys:
                    keys[k] = len(tasks)
                    t = {"track": tr, "laps": self.laps, "overrides": ov, "max_steps": self.max_steps}
                    if mov is not None:
                        t.update(driver="map", map_overrides=mov)
                    tasks.append(t)
                row[tr] = keys[k]
            index.append(row)
        res = self.backend.run(tasks)
        return [{tr: res[i] for tr, i in row.items()} for row in index]

    def per_track(self, ep_row, tracks=None):
        if self.fit is not None:
            return {tr: F.episode_cost_pertrack(r, self.laps, self.t_ref[tr], self.pen, self.fit) for tr, r in ep_row.items()}
        return {tr: F.episode_cost(r, self.laps, self.t_ref[tr], self.pen) for tr, r in ep_row.items()}

    def __call__(self, thetas, variant):
        eps = self.episodes(thetas, variant)
        w = dict(self.tracks)
        out = []
        for th, row in zip(thetas, eps):
            costs = self.per_track(row)
            out.append(F.aggregate(costs, w))
        self.n_eval += len(out)
        if self.log_path:
            with open(self.log_path, "a") as f:
                for th, row, fit in zip(thetas, eps, out):
                    f.write(json.dumps({"variant": variant, "fit": round(fit, 5), "theta": [round(float(x), 4) for x in th],
                                        "tracks": {tr: [r.get("status"), r.get("laps_done"), F.lap_metric(r, self.laps),
                                                        r.get("damage"), r.get("outs"), r.get("max_abs_trackPos")]
                                                   + ([[round(x, 2) for x in (r.get("lap_times") or [])]] if self.fit is not None else [])
                                                   for tr, r in row.items()}}) + "\n")
        return out

    def calibrate(self, theta0, tracks=None):
        """Fill missing t_ref from the baseline theta0 (nominal). Returns the full t_ref dict."""
        miss = [t for t in (tracks or self.tracks) if t not in self.t_ref]
        if miss:
            row = self.episodes([theta0], None, miss)[0]
            for tr, r in row.items():
                if self.fit is not None:
                    ref = F.lap_ref(r, self.laps)
                    if ref is None:
                        raise RuntimeError("baseline on %s did not finish: %s" % (tr, r.get("status")))
                    self.t_ref[tr] = ref
                    continue
                lm = F.lap_metric(r, self.laps)
                if r.get("status") != "done" or lm is None:
                    raise RuntimeError("baseline on %s did not finish: %s" % (tr, r.get("status")))
                self.t_ref[tr] = lm
        return self.t_ref
