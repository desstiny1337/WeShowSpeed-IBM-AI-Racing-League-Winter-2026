"""Evolution Strategies core: antithetic sampling, centered ranks, Adam, adaptive sigma, checkpoint/resume.

Minimises. theta lives in the unit cube [0,1]^d. Python 3.9, numpy only. No simulator knowledge here.
fit_fn(thetas: list[ndarray], variant: int|None) -> list[float]  (variant None = nominal evaluation,
an int selects a reproducible small perturbation shared by every candidate: common random numbers).
"""
import json
import os
import time

import numpy as np


def centered_ranks(x):
    """Ranks mapped to [-0.5, 0.5]; smallest value -> -0.5."""
    x = np.asarray(x, dtype=float)
    r = np.empty(len(x))
    r[np.argsort(x, kind="stable")] = np.arange(len(x))
    return r / (len(x) - 1) - 0.5


class ES:
    def __init__(self, theta0, pairs=12, sigma=0.05, lr=0.03, seed=0, sigma_min=0.004, sigma_max=0.2,
                 target_success=0.2, sigma_k=0.5, beta1=0.9, beta2=0.999):
        self.mean = np.array(theta0, dtype=float)
        self.d = len(self.mean)
        self.pairs, self.sigma, self.lr = int(pairs), float(sigma), float(lr)
        self.sigma_min, self.sigma_max = sigma_min, sigma_max
        self.target_success, self.sigma_k = target_success, sigma_k
        self.b1, self.b2 = beta1, beta2
        self.m = np.zeros(self.d)
        self.v = np.zeros(self.d)
        self.t = 0
        self.gen = 0
        self.rng = np.random.RandomState(seed)
        self._eps = None

    def ask(self):
        """-> (2*pairs, d) candidates: first `pairs` rows mean+sigma*eps, then mean-sigma*eps (clipped to [0,1])."""
        self._eps = self.rng.randn(self.pairs, self.d)
        s = self.sigma * self._eps
        return np.clip(np.vstack([self.mean + s, self.mean - s]), 0.0, 1.0)

    def tell(self, f_cands, f_mean=None):
        f = np.asarray(f_cands, dtype=float)
        P = self.pairs
        u = -centered_ranks(f)                       # utility: lower cost -> higher
        g = (u[:P] - u[P:]) @ self._eps / (2.0 * P)
        self.t += 1
        self.m = self.b1 * self.m + (1 - self.b1) * g
        self.v = self.b2 * self.v + (1 - self.b2) * g * g
        mh, vh = self.m / (1 - self.b1 ** self.t), self.v / (1 - self.b2 ** self.t)
        self.mean = np.clip(self.mean + self.lr * mh / (np.sqrt(vh) + 1e-8), 0.0, 1.0)
        succ = None
        if f_mean is not None:
            succ = float(np.mean(f < f_mean))
            self.sigma = float(np.clip(self.sigma * np.exp(self.sigma_k * (succ - self.target_success)),
                                       self.sigma_min, self.sigma_max))
        self.gen += 1
        return succ

    def state(self):
        k = self.rng.get_state()
        return {"mean": self.mean.tolist(), "m": self.m.tolist(), "v": self.v.tolist(), "t": self.t,
                "gen": self.gen, "sigma": self.sigma, "lr": self.lr, "pairs": self.pairs,
                "rng": [k[0], k[1].tolist(), int(k[2]), int(k[3]), float(k[4])]}

    def load(self, s):
        self.mean, self.m, self.v = np.array(s["mean"]), np.array(s["m"]), np.array(s["v"])
        self.t, self.gen, self.sigma = s["t"], s["gen"], s["sigma"]
        k = s["rng"]
        self.rng.set_state((k[0], np.array(k[1], dtype=np.uint32), k[2], k[3], k[4]))


def _atomic_json(path, obj):
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(obj, f)
    os.replace(tmp, path)


def optimize(es, fit_fn, generations, ckpt_path, theta0=None, elite_every=4, confirm_variants=(None, 10001),
             jitter_base=1000, deadline=None, log_fn=None):
    """Run ES until `generations` total (es.gen counts across resumes) or deadline (epoch s). Resumes from ckpt_path.
    Elite check every `elite_every` gens: best training candidate and the mean are re-scored on confirm_variants;
    the best confirmed theta is kept. Returns the checkpoint dict (best_theta/best_score)."""
    log = log_fn or (lambda rec: None)
    ck = None
    if os.path.exists(ckpt_path):
        with open(ckpt_path) as f:
            ck = json.load(f)
        es.load(ck["es"])
    else:
        ck = {"best_score": None, "best_theta": None, "best_gen": None, "base_score": None,
              "train_best": None, "history": []}

    def confirm(thetas):
        sc = np.zeros(len(thetas))
        for v in confirm_variants:
            sc += np.array(fit_fn(list(thetas), v), dtype=float)
        return sc / len(confirm_variants)

    def save():
        ck["es"] = es.state()
        _atomic_json(ckpt_path, ck)

    if ck["best_score"] is None:                        # baseline = theta0 under the same confirmation protocol
        t0 = np.array(theta0 if theta0 is not None else es.mean)
        s0 = float(confirm([t0])[0])
        ck.update(best_score=s0, base_score=s0, best_theta=t0.tolist(), best_gen=0)
        log({"event": "baseline", "score": s0})
        save()
    last_wall = None
    while es.gen < generations:
        if deadline is not None and last_wall is not None and time.time() + 1.3 * last_wall > deadline:
            log({"event": "deadline_stop", "gen": es.gen})
            break
        t_start = time.time()
        g = es.gen
        X = es.ask()
        f = np.array(fit_fn(list(X) + [es.mean.copy()], jitter_base + g), dtype=float)
        fc, fm = f[:-1], float(f[-1])
        i = int(np.argmin(fc))
        if ck["train_best"] is None or fc[i] < ck["train_best"][0]:
            ck["train_best"] = [float(fc[i]), X[i].tolist()]
        succ = es.tell(fc, fm)
        rec = {"event": "gen", "gen": g, "mean_fit": fm, "cand_best": float(fc[i]), "cand_med": float(np.median(fc)),
               "success": succ, "sigma": es.sigma}
        if (g + 1) % elite_every == 0 or es.gen >= generations:
            pool = [np.array(ck["train_best"][1]), es.mean.copy()]
            sc = confirm(pool)
            rec["elite_scores"] = [float(x) for x in sc]
            j = int(np.argmin(sc))
            if sc[j] < ck["best_score"]:
                ck.update(best_score=float(sc[j]), best_theta=pool[j].tolist(), best_gen=g)
                rec["new_best"] = ["train_best", "mean"][j]
            ck["train_best"] = None
        rec["best_score"] = ck["best_score"]
        last_wall = time.time() - t_start
        rec["wall_s"] = round(last_wall, 1)
        ck["history"].append(rec)
        log(rec)
        save()
    return ck
