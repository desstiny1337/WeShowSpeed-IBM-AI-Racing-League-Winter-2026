"""Deterministic perturbations of an episode (C13): model "other machine / other build" differences for robust line_opt.
Python 3.9 compatible, numpy. Nothing here touches the simulator or MapDriver: the table is copied and modified, the driver is wrapped.

spec (dict, all keys optional):
  seed      int   RNG of the action noise / skips (episode is deterministic for a given spec)
  n_steer   float sigma of gaussian noise added to steer  (command noise, 1e-3..1e-2)
  n_acc     float sigma of noise added to accel / brake
  hold_p    float probability per step that the previous action is sent again (late reply / phase shift of the step, `skips`)
  delay     int   first `delay` steps send the previous (null) action (shifts the phase of the start)
  v_scale   float multiplier of the table target speed (1 +- 0.005)
  e_shift   float constant shift of the table line, m (+-0.05); clipped like line_opt keeps the margin
  e_wave    float amplitude of a slow sinusoidal line error (m), period e_per m (default 400), phase e_ph
"""
import math

import numpy as np

# reference scale: the amplitudes of the "1.0" ensemble. scale>1 -> wider (used for independent acceptance).
BASE = {"n_steer": 0.004, "n_acc": 0.01, "hold_p": 0.004, "delay": 2, "v_scale": 0.005, "e_shift": 0.05, "e_wave": 0.04}


def ensemble(seed, m, scale=1.0, base=None):
    """m specs for the seed; uniform in [-A, A] (A = BASE * scale) for shifts, noise levels uniform in [0.3, 1] * BASE * scale.
    The first spec of every ensemble stays 'random' too (no nominal member): the nominal is evaluated separately where needed."""
    b = dict(BASE, **(base or {}))
    rs = np.random.RandomState(int(seed) % (2 ** 31 - 1))
    out = []
    for i in range(int(m)):
        out.append({
            "seed": int(rs.randint(1, 10 ** 8)),
            "n_steer": round(float(b["n_steer"] * scale * rs.uniform(0.3, 1.0)), 6),
            "n_acc": round(float(b["n_acc"] * scale * rs.uniform(0.3, 1.0)), 6),
            "hold_p": round(float(b["hold_p"] * scale * rs.uniform(0.0, 1.0)), 6),
            "delay": int(rs.randint(0, int(math.ceil(b["delay"] * scale)) + 1)),
            "v_scale": round(float(1.0 + b["v_scale"] * scale * rs.uniform(-1, 1)), 6),
            "e_shift": round(float(b["e_shift"] * scale * rs.uniform(-1, 1)), 6),
            "e_wave": round(float(b["e_wave"] * scale * rs.uniform(0, 1)), 6),
            "e_per": round(float(rs.uniform(250.0, 600.0)), 1),
            "e_ph": round(float(rs.uniform(0, 2 * math.pi)), 4),
        })
    return out


def perturb_table(tab, spec):
    """Copy of the table with scaled speed and shifted line (never pushes the line beyond lo/hi - 0.15 m)."""
    if not spec:
        return tab
    e0 = np.asarray(tab["e"], dtype=float)
    n = len(e0)
    s = np.arange(n) * float(tab["step"])
    e = e0 + float(spec.get("e_shift", 0.0))
    aw = float(spec.get("e_wave", 0.0))
    if aw:
        e = e + aw * np.sin(2 * math.pi * s / float(spec.get("e_per", 400.0)) + float(spec.get("e_ph", 0.0)))
    if "lo" in tab and "hi" in tab and len(tab["lo"]) == n:
        lo = np.asarray(tab["lo"], dtype=float) + 0.15
        hi = np.asarray(tab["hi"], dtype=float) - 0.15
        mid = 0.5 * (lo + hi)
        lo, hi = np.minimum(lo, mid), np.maximum(hi, mid)
        e = np.minimum(np.maximum(e, np.minimum(lo, e0)), np.maximum(hi, e0))
    out = dict(tab)
    out["e"] = e.tolist()
    out["v"] = (np.asarray(tab["v"], dtype=float) * float(spec.get("v_scale", 1.0))).tolist()
    return out


class PerturbWrap:
    """Driver wrapper: action noise, held (late) actions, delayed start. Attributes of the driver stay reachable (dbg, n_fb, ...)."""

    def __init__(self, drv, spec):
        self._d = drv
        self.spec = dict(spec or {})
        self.rng = np.random.RandomState(int(self.spec.get("seed", 1)) % (2 ** 31 - 1))
        self.n = 0
        self.prev = {"accel": 0.0, "brake": 0.0, "gear": 1, "steer": 0.0, "clutch": 0.0}

    def __getattr__(self, name):
        return getattr(self._d, name)

    def __call__(self, s):
        a = self._d(s)                      # the driver always sees every state (its memory stays consistent)
        self.n += 1
        sp = self.spec
        # draws happen every step, in fixed order -> the stream does not depend on the branch taken
        z = self.rng.randn(3)
        u = self.rng.rand()
        if self.n <= int(sp.get("delay", 0)) or u < float(sp.get("hold_p", 0.0)):
            return dict(self.prev)
        out = dict(a)
        out["steer"] = float(min(1.0, max(-1.0, a["steer"] + float(sp.get("n_steer", 0.0)) * z[0])))
        if a["accel"] > 0.0:
            out["accel"] = float(min(1.0, max(0.0, a["accel"] + float(sp.get("n_acc", 0.0)) * z[1])))
        if a["brake"] > 0.0:
            out["brake"] = float(min(1.0, max(0.0, a["brake"] + float(sp.get("n_acc", 0.0)) * z[2])))
        self.prev = dict(out)
        return out
