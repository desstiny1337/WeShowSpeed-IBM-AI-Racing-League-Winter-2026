"""Offline racing line: lateral offset e(s) from the centre line (C06-B). numpy allowed (offline only).

Sign convention (SCR, see driver.py): offset > 0 = LEFT of the track axis, the same sign as trackPos;
trackPos = offset / (width/2). Left normal n = (-sin h, cos h); line point P(s) = C(s) + e(s) n(s);
curvature > 0 = left turn (= steer > 0).

Everything is done on a uniform periodic grid of step h = L / round(L / 1 m); the centre-line XY on that grid is
closure-corrected (the small gap of the parsed geometry is spread linearly over the lap), so the start line never
gets a fake kink. The objective uses exact XY geometry: an offset curve has real kinks where the centre-line
curvature steps (TORCS pieces have no clothoids), a linearised k = kc + e'' would miss them.

Algorithm (simple, robust):
  1. minimum curvature: minimise  sum w_i |D2 P|^2 + line_smooth * sum |D3 P|^2,  P = C + e n,
     with box bounds  -(w/2 - m_r) <= e <= w/2 - m_l   (projected FISTA, coarse-to-fine grids 4ds, 2ds, ds);
  2. "minimum time": opt_iters rounds with weights w = (v_mean / v)^opt_pow of the current speed profile (slow
     corners matter more than fast sweepers); a round is kept only if the simulated lap time improves.
Margins: margin_wall next to a wall / barrier close to the asphalt, else margin_open (grass, sand, run-off); margin_in
(C11) on the inside of corners where a curb or a road-like strip lies beyond the edge;
in the pit-lane zone (Pits entry..exit segments) the pit side gets margin_pit; bound changes are slope-limited (bound_slope m/m) so that a clipped line has no kink.
"""
import numpy as np

from ws_pilot.track import parse, surface


def side_margins(tr, margin_wall, margin_open, wall_near=3.0):
    """Per-sample margins (m) from the asphalt edge for the car centre, left and right."""
    out = []
    for tag in ("l", "r"):
        kind = np.asarray(tr["kind_" + tag])
        bar = np.asarray(tr["barrier_" + tag])
        side = np.asarray(tr["side_" + tag], dtype=float)
        wall = (kind == 3) | ((bar == 1) & (side < wall_near))
        out.append(np.where(wall, margin_wall, margin_open))
    return out[0], out[1]


def grid(tr, step=1.0):
    """Uniform periodic grid over [0, L): s, kc, x, y, heading, z, width, idx (index of the 1 m source sample)."""
    Ltot = float(tr["length"])
    n = max(int(round(Ltot / step)), 8)
    h = Ltot / n
    s = np.arange(n) * h
    s0 = np.asarray(tr["s"], dtype=float)
    idx = np.minimum((s / float(tr["step"])).astype(int), len(s0) - 1)
    kc = np.asarray(tr["curvature"], dtype=float)[idx]  # piecewise constant per piece
    sp = np.append(s0, Ltot)
    hd = np.unwrap(np.asarray(tr["heading"], dtype=float))
    rem = Ltot - s0[-1]
    kl = float(tr["curvature"][-1])
    heading = np.interp(s, sp, np.append(hd, hd[-1] + kl * rem))
    xs = np.asarray(tr["x"], dtype=float)
    ys = np.asarray(tr["y"], dtype=float)
    xe = xs[-1] + rem * np.cos(hd[-1] + 0.5 * kl * rem)
    ye = ys[-1] + rem * np.sin(hd[-1] + 0.5 * kl * rem)
    x = np.interp(s, sp, np.append(xs, xe)) - (xe - xs[0]) * s / Ltot
    y = np.interp(s, sp, np.append(ys, ye)) - (ye - ys[0]) * s / Ltot
    zs = np.asarray(tr["z"], dtype=float)
    z = np.interp(s, sp, np.append(zs, zs[0]))
    return dict(n=n, h=h, s=s, kc=kc, x=x, y=y, heading=heading, z=z, width=float(tr["width"][0]), idx=idx)


def _d2v(P):
    return np.roll(P, -1, 0) - 2.0 * P + np.roll(P, 1, 0)


def _solve(C, N, lo, hi, e0, w, smooth, iters):
    """Projected FISTA:  min sum w |D2 P|^2 + smooth * sum |D3 P|^2,  P = C + e N  (closed loop)."""
    e = np.clip(e0, lo, hi)
    y = e.copy()
    t = 1.0
    lip = 2.0 * (16.0 * float(w.max()) + smooth * 64.0) * 1.05
    step = 1.0 / lip
    for _ in range(iters):
        P = C + y[:, None] * N
        g = _d2v(_d2v(P) * w[:, None])
        if smooth > 0:
            d3 = np.roll(P, -2, 0) - 3.0 * np.roll(P, -1, 0) + 3.0 * P - np.roll(P, 1, 0)
            g = g + smooth * (np.roll(d3, 2, 0) - 3.0 * np.roll(d3, 1, 0) + 3.0 * d3 - np.roll(d3, -1, 0))
        grad = 2.0 * (g * N).sum(1)
        e_new = np.clip(y - step * grad, lo, hi)
        t_new = 0.5 * (1.0 + np.sqrt(1.0 + 4.0 * t * t))
        y = e_new + ((t - 1.0) / t_new) * (e_new - e)
        e, t = e_new, t_new
    return e


def _slope_min(a, d):
    """Largest b <= a with |b[i+1] - b[i]| <= d (periodic): forward/backward min-propagation, twice around."""
    b = a.copy()
    n = len(b)
    for _ in range(2):
        for i in range(1, 2 * n):
            j, p = i % n, (i - 1) % n
            if b[j] > b[p] + d:
                b[j] = b[p] + d
        for i in range(2 * n - 2, -1, -1):
            j, p = i % n, (i + 1) % n
            if b[j] > b[p] + d:
                b[j] = b[p] + d
    return b


def bounds(tr, g, cfg):
    ml, mr = side_margins(tr, cfg["margin_wall"], cfg["margin_open"])
    ml, mr = ml[g["idx"]], mr[g["idx"]]
    m_in = float(cfg.get("margin_in", 0.0) or 0.0)
    if m_in > 0:
        # C11: inside of a corner (apex side, the car does not run wide there) may come closer to an open edge than
        # the outside (exit side, where the car drifts out under power). Walls keep margin_wall.
        mlw, mrw = side_margins(tr, cfg["margin_wall"], -1.0)
        # drivable beyond the edge: open (not a wall) and a curb border or a road-like side strip
        ok = []
        for tag, open_ in (("l", mlw), ("r", mrw)):
            curb = np.asarray(tr["bkind_" + tag]) == parse.B_CURB
            road = np.asarray(tr["kind_" + tag]) == parse.K_ROAD
            ok.append(((open_ < 0) & (curb | road))[g["idx"]])
        mlw, mrw = ok
        kc = g["kc"]
        kt = float(cfg.get("in_k", 0.004))
        ml = np.where((kc > kt) & mlw, np.minimum(ml, m_in), ml)
        mr = np.where((kc < -kt) & mrw, np.minimum(mr, m_in), mr)
    # pit lane zone: dividers / pit walls are not in the side data -> keep away from the pit side
    mp = cfg.get("margin_pit", 0.0)
    zone = surface.pit_zone(tr["name"]) if mp > 0 else None
    if zone is not None:
        inz = np.array([surface.in_zone(s, zone, float(tr["length"])) for s in g["s"]])
        if zone[2] == "left":
            ml = np.where(inz, np.maximum(ml, mp), ml)
        else:
            mr = np.where(inz, np.maximum(mr, mp), mr)
    half = 0.5 * g["width"]
    hi = np.maximum(half - ml, 0.0)
    lo = -np.maximum(half - mr, 0.0)
    slope = cfg.get("bound_slope", 0.03) * g["h"]
    lo, hi = -_slope_min(-lo, slope), _slope_min(hi, slope)
    lane = float(cfg.get("lane", 0.0) or 0.0)
    if lane:       # C21 overtaking lane: +1 keeps the line left of the centre by lane_off, -1 right of it
        off = float(cfg.get("lane_off", 1.5))
        if lane > 0:
            lo = np.maximum(lo, np.minimum(off, hi - 0.2))
        else:
            hi = np.minimum(hi, np.maximum(-off, lo + 0.2))
    return lo, hi


def min_curvature(tr, g, cfg, weights=None, e_init=None):
    """Offsets e on grid g. cfg: margin_wall, margin_open, line_smooth, line_ds (finest step), line_iters."""
    n = g["n"]
    lo, hi = bounds(tr, g, cfg)
    w = np.ones(n) if weights is None else np.asarray(weights, dtype=float)
    e = np.zeros(n) if e_init is None else np.asarray(e_init, dtype=float)
    f0 = int(max(1, round(cfg.get("line_ds", 2.0) / g["h"])))
    for f in (4 * f0, 2 * f0, f0):
        m = n // f
        if m < 8:
            continue
        idx = (np.arange(m) * n) // m
        ends = np.append(idx[1:], n)
        lo_c = np.array([lo[a:b].max() for a, b in zip(idx, ends)])  # tightest bound within the cell
        hi_c = np.array([hi[a:b].min() for a, b in zip(idx, ends)])
        w_c = np.array([w[a:b].mean() for a, b in zip(idx, ends)])
        C = np.stack([g["x"][idx], g["y"][idx]], 1)
        N = np.stack([-np.sin(g["heading"][idx]), np.cos(g["heading"][idx])], 1)
        e_c = _solve(C, N, lo_c, hi_c, e[idx], w_c, cfg.get("line_smooth", 0.0), int(cfg.get("line_iters", 2500)))
        e = np.interp(np.arange(n), np.append(idx, n).astype(float), np.append(e_c, e_c[0]))
    return np.clip(e, lo, hi), lo, hi


def line_xy(g, e):
    return g["x"] - np.sin(g["heading"]) * e, g["y"] + np.cos(g["heading"]) * e


def exact_curvature(g, e):
    """Line curvature k (circle through neighbours, +-2 samples smoothing) and line length seg (i -> i+1)."""
    x, y = line_xy(g, e)
    P = np.stack([x, y], 1)
    a = np.roll(P, 1, 0)
    c = np.roll(P, -1, 0)
    ab = P - a
    bc = c - P
    cross = ab[:, 0] * bc[:, 1] - ab[:, 1] * bc[:, 0]
    la = np.linalg.norm(ab, axis=1)
    lb = np.linalg.norm(bc, axis=1)
    lc = np.linalg.norm(c - a, axis=1)
    k = 2.0 * cross / np.maximum(la * lb * lc, 1e-9)
    ker = np.array([1.0, 2.0, 3.0, 2.0, 1.0]) / 9.0
    kk = np.zeros_like(k)
    for j, wj in zip(range(-2, 3), ker):
        kk += wj * np.roll(k, -j)
    return kk, lb


def load(name):
    return parse.load_track(name)
