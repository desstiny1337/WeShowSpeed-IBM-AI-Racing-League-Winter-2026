"""Offline speed profile on a racing line (C06-B). numpy (offline only).

Point-mass model, per 1 m sample of the centre line (index i <-> distFromStart s = i*step):
  mu = cfg mu * (surface friction / surf_ref)^surf_pow  per sample (track XML surfaces, see surface.py)
  normal load / mass   n(v) = g + df*v^2 + v^2*z''_eff     (z'' = d2z/ds2; crests z''<0 scaled by crest_k for
                       the lateral / braking grip; the lift-off limit below uses the physical z'')
  lateral limit        v^2*|k| <= mu*n(v)             ->  v^2 <= mu*g / (|k| - mu*df - mu*z''_eff)
  crest (lift-off)     g + (df + z'')*v^2 >= crest_n*g
  dip (bottoming)      v^2*z''_dip <= dip_a          (z''_dip = max of z'' over [-dip_back, +dip_fwd] m)
  braking (backward)   dv^2/dl = -2*brake_scale*(a_brake + df_brake*v^2)*f_comb*(mu_i/mu)*load_crest
  traction (forward)   dv^2/dl =  2*(min(P/(m v), a_grip)*f_comb - cd*v^2 - g*grade)   (braking: + g*grade)
  f_comb = max(comb_min, sqrt(1 - (v^2|k|/(mu n))^2))   (friction ellipse)
Both passes run over two laps so that the closed loop is consistent at s=0.
"""
import numpy as np

G = 9.81


def zpp_of(z, step=1.0, win=1):
    """Vertical curvature d2z/ds2, moving average over win samples (steps of a few cm at piece joins are bumps
    for a 3 m wheelbase, not crests)."""
    z = np.asarray(z, dtype=float)
    zpp = (np.roll(z, -1) - 2.0 * z + np.roll(z, 1)) / (step * step)
    win = max(int(win), 1)
    if win > 1:
        acc = np.zeros_like(zpp)
        for j in range(-(win // 2), win - win // 2):
            acc += np.roll(zpp, -j)
        zpp = acc / win
    return zpp


def window_max(a, back, fwd):
    out = a.copy()
    for j in range(-back, fwd + 1):
        out = np.maximum(out, np.roll(a, -j))
    return out


def corner_limit(k, zpp, cfg, mu=None):
    mu = cfg["mu"] if mu is None else mu
    df = cfg["df"]
    ze = np.where(zpp < 0, zpp * cfg["crest_k"], zpp)
    den = np.abs(k) - mu * df - mu * ze
    v2 = np.where(den > 1e-6, mu * G / np.maximum(den, 1e-6), cfg["v_max"] ** 2)
    # crest: g + (df + ze) v^2 >= crest_n g
    c = -(df + zpp)  # physical lift-off (crest_k only weights the lateral grip loss)
    v2c = np.where(c > 1e-6, (1.0 - cfg["crest_n"]) * G / np.maximum(c, 1e-6), cfg["v_max"] ** 2)
    zd = window_max(np.maximum(zpp, 0.0), int(cfg["dip_back"]), int(cfg["dip_fwd"]))
    v2d = np.where(zd > 1e-6, cfg["dip_a"] / np.maximum(zd, 1e-6), cfg["v_max"] ** 2)
    v2 = np.minimum(np.minimum(v2, v2c), np.minimum(v2d, cfg["v_max"] ** 2))
    return np.sqrt(v2)


def _fcomb(v, k, zpp, cfg, mu):
    n = G + (cfg["df"] + min(zpp, 0.0) * cfg["crest_k"] + max(zpp, 0.0)) * v * v
    u = v * v * abs(k) / max(mu * n, 1e-6)
    return max(cfg["comb_min"], np.sqrt(max(0.0, 1.0 - u * u)))


def profile(k, seg, zpp, cfg, mu=None, grade=None):
    """k: line curvature, seg: line length i->i+1, zpp: vertical curvature, mu: per-sample friction (default
    cfg mu everywhere), grade: dz/ds (gravity along the road: uphill helps braking, costs traction).
    Returns v (m/s), lap time (s)."""
    n = len(k)
    if mu is None:
        mu = np.full(n, cfg["mu"])
    gg = np.zeros(n) if grade is None else G * np.asarray(grade, dtype=float) * cfg.get("grade_k", 1.0)
    vlim = corner_limit(k, zpp, cfg, mu)
    v = vlim.copy()
    a_b, c_b, bs = cfg["a_brake"], cfg["df_brake"], cfg["brake_scale"]
    # backward (braking) over two laps
    for it in range(2 * n):
        i = (n - 1 - it) % n
        j = (i + 1) % n
        vj = v[j]
        # crest: less normal load -> less braking grip (crest_k weighted, never more than on flat road)
        load = 1.0
        if zpp[j] < 0:
            n0 = G + cfg["df"] * vj * vj
            load = max(0.2, (n0 + cfg["crest_k"] * zpp[j] * vj * vj) / n0)
        dec = bs * (a_b + c_b * vj * vj) * _fcomb(vj, k[j], zpp[j], cfg, mu[j]) * (mu[j] / cfg["mu"]) * load + gg[i]
        vi = np.sqrt(vj * vj + 2.0 * max(dec, 1.0) * seg[i])
        if vi < v[i]:
            v[i] = vi
    # forward (traction) over two laps
    pm, cd, ag = cfg["p_mass"], cfg["cd"], cfg["a_grip"]
    for it in range(2 * n):
        i = it % n
        j = (i + 1) % n
        vi = max(v[i], 1.0)
        acc = min(pm / vi, ag) * _fcomb(vi, k[i], zpp[i], cfg, mu[i]) - cd * vi * vi - gg[i]
        vj = np.sqrt(max(vi * vi + 2.0 * max(acc, 0.0) * seg[i], 0.0))
        if vj < v[j]:
            v[j] = vj
    lap = float(np.sum(seg / np.maximum(0.5 * (v + np.roll(v, -1)), 1.0)))
    return v, lap
