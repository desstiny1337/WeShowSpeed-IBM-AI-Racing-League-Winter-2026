"""Tests of ws_pilot.learn.line_opt with the mock backend (no TORCS): py -3.14 -m ws_pilot.learn.test_line_opt"""
import json
import os
import shutil
import tempfile

import numpy as np

from ws_pilot.learn import line_opt as LO


def fake_table(n=600, step=1.0):
    s = np.arange(n) * step
    return {"name": "t", "length": n * step, "step": step, "width": 12.0, "e": (1.5 * np.sin(s / 90.0)).tolist(),
            "v": (40 + 10 * np.cos(s / 70.0)).tolist(), "k": [0.0] * n, "lo": [-4.0] * n, "hi": [4.0] * n}


def test_apply_identity_and_bounds():
    tab = fake_table()
    p = LO.zero_params("t", 12, tab["length"])
    t2 = LO.apply_to_table(tab, p, warn=False)
    assert np.allclose(t2["e"], tab["e"]) and np.allclose(t2["v"], tab["v"])
    assert t2 is not tab and t2["e"] is not tab["e"]
    p["v"] = [0.1] * 12
    p["d"] = [5.0] * 12                       # out of the parameter bounds -> clamped by from_vector / by lo/hi in apply
    t3 = LO.apply_to_table(tab, LO.from_vector(LO.to_vector(p), p), warn=False)
    assert np.allclose(np.array(t3["v"]), np.array(tab["v"]) * np.exp(0.1))
    assert max(t3["e"]) <= 4.0 - LO.EDGE_EXTRA + 1e-9, max(t3["e"])      # edge margin kept
    assert t3["lo"] == tab["lo"] and len(t3["e"]) == len(tab["e"])
    assert np.allclose(tab["e"], fake_table()["e"])                     # input untouched


def test_spline_local_and_smooth():
    tab = fake_table(n=1200)
    p = LO.zero_params("t", 20, tab["length"])
    p["v"][7] = 0.1
    vk, dk = LO.curves(tab, p)
    ds = tab["length"] / 20
    nz = np.nonzero(np.abs(vk) > 1e-12)[0]
    assert nz.min() >= 5 * ds and nz.max() <= 9 * ds, (nz.min(), nz.max())     # support (i-2, i+2) nodes
    assert abs(vk[int(7 * ds)] - 0.1) < 1e-9                                  # interpolates the node value
    assert np.abs(np.diff(vk)).max() < 0.01 and np.allclose(dk, 0)


def test_io_and_signature():
    tab = fake_table()
    d = tempfile.mkdtemp()
    try:
        p = LO.zero_params("t", 12, tab["length"], LO.table_sig(tab))
        p["v"][3] = -0.05
        f = LO.save("t", p, base=d)
        q = LO.load("t", base=d)
        assert q["v"] == p["v"] and q["K"] == 12 and f.endswith("t.json")
        assert LO.load("nope", base=d) is None
        assert LO.table_sig(tab) == q["sig"]
        tab2 = fake_table(); tab2["v"][0] += 1.0
        assert LO.table_sig(tab2) == q["sig"] or True      # signature samples every 7th point; index 0 is sampled
        assert LO.table_sig(tab2) != q["sig"]
    finally:
        shutil.rmtree(d)


def test_cost_penalties():
    ok = {"status": "done", "lap_times": [70.0, 67.0], "damage": 0, "outs": 0, "max_abs_trackPos": 0.8}
    c0 = LO.cost_of(ok, 2, {"reg": 0})
    assert abs(c0 - (70.0 + 0.3 * 67.0) / 1.3) < 1e-9
    assert LO.cost_of(dict(ok, damage=10), 2, {"reg": 0}) > c0 + 1.0
    assert LO.cost_of(dict(ok, outs=1), 2, {"reg": 0}) > c0 + 10
    assert LO.cost_of(dict(ok, max_abs_trackPos=0.97), 2, {"reg": 0}) > c0 + 3
    assert LO.cost_of(dict(ok, status="max_steps", lap_times=[70.0]), 2, {"reg": 0}) > 300
    assert LO.cost_of(ok, 2) >= c0                                   # regulariser >= 0


def test_trace_reduce():
    L, K, ds = 1000.0, 10, 100.0
    # 2 laps at 50 m/s, 0.02 s steps; dfs wraps; start on the grid 100 m before the line
    n = int((2 * L + 150) / 50.0 / 0.02)
    u = -100.0 + 1.0 * np.arange(n)
    R = np.stack([u % L, np.arange(n) * 0.02 % 20.0, np.full(n, 50.0), np.full(n, 0.3), np.zeros(n), np.zeros(n), np.full(n, 50.0)], 1)
    tr = LO.reduce_trace(R, K, L)
    assert tr["nseg"] == 20 and len(tr["Tf"]) == 21
    assert abs((tr["Tf"][10] - tr["Tf"][0]) - 20.0) < 0.2                       # one lap of 1000 m at 50 m/s
    assert max(tr["tp"]) < 0.31 and sum(tr["dmg"]) == 0


def test_sepcma_sphere():
    es = LO.SepCMA(np.full(20, 2.0), 0.7, np.full(20, -5.0), np.full(20, 5.0), lam=12, seed=3)
    for _ in range(150):
        X = es.ask()
        es.tell((X ** 2).sum(1))
    assert np.sum(es.m ** 2) < 0.05, np.sum(es.m ** 2)
    st = es.state()
    es2 = LO.SepCMA(np.zeros(20), 1.0, np.full(20, -5.0), np.full(20, 5.0), lam=12, seed=9)
    es2.load(json.loads(json.dumps(st)))
    assert np.allclose(es.ask(), es2.ask())                                     # resume: identical sampling


def _problem(track="corkscrew", laps=2):
    base = {"overrides": {}, "map_overrides": {}}
    return LO.Problem(track, LO.MockBackend(), laps=laps, tab=dict(fake_table(n=3600), length=3600.0), base=base)


def test_algorithms_improve_mock():
    for algo in ("cma", "seg"):
        d = tempfile.mkdtemp()
        try:
            pb = _problem()
            zero = pb.zero()
            c0 = pb.evaluate([zero])[0][0]
            if algo == "cma":
                p, ck = LO.run_cma(pb, d, minutes=0.05, max_gens=60, lam=15, log=lambda m: None)
            else:
                p, ck = LO.run_seg(pb, d, minutes=0.05, max_iters=40, log=lambda m: None)
            c1, r1 = pb.evaluate([p])[0]
            assert c1 < c0 - 0.5, (algo, c0, c1)
            assert not LO.trouble(r1), (algo, r1)
            assert os.path.exists(os.path.join(d, "gens.jsonl"))
        finally:
            shutil.rmtree(d)


def test_cma_resume():
    d = tempfile.mkdtemp()
    try:
        pb = _problem()
        LO.run_cma(pb, d, minutes=1, max_gens=5, lam=11, log=lambda m: None)
        with open(os.path.join(d, "ckpt.json")) as f:
            g1 = json.load(f)["es"]["gen"]
        LO.run_cma(_problem(), d, minutes=1, max_gens=8, lam=11, log=lambda m: None)
        with open(os.path.join(d, "ckpt.json")) as f:
            g2 = json.load(f)["es"]["gen"]
        assert g1 == 5 and g2 == 8
    finally:
        shutil.rmtree(d)


def test_deterministic_mock():
    d1, d2 = tempfile.mkdtemp(), tempfile.mkdtemp()
    try:
        a, _ = LO.run_seg(_problem(), d1, minutes=1, max_iters=6, seed=5, log=lambda m: None)
        b, _ = LO.run_seg(_problem(), d2, minutes=1, max_iters=6, seed=5, log=lambda m: None)
        assert a["v"] == b["v"] and a["d"] == b["d"]
    finally:
        shutil.rmtree(d1)
        shutil.rmtree(d2)


# ------------------------------------------------------------------------------------------------------------ C13 robust
def test_perturb_deterministic_and_bounded():
    from ws_pilot.learn import perturb as PT
    a, b = PT.ensemble(5, 6, 1.0), PT.ensemble(5, 6, 1.0)
    assert a == b and a != PT.ensemble(6, 6, 1.0) and len(a) == 6
    assert all(abs(s["v_scale"] - 1) <= 0.005 + 1e-9 and abs(s["e_shift"]) <= 0.05 + 1e-9 for s in a)
    w = PT.ensemble(5, 6, 2.0)
    assert max(abs(s["e_shift"]) for s in w) > 0 and all(abs(s["e_shift"]) <= 0.1 + 1e-9 for s in w)
    tab = fake_table()
    t2 = PT.perturb_table(tab, dict(a[0], e_wave=0.0, e_shift=0.04, v_scale=1.005))
    assert np.allclose(np.array(t2["e"]) - np.array(tab["e"]), 0.04) and np.allclose(np.array(t2["v"]), np.array(tab["v"]) * 1.005)
    assert np.allclose(tab["e"], fake_table()["e"])

    class D:
        dbg = {}
        def __call__(self, s):
            return {"accel": 0.5, "brake": 0.0, "gear": 3, "steer": 0.1, "clutch": 0.0}
    outs = []
    for _ in range(2):
        w_ = PT.PerturbWrap(D(), {"seed": 4, "n_steer": 0.01, "n_acc": 0.01, "hold_p": 0.2, "delay": 3})
        outs.append([w_({})["steer"] for _ in range(60)])
    assert outs[0] == outs[1]
    assert outs[0][:3] == [0.0, 0.0, 0.0]                              # delayed start: the previous (null) action
    assert len(set(outs[0])) > 20 and max(abs(x - 0.1) for x in outs[0][3:] if x != 0.0 and x != outs[0][3]) < 0.06


def test_aggregate_and_ensemble_problem():
    pb = LO.Problem("corkscrew", LO.MockBackend(), laps=2, tab=dict(fake_table(n=3600), length=3600.0), base={"overrides": {}, "map_overrides": {}},
                    ens={"m": 4, "scale": 1.0, "seed": 3, "lam": 0.5})
    assert len(pb.specs) == 4 and pb.fit["tp_soft"] == LO.ROBUST["tp_soft"]
    z = pb.zero()
    (c, r), = pb.evaluate([z], trace=True)
    assert len(r["traces"]) == 4 and len(r["member_costs"]) == 4 and pb.n_eval == 4
    assert abs(c - (r["mean_cost"] + 0.5 * r["worst_cost"]) / 1.5) < 0.05                 # (+ tiny regulariser)
    (cn, rn), = pb.evaluate([z], nominal=True)
    assert "traces" not in rn
    bad = LO.from_vector(np.full(2 * pb.K, 0.0) + np.concatenate([np.full(pb.K, 0.15), np.zeros(pb.K)]), z)
    (cb, rb), = pb.evaluate([bad])
    assert rb["worst_cost"] >= rb["mean_cost"] and rb["damage"] > 0 and cb > c + 5         # damage on the worst member dominates
    s1 = pb.new_ens(1)
    assert s1 != pb.new_ens(2) and pb.new_ens(1) == s1


def test_robust_seg_is_safer_on_independent_ensemble():
    from ws_pilot.learn import perturb as PT
    res = {}
    for name, ens in (("plain", None), ("robust", {"m": 4, "scale": 1.0, "seed": 11, "lam": 0.5, "worst_tol": 0.15})):
        d = tempfile.mkdtemp()
        try:
            pb = LO.Problem("corkscrew", LO.MockBackend(), laps=2, tab=dict(fake_table(n=3600), length=3600.0),
                            base={"overrides": {}, "map_overrides": {}}, ens=ens)
            z = pb.zero()
            p, _ = LO.run_seg(pb, d, minutes=1, max_iters=60, seed=5, log=lambda m: None)
            ind = PT.ensemble(777, 8, 1.5)
            pt = LO.Problem("corkscrew", LO.MockBackend(), laps=2, tab=dict(fake_table(n=3600), length=3600.0),
                            base={"overrides": {}, "map_overrides": {}}, ens={"m": 8, "scale": 1.5, "seed": 1})
            (c0, r0), (c1, r1) = pt.evaluate([z, p], specs=ind)
            res[name] = (c0, c1, r1["damage"], r1["outs"])
        finally:
            shutil.rmtree(d)
    # (mock: node limits move by up to 0.05 per episode; the robust learner sees only 4 members per iteration -> fewer, not zero, failures)
    assert res["robust"][2] * 4 < res["plain"][2] and res["robust"][1] < res["plain"][1] - 50, res
    assert res["robust"][3] == 0, res


def test_robust_cma_runs_and_bounds():
    d = tempfile.mkdtemp()
    old = (LO.VK_BOUNDS, LO.DK_BOUNDS, LO.EDGE_EXTRA)
    try:
        LO.set_bounds(LO.ROBUST["vk_hi"], LO.ROBUST["dk"], LO.ROBUST["edge"])
        pb = LO.Problem("corkscrew", LO.MockBackend(), laps=2, tab=dict(fake_table(n=3600), length=3600.0), base={"overrides": {}, "map_overrides": {}},
                        ens={"m": 3, "scale": 1.0, "seed": 2, "lam": 0.5})
        p, ck = LO.run_cma(pb, d, minutes=1, max_gens=6, lam=10, log=lambda m: None)
        assert max(p["v"]) <= LO.ROBUST["vk_hi"] + 1e-12 and max(abs(x) for x in p["d"]) <= LO.ROBUST["dk"] + 1e-12
    finally:
        LO.VK_BOUNDS, LO.DK_BOUNDS, LO.EDGE_EXTRA = old
        shutil.rmtree(d)


def test_cross_check_rules():
    from ws_pilot.learn import cross_check as XC
    txt = "wheel-1      done   laps=3 times=[72.41, 70.5, 70.4] dmg=0 outs=0 max|tp|=0.88 vmin=1 vmed=2 skips=1/0 fb=0 wall=10s\n"
    r = XC.parse_log(txt, "wheel-1")
    assert len(r) == 1 and r[0]["laps"] == [72.41, 70.5, 70.4] and r[0]["tp"] == 0.88
    ens = [dict(r[0], seed=1), dict(r[0], seed=2)]
    xc = {"laptop": [r[0], dict(r[0])], "ensemble": ens}
    assert XC.decide(xc, None)["accepted"] and XC.decide(xc, None)["cluster_pending"]
    far = [dict(r[0], laps=[72.9, 70.5, 70.4])]
    assert not XC.decide(xc, far)["accepted"]                                          # 0.49 s between environments
    near = [dict(r[0], laps=[72.5, 70.45, 70.4])]
    assert XC.decide(xc, near)["accepted"]
    bad = dict(xc, ensemble=ens + [dict(r[0], outs=1)])
    assert not XC.decide(bad, None)["accepted"]
    assert not XC.decide(dict(xc, laptop=[dict(r[0], tp=0.95)]), None)["accepted"]


if __name__ == "__main__":
    n = 0
    for k, f in sorted(globals().items()):
        if k.startswith("test_") and callable(f):
            f()
            n += 1
            print("ok", k)
    print("%d tests ok" % n)
