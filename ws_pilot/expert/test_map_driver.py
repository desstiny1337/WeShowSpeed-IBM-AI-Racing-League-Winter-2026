"""Offline checks of the map driver (no TORCS): python -m ws_pilot.expert.test_map_driver"""
import math

from ws_pilot.expert.driver import ExpertDriver
from ws_pilot.expert.map_driver import MapDriver, load_line


def _sensors(dfs, tp=0.0, ang=0.0, v=150.0, t=10.0):
    return {"angle": ang, "trackPos": tp, "speedX": v, "speedY": 0.0, "rpm": 12000.0, "gear": 5.0,
            "track": [50.0 + i for i in range(19)], "distFromStart": dfs, "curLapTime": t, "damage": 0.0,
            "wheelSpinVel": [v / 3.6 / 0.302] * 2 + [v / 3.6 / 0.315] * 2}


def main():
    tab = load_line("corkscrew")
    assert tab is not None, "build the table first: py -3.14 -m ws_pilot.track.make_line --tracks corkscrew"
    L = tab["length"]
    # same stream -> same actions (determinism), table wraps at the start line
    hw = 0.5 * tab["width"]

    def on_line(dfs):
        return tab["e"][int(dfs / tab["step"]) % len(tab["e"])] / hw
    stream = [_sensors((L - 30.0 + 2.0 * i) % L, tp=on_line((L - 30.0 + 2.0 * i) % L) + 0.02 * math.sin(i / 7.0),
                       t=10 + 0.02 * i) for i in range(60)]
    d1, d2 = MapDriver(table=tab), MapDriver(table=tab)
    a1 = [d1(s) for s in stream]
    a2 = [d2(s) for s in stream]
    assert a1 == a2
    d3 = MapDriver(table=tab)
    for s in stream:
        out = d3(s)
        assert -1.0 <= out["steer"] <= 1.0 and 0.0 <= out["accel"] <= 1.0 and 0.0 <= out["brake"] <= 1.0
    assert d3.dbg["mode"] == 0, d3.dbg
    # no table -> identical to the sensor expert
    e, m = ExpertDriver(), MapDriver(table=None)
    for s in stream:
        assert e(s) == m(s)
    # far off the line -> fallback (mode 1)
    d4 = MapDriver(table=tab)
    d4(_sensors(100.0, tp=0.95, ang=0.0, v=150.0))
    assert d4.dbg["mode"] in (0, 1)
    d4(_sensors(101.0, tp=0.99, ang=0.9, v=150.0))
    assert d4.dbg["mode"] == 1, d4.dbg
    # C08 standing start: grid slot off the line -> blended reference (no deviation fallback), slip-capped throttle
    dfs0 = L - 10.0
    tp0 = on_line(dfs0) + 3.0 / hw      # 3 m off the racing line
    d5 = MapDriver(table=tab)
    v, x = 0.0, dfs0
    for i in range(150):
        s = _sensors(x % L, tp=tp0, v=v * 3.6, t=-1.0 + 0.02 * i)
        if s["curLapTime"] > 0:   # rear wheels spin 40 % faster than the car
            s["wheelSpinVel"] = [v / 0.302] * 2 + [(1.4 * v + 1.0) / 0.315] * 2
        out = d5(s)
        assert d5.dbg["mode"] == 0, d5.dbg
        if i == 0:
            assert abs(d5.dbg["dev"]) < 0.3, d5.dbg
        if s["curLapTime"] > 0:
            v += 0.2
            x += v * 0.02
    assert out["accel"] < 0.5, out   # throttle ceiling pulled down by the excess slip
    assert abs(d5.e0 - 3.0) < 0.2 and d5._blend(d5.mp.launch_d) == 0.0
    d6 = MapDriver(table=tab)        # attached at speed: no blend
    d6(_sensors(100.0, tp=0.5, v=150.0))
    assert d6.e0 == 0.0
    # C11 slip control: off by default; a sliding car (body slip 0.3 rad) gets countersteer / less throttle
    from ws_pilot.expert.map_driver import MapParams
    slide = [dict(s, speedY=-0.3 * s["speedX"]) for s in stream]
    d7, d8 = MapDriver(table=tab), MapDriver(mparams=MapParams(k_cs=1.0, beta0=0.1, k_bthr=5.0), table=tab)
    for s in slide:
        o7, o8 = d7(s), d8(s)
    assert o8["steer"] < o7["steer"] and o8["accel"] <= o7["accel"], (o7, o8)
    d9 = MapDriver(mparams=MapParams(alpha_f=0.15), table=tab)
    for s in slide:
        o9 = d9(s)   # body slip -0.3 rad -> wheel angle pulled towards the velocity (countersteer)
    assert o9["steer"] < 0.0 and o9["steer"] < o7["steer"], (o7, o9)
    # C11 margin_in: the inside bound of corners next to curbs is wider than with margin_open everywhere
    import numpy as np
    from ws_pilot.track import line as LN, parse
    tr = parse.load_track("corkscrew")
    g = LN.grid(tr, 1.0)
    cfg = dict(margin_wall=1.9, margin_open=1.8, margin_pit=2.2)
    lo0, hi0 = LN.bounds(tr, g, dict(cfg, margin_in=0.0))
    lo1, hi1 = LN.bounds(tr, g, dict(cfg, margin_in=0.7))
    assert np.all(hi1 >= hi0 - 1e-9) and np.all(lo1 <= lo0 + 1e-9) and (hi1 - hi0).max() > 0.5 and (lo0 - lo1).max() > 1.0
    print("ok")


if __name__ == "__main__":
    main()
