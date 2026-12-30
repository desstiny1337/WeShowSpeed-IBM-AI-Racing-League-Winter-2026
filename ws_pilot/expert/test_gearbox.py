"""Logic test of the self-calibrating gearbox on a toy straight-line car (NOT TORCS physics).

Two 'builds': default (limiter 18700 rpm, car1-ow1 Windows ratios) and a cluster-like one (limiter 9600 rpm,
other ratios). The expert must upshift on both and reach high speed. python -m ws_pilot.expert.test_gearbox
"""
from ws_pilot.expert.driver import ExpertDriver, GEAR_RATIOS

R_WHEEL = 0.315


def drive(limiter, ratios, final=4.5, steps=3000, power=400e3, mass=700.0, cd=0.6):
    d = ExpertDriver()
    v, gear = 0.0, 1
    track = [200.0] * 19
    for _ in range(steps):
        wspin = v / R_WHEEL
        rpm = max(1000.0, wspin * ratios[gear - 1] * final * 60 / (2 * 3.14159))
        s = {"track": track, "speedX": v * 3.6, "speedY": 0.0, "trackPos": 0.0, "angle": 0.0, "rpm": rpm,
             "gear": gear, "wheelSpinVel": [wspin] * 4, "damage": 0.0}
        a = d(s)
        gear = max(1, a["gear"])
        f = 0.0 if rpm >= limiter else a["accel"] * min(8000.0, power / max(v, 1.0))
        v = max(0.0, v + 0.02 * (f - cd * v * v - 1.0 * a["brake"] * 10000.0) / mass)
    return v * 3.6, gear, d.rpm_lim


if __name__ == "__main__":
    win = drive(18700.0, GEAR_RATIOS)
    ws_ratios = tuple(r * 1.3 for r in GEAR_RATIOS)
    clu = drive(9600.0, ws_ratios)  # without learning: stuck in 1st at ~50 km/h (toy top in 7th ~133)
    print("default build: v=%.0f km/h gear=%d learned_lim=%.0f" % win)
    print("cluster-like : v=%.0f km/h gear=%d learned_lim=%.0f" % clu)
    assert win[1] >= 4 and win[2] == 0.0, "default build must not learn a limiter"
    assert clu[1] >= 6 and clu[0] > 120 and 9000 < clu[2] <= 9600 * 1.03, "cluster build must learn the limiter and upshift"
    print("OK")
