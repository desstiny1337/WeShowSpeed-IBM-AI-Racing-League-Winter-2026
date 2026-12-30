"""Unit tests for the C17 tracker / tactics (stdlib only).  python -m unittest ws_pilot.tactics.test_tactics"""
import math
import unittest

from ws_pilot.tactics.tracker import Tracker, AxisFrame, MapFrame, sector_bearing, sector_of
from ws_pilot.tactics.tactics import Tactics, TableGeom, Shift, FREE


def sensor(cars, me):
    """SCR opponents[36] as in scr_server ObstacleSensors: per sector the nearest car centre (200 = none).
    me / cars: (x, y, yaw) world poses."""
    out = [200.0] * 36
    for (x, y, _h) in cars:
        dx, dy = x - me[0], y - me[1]
        d = math.hypot(dx, dy)
        if d >= 200.0:
            continue
        car_angle = me[2] - math.atan2(dy, dx)
        car_angle = (car_angle + math.pi) % (2 * math.pi) - math.pi
        i = int(math.floor((180.0 + math.degrees(car_angle)) / 10.0))
        i = min(max(i, 0), 35)
        out[i] = min(out[i], d)
    return out


def circle_table(R=200.0, width=12.0, step=1.0):
    """Line table of a circular track (counter-clockwise -> left turn), line = centre."""
    L = 2 * math.pi * R
    n = int(L / step)
    step = L / n
    cx, cy, hd = [], [], []
    for i in range(n):
        a = i * step / R
        cx.append(R * math.sin(a))
        cy.append(R - R * math.cos(a))
        hd.append(a)
    return {"length": L, "step": step, "width": width, "e": [0.0] * n, "v": [40.0] * n, "k": [1.0 / R] * n,
            "cx": cx, "cy": cy, "hd": hd, "lo": [-4.8] * n, "hi": [4.8] * n}


def circ_pose(R, s, e):
    """World pose of a point at centre-line s, lateral e (left > 0) on circle_table(R)."""
    a = s / R
    x, y = R * math.sin(a), R - R * math.cos(a)
    return x - math.sin(a) * e, y + math.cos(a) * e, a


class TestSectors(unittest.TestCase):
    def test_bearing_convention(self):
        me = (0.0, 0.0, 0.0)
        s = sensor([(20.0, 0.3, 0.0)], me)          # ahead, slightly left -> sector 17
        self.assertEqual(s.index(min(s)), 17)
        s = sensor([(20.0, -0.3, 0.0)], me)         # ahead, slightly right -> sector 18
        self.assertEqual(s.index(min(s)), 18)
        s = sensor([(0.0, 5.0, 0.0)], me)           # left -> sector 9
        self.assertEqual(s.index(min(s)), 9)
        s = sensor([(-10.0, 0.1, 0.0)], me)         # behind -> sector 35 or 0
        self.assertIn(s.index(min(s)), (0, 35))
        for i in range(36):
            self.assertEqual(sector_of(sector_bearing(i)), i)

    def test_axis_frame(self):
        # car rotated by +0.1 rad w.r.t. the track axis (SCR angle = -0.1), opponent 30 m ahead on the axis
        ang = -0.1
        me = (0.0, 0.0, 0.1)
        ops = sensor([(30.0, 0.0, 0.0)], me)
        m = Tracker.measure(ops, AxisFrame(0.0, ang))
        self.assertEqual(len(m), 1)
        ds, lo, hi, r, d, th = m[0]
        self.assertAlmostEqual(ds, 30.0, delta=0.2)
        self.assertTrue(lo - 1e-9 <= 0.0 <= hi + 1e-9)
        self.assertLess(hi - lo, 2 * 30 * math.sin(math.radians(5)) + 0.1)

    def test_map_frame_curved(self):
        R = 150.0
        geo = TableGeom(circle_table(R))
        s_me, e_me = 100.0, 1.0
        for (ds, eo) in ((25.0, -2.0), (60.0, 3.0), (-15.0, 0.0), (3.0, 3.5)):
            me = circ_pose(R, s_me, e_me)
            op = circ_pose(R, s_me + ds, eo)
            ops = sensor([op], (me[0], me[1], me[2] + 0.05))   # car yawed 0.05 left of the track axis
            fr = MapFrame(geo, s_me, e_me, -0.05)
            m = Tracker.measure(ops, fr)
            mds, lo, hi, r, d, th = m[0]
            tol = d * math.sin(math.radians(5)) + 0.05
            self.assertAlmostEqual(mds, ds, delta=tol)
            self.assertTrue(lo - 0.05 <= eo <= hi + 0.05, (ds, eo, lo, hi))


class TestTracker(unittest.TestCase):
    def run_two(self, v_me, v_a, v_b, steps=200):
        """Straight road; we at e=0, car A ahead on the left, car B ahead on the right, constant speeds."""
        tr = Tracker()
        x_me, xa, xb = 0.0, 40.0, 25.0
        ea, eb = 2.0, -2.5
        ids = None
        for k in range(steps):
            ops = sensor([(xa - x_me, ea, 0.0), (xb - x_me, eb, 0.0)], (0.0, 0.0, 0.0))
            m = Tracker.measure(ops, AxisFrame(0.0, 0.0))
            opps = tr.update(m, x_me, 0.02, v_me)
            cur = sorted((o.id for o in opps))
            if ids is None:
                ids = cur
            self.assertEqual(cur, ids, "track identity must stay stable")
            x_me += v_me * 0.02
            xa += v_a * 0.02
            xb += v_b * 0.02
        return tr, x_me, xa, xb, ea, eb

    def test_association_and_velocity(self):
        tr, x_me, xa, xb, ea, eb = self.run_two(50.0, 45.0, 48.0)
        self.assertEqual(len(tr.opps), 2)
        for o in tr.opps:
            truth = (xa, ea, 45.0) if o.e > 0 else (xb, eb, 48.0)
            self.assertAlmostEqual(o.x, truth[0] - 0.02 * truth[2], delta=0.6)
            self.assertAlmostEqual(o.v, truth[2], delta=0.7)
            self.assertTrue(o.e_lo - 0.05 <= truth[1] <= o.e_hi + 0.05)

    def test_occlusion_coast(self):
        """Car B hidden behind car A in the same sector keeps its track for a while (coasting)."""
        tr = Tracker(miss_max=50)
        m = Tracker.measure(sensor([(20.0, 0.0, 0.0), (40.0, 0.2, 0.0)], (0, 0, 0)), AxisFrame(0.0, 0.0))
        self.assertEqual(len(m), 2)   # different sectors (17 / 18)
        tr.update(m, 0.0, 0.02, 0.0)
        for _k in range(10):
            m = Tracker.measure(sensor([(20.0, 0.0, 0.0), (40.0, 0.01, 0.0)], (0, 0, 0)), AxisFrame(0.0, 0.0))
            tr.update(m, 0.0, 0.02, 0.0)
        self.assertEqual(len(tr.opps), 2)


class TestShift(unittest.TestCase):
    def test_continuity(self):
        sh = Shift(0.0, 50.0, 0.0, 3.0, 0.0)
        x = 20.0
        v0, s0 = sh.val(x), sh.slope(x)
        sh2 = Shift(x, 60.0, v0, -1.0, s0)
        self.assertAlmostEqual(sh2.val(x), v0, places=9)
        self.assertAlmostEqual(sh2.slope(x), s0, places=9)
        self.assertAlmostEqual(sh2.val(x + 60.0), -1.0, places=9)
        self.assertAlmostEqual(sh2.slope(x + 60.0 - 1e-9), 0.0, places=6)
        # numerical derivative matches
        h = 1e-4
        self.assertAlmostEqual((sh2.val(x + 10 + h) - sh2.val(x + 10 - h)) / (2 * h), sh2.slope(x + 10), places=5)
        self.assertAlmostEqual((sh2.slope(x + 10 + h) - sh2.slope(x + 10 - h)) / (2 * h), sh2.curv(x + 10), places=4)


class TestTactics(unittest.TestCase):
    def obs(self, s, e, ops, v=40.0, t=1.0):
        return {"trackPos": e / 6.0, "angle": 0.0, "speedX": v * 3.6, "distFromStart": s, "curLapTime": t,
                "opponents": ops}

    def test_transparent_without_opponents(self):
        tab = circle_table(300.0)
        tac = Tactics(table=tab)
        for k in range(50):
            p = tac.step_map(self.obs(10.0 + k * 0.8, 0.0, [200.0] * 36, t=0.02 * k), 10.0 + k * 0.8, k * 0.8,
                             lambda dx: 0.0)
            self.assertIsNone(p)
        self.assertEqual(tac.mode, FREE)

    def test_follow_cap(self):
        """Slow car straight ahead in our lane -> speed capped near its speed, no crash in a 1-D simulation."""
        R = 1e5
        tab = circle_table(R)
        tac = Tactics(table=tab)
        tac.p.engage_d = 0.0   # no pass attempt: pure following
        x_me, v_me, x_o, v_o = 0.0, 50.0, 60.0, 30.0
        gmin = 1e9
        for k in range(1500):
            me = circ_pose(R, x_me, 0.0)
            op = circ_pose(R, x_o, 0.0)
            ops = sensor([op], me)
            p = tac.step_map(self.obs(x_me, 0.0, ops, v_me, 0.02 * k), x_me, x_me, lambda dx: 0.0)
            v_t = 80.0 if p is None else p.speed(80.0)
            a = max(-20.0, min(8.0, 3.0 * (v_t - v_me)))
            v_me = max(0.0, v_me + a * 0.02)
            x_me += v_me * 0.02
            x_o += v_o * 0.02
            gmin = min(gmin, x_o - x_me - 4.8)
        self.assertGreater(gmin, 1.0)
        self.assertAlmostEqual(v_me, v_o, delta=2.0)

    def test_side_protection(self):
        tab = circle_table(1e5)
        tac = Tactics(table=tab)
        me = circ_pose(1e5, 100.0, 0.0)
        op = circ_pose(1e5, 101.0, 2.5)       # beside, 2.5 m to the left
        ops = sensor([op], me)
        p = None
        for k in range(5):
            p = tac.step_map(self.obs(100.0, 0.0, ops, 40.0, 0.02 * k), 100.0, 0.0, lambda dx: 0.0)
        self.assertIsNotNone(p)
        self.assertIsNotNone(p.lim_hi)
        self.assertLess(p.e_at(20.0, 3.0), 0.0)   # a target to the left is not allowed


if __name__ == "__main__":
    unittest.main()
