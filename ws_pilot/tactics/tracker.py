"""Opponent tracker (C17) for the SCR `opponents` sensor. Python 3.9, stdlib only, deterministic.

Sensor (specs/C15-opponents-recon.md): opponents[i], i = 0..35, distance between car CENTRES (m, 200 = nothing),
nearest car per 10-degree sector; sector i = floor((180 + car_angle) / 10), car_angle = yaw - atan2(dy, dx), so the
bearing of the other car in our car frame (left > 0) lies in (170 - 10 i, 180 - 10 i] degrees, centre 175 - 10 i.
i < 18: left side, sector 0: straight behind, boundary 17/18: straight ahead.

Track frame: s along the centre line (unwrapped "travel" coordinate x), e lateral (m, + = left, like trackPos * w/2).
  map mode  : world pose of our car from the line table (centre(s) + e * normal, heading hd(s) - angle); the
              opponent's world point is projected back onto the centre line (Newton on the table).
  sensor mode: flat approximation, our heading relative to the track axis is -angle.
Filters per opponent:
  s: constant-velocity Kalman filter (x_o, v_o) in the unwrapped travel coordinate; measurement noise from the
     sector width (uniform +-5 deg -> sigma = d * 0.0504 * |sin(bearing to the axis)|).
  e: set-membership interval [e_lo, e_hi]: grows by lat_v * dt per step (plus the line shape shift in map mode),
     is intersected with every measured interval (arc of +-5 deg at distance d); empty -> reset to the measurement.
     Guaranteed to contain the true position as long as the lateral speed bound holds -> conservative overlap tests.
Association: greedy nearest neighbour in normalised (s, e) distance with gates; unmatched tracks coast (hidden
behind a closer car in the same sector) and are dropped after miss_max steps.
"""
import math

SECTOR_HALF = math.radians(5.0)
SIG_SECT = math.radians(10.0) / math.sqrt(12.0)   # std of a uniform +-5 deg bearing error


def sector_bearing(i):
    """Centre bearing (rad, car frame, left > 0) of opponents sector i."""
    return math.radians(175.0 - 10.0 * i)


def sector_of(rel_bearing):
    """Inverse (for tests / simulation): sector index of a car at bearing rel_bearing (rad, car frame, left > 0)."""
    car_angle = -math.degrees(rel_bearing)
    car_angle = (car_angle + 180.0) % 360.0 - 180.0
    i = int(math.floor((180.0 + car_angle) / 10.0))
    return min(max(i, 0), 35)


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class AxisFrame:
    """Sensor mode: flat track frame around our car (no map). e_c = our lateral offset, ang = SCR angle."""

    def __init__(self, e_c, ang):
        self.e_c = e_c
        self.ang = ang

    def to_track(self, d, th):
        """-> (ds, e, rel): along / lateral offset and the bearing relative to the local track axis."""
        a = th - self.ang
        return d * math.cos(a), self.e_c + d * math.sin(a), a


class MapFrame:
    """Map mode: geo has pose(s) -> (x, y, heading) of the centre line (s wraps inside geo)."""

    def __init__(self, geo, pos, e_c, ang):
        self.geo = geo
        self.pos = pos
        x0, y0, h0 = geo.pose(pos)
        self.px = x0 - math.sin(h0) * e_c
        self.py = y0 + math.cos(h0) * e_c
        self.hc = h0 - ang
        self.e_c = e_c
        self.ang = ang

    def to_track(self, d, th):
        a = self.hc + th
        qx = self.px + d * math.cos(a)
        qy = self.py + d * math.sin(a)
        rel = th - self.ang
        so = self.pos + d * math.cos(rel)   # flat guess, then Newton on the centre line
        e = 0.0
        h = 0.0
        for _k in range(6):
            cx, cy, h = self.geo.pose(so)
            dx, dy = qx - cx, qy - cy
            along = dx * math.cos(h) + dy * math.sin(h)
            e = -dx * math.sin(h) + dy * math.cos(h)
            so += along
            if abs(along) < 1e-3:
                break
        return so - self.pos, e, _wrap(a - h)


class Opp:
    __slots__ = ("id", "x", "v", "p11", "p12", "p22", "e_lo", "e_hi", "age", "miss", "d", "th", "seen")

    def __init__(self, oid, x, v, r, e_lo, e_hi, d, th):
        self.id = oid
        self.x = x            # unwrapped travel coordinate of the opponent (same axis as ours)
        self.v = v            # along-track speed (centre-line metres per second)
        self.p11 = r
        self.p12 = 0.0
        self.p22 = 10.0 ** 2
        self.e_lo = e_lo
        self.e_hi = e_hi
        self.age = 1
        self.miss = 0
        self.d = d            # last measured centre distance
        self.th = th          # last measured bearing (sector centre, car frame)
        self.seen = True      # measured in this step

    @property
    def e(self):
        return 0.5 * (self.e_lo + self.e_hi)

    @property
    def e_unc(self):
        return 0.5 * (self.e_hi - self.e_lo)

    @property
    def v_sd(self):
        return math.sqrt(max(self.p22, 0.0))


class Tracker:
    def __init__(self, acc_sd=10.0, lat_v=3.0, miss_max=50, gate_s=4.0, gate_e=2.5, gate_k=0.12, r_min=0.05,
                 e_floor=0.15):
        self.acc_sd = acc_sd      # m/s^2, process noise of the along-track filter
        self.lat_v = lat_v        # m/s, lateral speed bound w.r.t. the predicted line (interval growth)
        self.miss_max = miss_max  # steps a track coasts without a measurement
        self.gate_s = gate_s      # association gates: gate + gate_k * d  (m)
        self.gate_e = gate_e
        self.gate_k = gate_k
        self.r_min = r_min        # m, floor of the along-track measurement std
        self.e_floor = e_floor    # m, minimum half-width of the lateral interval
        self.reset()

    def reset(self):
        self.opps = []
        self.next_id = 1
        self.n_meas = 0
        self.n_reset = 0

    # ------------------------------------------------------------------ measurements
    @staticmethod
    def measure(opponents, frame, d_max=199.0, e_max=None):
        """-> list of (ds, e_lo, e_hi, r_s, d, th): along-track offset (sector centre), lateral interval of the
        sector arc (half-width d sin 5 deg projected on the local track normal), along-track measurement variance,
        distance, bearing. e_max: projections farther than this from the centre line are dropped (another branch
        of the track close in the world, or a car far off the track)."""
        out = []
        sh = math.sin(SECTOR_HALF)
        for i, d in enumerate(opponents):
            if d >= d_max or d <= 0.0:
                continue
            th = sector_bearing(i)
            ds, e, rel = frame.to_track(d, th)
            if e_max is not None and abs(e) > e_max:
                continue
            w = d * sh
            hw = w * abs(math.cos(rel)) + 0.05
            r = (w * math.sin(rel)) ** 2 / 3.0
            out.append((ds, e - hw, e + hw, r, d, th))
        return out

    # ------------------------------------------------------------------ update
    def update(self, meas, x_us, dt, v_us, line_e=None):
        """meas: Tracker.measure output; x_us: our unwrapped travel; v_us: our along-track speed (init of new
        tracks); line_e(dx) -> table line offset at our position + dx (map mode, None: flat). Returns opps."""
        q = self.acc_sd ** 2
        dt2 = dt * dt
        for o in self.opps:   # predict
            ds_old = o.x - x_us
            o.x += o.v * dt
            o.p11 += dt * (2.0 * o.p12 + dt * o.p22) + q * dt2 * dt2 / 4.0
            o.p12 += dt * o.p22 + q * dt2 * dt / 2.0
            o.p22 += q * dt2
            grow = self.lat_v * dt
            if line_e is not None:
                sh = line_e(o.x - x_us) - line_e(ds_old)
                if abs(sh) < 1.0:
                    o.e_lo += sh
                    o.e_hi += sh
            o.e_lo -= grow
            o.e_hi += grow
            o.seen = False
        # association: all candidate pairs within the gates, cheapest first
        pairs = []
        for j, (ds, lo, hi, r, d, th) in enumerate(meas):
            em = 0.5 * (lo + hi)
            gs = self.gate_s + self.gate_k * d
            ge = self.gate_e + self.gate_k * d
            for k, o in enumerate(self.opps):
                es = (o.x - x_us) - ds
                if abs(es) > gs:
                    continue
                ee = 0.0
                if em < o.e_lo:
                    ee = o.e_lo - em
                elif em > o.e_hi:
                    ee = em - o.e_hi
                if ee > ge:
                    continue
                pairs.append(((es / gs) ** 2 + (ee / ge) ** 2, j, k))
        pairs.sort()
        used_m, used_o = set(), set()
        for _c, j, k in pairs:
            if j in used_m or k in used_o:
                continue
            used_m.add(j)
            used_o.add(k)
            self._correct(self.opps[k], meas[j], x_us)
        for j, m in enumerate(meas):
            if j in used_m:
                continue
            ds, lo, hi, r, d, th = m
            o = Opp(self.next_id, x_us + ds, v_us, max(r, self.r_min ** 2), lo, hi, d, th)
            self._floor(o)
            self.next_id += 1
            self.opps.append(o)
        keep = []
        for o in self.opps:
            if not o.seen and o.age > 1:
                o.miss += 1
            if o.miss <= self.miss_max and abs(o.x - x_us) < 210.0:
                keep.append(o)
        self.opps = keep
        self.n_meas = len(meas)
        return self.opps

    def _floor(self, o):
        if o.e_hi - o.e_lo < 2.0 * self.e_floor:
            c = 0.5 * (o.e_lo + o.e_hi)
            o.e_lo, o.e_hi = c - self.e_floor, c + self.e_floor

    def _correct(self, o, m, x_us):
        ds, lo, hi, r, d, th = m
        r = max(r, self.r_min ** 2)
        z = x_us + ds
        y = z - o.x
        s = o.p11 + r
        k1 = o.p11 / s
        k2 = o.p12 / s
        o.x += k1 * y
        o.v += k2 * y
        p11, p12, p22 = o.p11, o.p12, o.p22
        o.p11 = (1.0 - k1) * p11
        o.p12 = (1.0 - k1) * p12
        o.p22 = p22 - k2 * p12
        nlo, nhi = max(o.e_lo, lo), min(o.e_hi, hi)
        if nlo > nhi:   # bound violated (lateral speed above lat_v): trust the measurement
            nlo, nhi = lo, hi
            self.n_reset += 1
        o.e_lo, o.e_hi = nlo, nhi
        self._floor(o)
        o.d = d
        o.th = th
        o.age += 1
        o.miss = 0
        o.seen = True
