"""Sensor-only expert driver for TORCS/SCR (no track map).

Interface: ExpertDriver(params=None)(sensors) -> dict(accel, brake, gear, steer, clutch).
All memory lives in the object (explicit, resettable); same sensor stream -> same actions.
Python 3.9 syntax, stdlib only.

Conventions (SCR): angle>0 = track axis is to the LEFT of car heading; trackPos>0 = left of axis;
steer>0 = left. Range finders: angle<0 = left side, angle>0 = right side (clockwise).
"""
import math
from dataclasses import dataclass, asdict, fields

from ws_pilot.env.scr_client import TRACK_ANGLES

G = 9.81
DT = 0.02  # SCR control step, s


@dataclass
class Params:
    # --- speed model: v_curve = sqrt(mu*g*R / (1 - mu*df*R)), R from sight distance -------------------
    mu: float = 1.95            # effective tyre friction coefficient (car1-ow1 tyres mu=1.6)
    df: float = 0.002           # aero downforce per mass, 1/m (F_down/m = df*v^2)
    geom_a: float = 1.0         # scale of the tangent-angle radius estimate
    geom_c: float = 4.5         # R = L^2 / (geom_c * W); 5.83 = (1+sqrt2)^2 for a car on the centre line
    a_brake: float = 18.0       # usable deceleration, m/s^2 (braking-distance constraint)
    df_brake: float = 0.0012    # aero part of decel: a(v) = a_brake + df_brake*v^2, 1/m
    d_margin: float = 8.0       # safety margin subtracted from sight distance, m
    v_corner_min: float = 14.0  # speed assumed reachable at the end of the visible free distance, m/s
    v_max: float = 95.0         # hard cap, m/s
    grip_margin: float = 0.0    # stability reserve: fraction of tyre grip held back (corner speed^2 and braking)
    k_comb: float = 0.0         # combined slip: braking budget shrinks as sqrt(1-u^2), u = current lateral grip usage
    comb_min: float = 0.3       # lower bound of that braking budget fraction
    geom_e: float = 1.1         # scale of the edge-point radius estimate (0 = off); R = geom_e / max|kappa_i|
    edge_rmin: float = 30.0     # m; only ray endpoints at least this far are used for the edge-point curvature
    width_default: float = 12.0  # track width prior, m (refined online)
    # --- steering (pure pursuit along the free direction) ----------------------------------------------
    wheelbase: float = 2.95     # m
    steer_lock: float = 0.366   # rad (21 deg) -> steer command 1.0
    look_t: float = 0.8         # look-ahead time, s
    look_min: float = 12.0      # m
    look_max: float = 60.0      # m
    group_frac: float = 0.92    # rays within this fraction of the longest one define the free direction
    k_ang: float = 1.5          # heading-error (track axis) feedback added to the pursuit angle
    k_pos: float = 0.15         # trackPos centring gain (steer units per unit trackPos)
    edge_pos: float = 0.75      # beyond |trackPos| this, extra push back to the track
    k_edge: float = 2.0         # extra gain beyond edge_pos
    edge_v: float = 0.7         # drift governor starts beyond this |trackPos| when moving outwards
    k_lat: float = 0.3          # speed cut per unit |trackPos| beyond edge_v (fraction of current speed)
    steer_rate: float = 0.12    # max steer change per step
    # --- longitudinal control -----------------------------------------------------------------------------
    k_acc: float = 0.35         # accel per m/s of speed deficit
    k_brk: float = 0.5          # brake per m/s of speed excess
    brake_dead: float = 0.5     # m/s excess tolerated before braking
    k_fc: float = 0.0           # brake reduction per unit |steer| (friction-circle trail-braking limit)
    abs_slip: float = 0.12      # brake release when wheel slip ratio above this
    tcs_slip: float = 0.10      # accel cut when driven-wheel slip ratio above this
    r_front: float = 0.302      # wheel radius, m
    r_rear: float = 0.315
    # --- gearbox -------------------------------------------------------------------------------------------
    up_rpm: float = 17800.0
    down_rpm: float = 15500.0   # downshift if rpm after downshift would stay below this
    shift_hold: int = 12        # steps between gear changes (anti-hunting)
    # self-calibration (other TORCS builds / cars): rev limiter learned from an rpm plateau at full throttle,
    # gear ratios learned as rpm / driven-wheel spin. Until something is learned the defaults above apply.
    up_frac: float = 0.95       # upshift at up_frac * learned limiter (thresholds only ever scaled down)
    lim_steps: int = 25         # full-throttle steps without speed gain (+-lim_dv) near max rpm = limiter
    lim_dv: float = 0.3         # m/s, speed band of that plateau
    lim_below: float = 0.9      # plateau counts only below lim_below*up_rpm (an aero top-speed plateau near the
                                # normal shift point is not a limiter); limiters above that are not learned
    # --- recovery ------------------------------------------------------------------------------------------
    stuck_steps: int = 50       # throttle applied but no motion for this long -> reverse
    reverse_steps: int = 100    # max reverse duration
    v_reverse: float = 4.0      # m/s reverse speed cap
    align_max: float = 1.0      # rad; beyond this |angle| use the recovery steering
    v_recover: float = 7.0      # m/s target while recovering


# ES search bounds (min, max)
BOUNDS = {
    "mu": (1.0, 2.2), "df": (0.0, 0.004), "geom_c": (3.0, 10.0), "geom_a": (0.3, 3.0), "a_brake": (8.0, 25.0),
    "df_brake": (0.0, 0.004), "d_margin": (0.0, 30.0), "v_corner_min": (8.0, 30.0),
    "look_t": (0.2, 1.2), "look_min": (5.0, 25.0), "look_max": (30.0, 120.0), "group_frac": (0.8, 0.99),
    "k_pos": (0.0, 1.0), "k_ang": (0.0, 1.5), "edge_pos": (0.5, 0.95), "k_edge": (0.0, 5.0), "steer_rate": (0.03, 0.3), "edge_v": (0.3, 0.95), "k_lat": (0.0, 1.0),
    "grip_margin": (0.0, 0.3), "k_comb": (0.0, 1.0), "comb_min": (0.1, 1.0), "geom_e": (0.0, 2.0), "edge_rmin": (15.0, 80.0),
    "k_acc": (0.1, 1.0), "k_brk": (0.03, 0.5), "abs_slip": (0.05, 0.3), "k_fc": (0.0, 0.8), "tcs_slip": (0.05, 0.3),
}

GEAR_RATIOS = (3.9, 2.9, 2.3, 1.87, 1.68, 1.54, 1.46)  # car1-ow1 forward gears 1..7


def _clip(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


class ExpertDriver:
    def __init__(self, params=None, angles=TRACK_ANGLES, tac=None):
        self.p = params if params is not None else Params()
        self.phi = [-math.radians(a) for a in angles]  # ray angle, positive = left
        self.tac = tac   # optional ws_pilot.tactics.Tactics (C17); None = no opponent logic
        self.reset()

    def reset(self):
        self.steer = 0.0
        self.gear = 1
        self.shift_cnt = 0
        self.rpm_max = 0.0       # highest rpm seen
        self.rpm_lim = 0.0       # learned rev limiter (0 = not learned)
        self.plat_ref = 0.0
        self.plat_n = 0
        self.plat_sum = 0.0
        self.ratio = {}          # gear -> [EMA of rpm / rear wheel spin, samples]
        self.width = self.p.width_default
        self.stuck_cnt = 0
        self.rev_cnt = 0
        self.tp_prev = 0.0
        self.dbg = {}
        if getattr(self, "tac", None) is not None:
            self.tac.reset()

    # ------------------------------------------------------------------ geometry
    def _free_direction(self, track):
        """Longest ray and the mean angle of the contiguous group of near-longest rays."""
        n = len(track)
        k = max(range(n), key=lambda i: track[i])
        dmax = track[k]
        thr = self.p.group_frac * dmax
        lo, hi = k, k
        while lo > 0 and track[lo - 1] >= thr:
            lo -= 1
        while hi < n - 1 and track[hi + 1] >= thr:
            hi += 1
        wsum = sum(track[i] for i in range(lo, hi + 1))
        phi = sum(self.phi[i] * track[i] for i in range(lo, hi + 1)) / wsum
        return dmax, phi

    def _edge_curvature(self, track, phi_free, tp, ang):
        """Max |curvature| of the circle through the car's lateral position that passes through a ray endpoint
        on the track edge (car frame aligned with the track axis). Rays left of the free direction are taken to
        hit the left edge (lateral offset e = +d_left), the others the right edge (e = -d_right):
        kappa = 2 (y - e) / (r^2 - e^2)  (positive = bends left). Uses both edges, so S-bends show up too."""
        w = self.width
        dl, dr = 0.5 * (1.0 - tp) * w, 0.5 * (1.0 + tp) * w
        kmax = 0.0
        for i, r in enumerate(track):
            if r < self.p.edge_rmin or r > 195.0 or abs(self.phi[i] - phi_free) < 1e-6:
                continue
            e = dl if self.phi[i] > phi_free else -dr
            th = self.phi[i] - ang
            y = r * math.sin(th)
            den = r * r - e * e
            if den > 1.0:
                k = abs(2.0 * (y - e) / den)
                if k > kmax:
                    kmax = k
        return kmax

    def _update_width(self, s, track):
        # on a straight, aligned with the axis: perpendicular distances of the +-45 deg rays
        if abs(s["angle"]) < 0.05 and abs(s["trackPos"]) < 0.9 and track[9] > 120:
            dl = track[0] * math.sin(math.radians(45) + s["angle"])
            dr = track[-1] * math.sin(math.radians(45) - s["angle"])
            w = dl + dr
            if 6.0 < w < 30.0 and track[0] < 190 and track[-1] < 190:
                self.width += 0.05 * (w - self.width)

    def target_speed(self, dist, alpha, v=0.0, kappa=0.0, r_edge=1e6):
        """alpha = |angle of the free direction| (rad). Three radius estimates, the smallest wins:
        sight distance L of the inner-edge tangent: R = L^2/(geom_c W);  tangent angle: R = W/(2(1-cos a));
        r_edge from the ray endpoints on both edges (see _edge_curvature; catches tightening / S-bends).
        Stability reserve: mu_eff = mu*(1-grip_margin), braking decel scaled by (1-grip_margin).
        v, kappa: current speed and path curvature (lateral grip already in use reduces the braking budget)."""
        p = self.p
        mu = p.mu * (1.0 - p.grip_margin)
        r = max(dist, 1.0) ** 2 / (p.geom_c * self.width)
        if alpha > 0.02:
            r = min(r, p.geom_a * self.width / (2.0 * (1.0 - math.cos(alpha))))
        r = min(r, r_edge)
        den = 1.0 - mu * p.df * r
        v_curve = math.sqrt(mu * G * r / den) if den > 0.05 else p.v_max
        # friction circle: a_lat = v^2*kappa uses u of the grip a_grip = mu*(g + df*v^2); braking gets the rest
        u = min(1.0, v * v * kappa / (mu * (G + p.df * v * v)))
        f = 1.0 - p.k_comb * (1.0 - max(p.comb_min, math.sqrt(1.0 - u * u)))
        a_b = p.a_brake * f * (1.0 - p.grip_margin)
        d = max(dist - p.d_margin, 0.0)
        # braking-distance constraint, decel a(v) = a_brake + c*v^2 (aero):  dv^2/dx = -2(a + c v^2)
        c = p.df_brake
        if c > 1e-6:
            q = a_b / c
            v_brake = math.sqrt((p.v_corner_min ** 2 + q) * math.exp(min(2.0 * c * d, 20.0)) - q)
        else:
            v_brake = math.sqrt(p.v_corner_min ** 2 + 2.0 * a_b * d)
        return min(v_curve, v_brake, p.v_max), r

    # ------------------------------------------------------------------ main
    def __call__(self, s):
        if self.rev_cnt > 0:
            return self._reverse(s)
        st, v_t, dist, phi, r_est = self._plan(s)
        if self.tac is not None:
            st, v_t = self._tactics_sensor(s, st, v_t)
        return self._finish(s, st, v_t, {"vt": v_t, "dist": dist, "phi": phi, "R": r_est})

    def _tactics_sensor(self, s, st, v_t):
        """C17 sensor mode: following cap, side protection and passing through a trackPos target (steer offset)."""
        half = 0.5 * self.width
        plan = self.tac.step_sensor(s, half, v_t)
        if plan is None:
            return st, v_t
        tp = s["trackPos"]
        tgt = plan.tp_tgt if plan.tp_tgt is not None else tp
        lim = tgt
        if plan.lim_hi is not None:
            lim = min(lim, plan.lim_hi / half)
        if plan.lim_lo is not None:
            lim = max(lim, plan.lim_lo / half)
        if lim != tgt:
            self.tac.log_event("lat", tgt * half, lim * half)
        if lim != tp:
            st += self.tac.p.k_tp * (lim - tp)
        return st, plan.speed(v_t)

    def _plan(self, s):
        """Sensor plan: raw steer command (before rate limit) and target speed. Updates tp_prev / width."""
        p = self.p
        track = s["track"]
        v = s["speedX"] / 3.6
        tp = s["trackPos"]
        ang = s["angle"]
        on_track = abs(tp) < 1.0 and track[9] >= 0
        aligned = abs(ang) < p.align_max

        if on_track and aligned:
            self._update_width(s, track)
            dist, phi = self._free_direction(track)
            kappa = abs(math.tan(self.steer * p.steer_lock)) / p.wheelbase  # kinematic path curvature
            r_edge = 1e6
            if p.geom_e > 0:
                ke = self._edge_curvature(track, phi, tp, ang)
                if ke > 1e-6:
                    r_edge = p.geom_e / ke
            v_t, r_est = self.target_speed(dist, abs(phi), v, kappa, r_edge)
            ld = _clip(p.look_t * v, p.look_min, p.look_max)
            ld = min(ld, dist)
            delta = math.atan2(2.0 * p.wheelbase * math.sin(phi), max(ld, 1.0))
            st = (delta + p.k_ang * ang) / p.steer_lock - p.k_pos * tp
            if abs(tp) > p.edge_pos:
                st -= p.k_edge * (tp - math.copysign(p.edge_pos, tp))
            # drift governor: drifting towards an edge near the limit -> cap speed below current speed
            tp_rate = (tp - self.tp_prev) / DT
            if abs(tp) > p.edge_v and tp * tp_rate > 0:
                v_t = min(v_t, v * (1.0 - p.k_lat * (abs(tp) - p.edge_v)))
        else:
            # off track or badly misaligned: rays are useless -> turn to the track axis at low speed
            dist, phi, r_est = 0.0, 0.0, 0.0
            v_t = p.v_recover
            st = (ang - 0.5 * _clip(tp, -1.0, 1.0) * (1.0 if abs(ang) < 1.0 else 0.0)) / p.steer_lock
        self.tp_prev = tp
        return st, v_t, dist, phi, r_est

    def _finish(self, s, st, v_t, dbg):
        """Steer rate limit, pedals (ABS/TCS), gearbox, stuck detector. dbg: extra debug fields."""
        p = self.p
        v = s["speedX"] / 3.6
        st = _clip(st, -1.0, 1.0)
        st = _clip(st, self.steer - p.steer_rate, self.steer + p.steer_rate)
        self.steer = st

        accel, brake = self._pedals(s, v, v_t, dbg.get("gains"))
        gear = self._gearbox(s, v, accel)

        # stuck detector: trying to go forward but not moving -> reverse
        # (not during the start countdown: curLapTime < 0 and the server reports neutral, the car is held)
        if v < 1.0 and accel > 0.1 and s.get("curLapTime", 1.0) > 0.0 and s.get("gear", 1) >= 1:
            self.stuck_cnt += 1
        else:
            self.stuck_cnt = 0
        if self.stuck_cnt > p.stuck_steps:
            self.stuck_cnt = 0
            self.rev_cnt = p.reverse_steps
        self.dbg = dict(dbg)
        self.dbg.pop("gains", None)
        self.dbg["W"] = self.width
        self.dbg["lim"] = self.rpm_lim
        return {"accel": accel, "brake": brake, "gear": gear, "steer": st, "clutch": 0.0}

    def _pedals(self, s, v, v_t, gains=None):
        """gains = (k_acc, k_brk, brake_dead) overrides the speed-loop gains (map driver); ABS/TCS unchanged."""
        p = self.p
        k_acc, k_brk, dead = (p.k_acc, p.k_brk, p.brake_dead) if gains is None else gains
        err = v_t - v
        accel, brake = 0.0, 0.0
        if err > 0:
            accel = _clip(k_acc * err + 0.2, 0.0, 1.0)
        elif -err > dead:
            brake = _clip(k_brk * (-err - dead) + 0.1, 0.0, 1.0)
        w = s.get("wheelSpinVel", [0.0, 0.0, 0.0, 0.0])
        if v > 3.0 and len(w) == 4:
            wf = 0.5 * (w[0] + w[1]) * p.r_front
            wr = 0.5 * (w[2] + w[3]) * p.r_rear
            if brake > 0:  # ABS: release proportionally to excess slip of the slowest axle
                slip = (v - min(wf, wr)) / v
                if slip > p.abs_slip:
                    brake *= max(0.0, 1.0 - 4.0 * (slip - p.abs_slip) / p.abs_slip)
            if accel > 0:  # TCS on driven (rear) wheels
                slip = (wr - v) / v
                if slip > p.tcs_slip:
                    accel *= max(0.0, 1.0 - 4.0 * (slip - p.tcs_slip) / p.tcs_slip)
        elif accel > 0 and len(w) == 4 and v <= 3.0:
            accel = min(accel, 0.6)  # launch
        # friction circle: less throttle / brake while steering hard
        accel *= 1.0 - 0.5 * min(1.0, abs(self.steer)) ** 2
        brake *= 1.0 - p.k_fc * min(1.0, abs(self.steer))
        return accel, brake

    def _learn_engine(self, s, v, accel):
        """Online estimates of the rev limiter and of the per-gear ratio (rpm per rad/s of driven wheels).
        Limiter: throttle wide open below top gear, yet speed does not grow for lim_steps steps while rpm is
        near the highest in-gear rpm seen (a limiter bounces rpm by a few %, so speed is the robust signal)."""
        p = self.p
        rpm, g = s["rpm"], self.gear
        if self.shift_cnt > 0 or g < 1 or v < 5.0 or int(s.get("gear", g)) != g:
            self.plat_n = 0
            return
        self.rpm_max = max(self.rpm_max, rpm)  # in gear and moving only (neutral revs excluded)
        w = s.get("wheelSpinVel", [])
        if len(w) == 4:
            wr = 0.5 * (w[2] + w[3])
            if wr > 1.0 and abs(wr * p.r_rear - v) < 0.03 * v:  # no wheelspin / lock: rpm tracks wheels
                e = self.ratio.setdefault(g, [rpm / wr, 0])
                e[0] += 0.05 * (rpm / wr - e[0])
                e[1] += 1
        if accel >= 0.95 and g < len(GEAR_RATIOS) and 0.9 * self.rpm_max <= rpm < p.lim_below * p.up_rpm:
            if self.plat_n == 0:
                self.plat_ref, self.plat_sum = v, 0.0
            self.plat_n += 1
            self.plat_sum += rpm
            if abs(v - self.plat_ref) > p.lim_dv:
                self.plat_n = 0
            elif self.plat_n >= p.lim_steps:
                self.rpm_lim = self.plat_sum / self.plat_n
                self.plat_n = 0
        else:
            self.plat_n = 0

    def _ratio_down(self, g):
        """rpm multiplier after a downshift g -> g-1 (learned if both gears were observed enough)."""
        a, b = self.ratio.get(g - 1), self.ratio.get(g)
        if a and b and a[1] >= 20 and b[1] >= 20:
            return a[0] / b[0]
        return GEAR_RATIOS[g - 2] / GEAR_RATIOS[g - 1]

    def _gearbox(self, s, v, accel=0.0):
        p = self.p
        rpm = s["rpm"]
        g = self.gear
        self._learn_engine(s, v, accel)
        if self.shift_cnt > 0:
            self.shift_cnt -= 1
            return g
        k = 1.0
        if self.rpm_lim > 0:
            k = min(1.0, p.up_frac * self.rpm_lim / p.up_rpm)
        if g < 1:
            g = 1
        if g < len(GEAR_RATIOS) and rpm > k * p.up_rpm:
            g += 1
        elif g > 1 and rpm * self._ratio_down(g) < k * p.down_rpm:
            g -= 1
        if g != self.gear:
            self.shift_cnt = p.shift_hold
        self.gear = g
        return g

    def _reverse(self, s):
        self.rev_cnt -= 1
        ang = s["angle"]
        tp = s["trackPos"]
        # backing up: steering acts mirrored; turn the nose towards the track axis
        st = _clip(-(ang - 0.3 * tp) / self.p.steer_lock, -1.0, 1.0)
        self.steer = st
        self.gear = -1
        if self.rev_cnt == 0 or (abs(ang) < 0.5 and self.rev_cnt < self.p.reverse_steps - 40):
            self.rev_cnt = 0
            self.gear = 1
        v = -s["speedX"] / 3.6
        accel = 0.4 if v < self.p.v_reverse else 0.0
        brake = 0.3 if v > self.p.v_reverse + 2.0 else 0.0
        self.dbg = {"vt": -1, "dist": 0, "phi": 0, "R": 0, "W": self.width}
        return {"accel": accel, "brake": brake, "gear": -1, "steer": st, "clutch": 0.0}


def params_dict(p):
    return asdict(p)


def make_params(**kw):
    names = {f.name for f in fields(Params)}
    bad = set(kw) - names
    if bad:
        raise KeyError("unknown params: %s" % sorted(bad))
    return Params(**kw)
