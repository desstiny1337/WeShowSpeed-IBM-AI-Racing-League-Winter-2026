"""Map-based pilot (C06-B): follows a pre-computed racing line table (s -> offset, speed), sensor expert as safety
layer and fallback. Runtime: stdlib only (the table is plain JSON lists).

Table (ws_pilot/track/data/<track>.<tag>.line.json, built offline by ws_pilot.track.make_line):
  per centre-line metre s = i*step: e (offset, m, + = left like trackPos), v (m/s), k (line curvature),
  cx, cy, hd (centre line pose). distFromStart is a centre-line distance from the start line, so s = dfs mod L
  (before the first crossing dfs is just below L, which is the same point).

Control:
  steer: pure pursuit on the line point at s + clip(look_t*v, look_min, look_max) (world coordinates from the
         table, car pose = centre(s) + trackPos*w/2 * normal, heading = hd(s) - angle), minus k_e * lateral error,
         plus k_ang * heading error to the line tangent; rate limit as the expert.
  speed: v_scale * min(v(s') for s' in [s, s + v*t_lead]); optionally capped by sens_k * expert sensor target
         (sensors may only LOWER the speed; off by default, see report). Speed loop gains k_acc_m / k_brk_m;
         ABS/TCS, gearbox, stuck/reverse: ExpertDriver (reused, not copied).
  fallback to the pure sensor expert for >= fb_m metres when: |trackPos*w/2 - e(s)| > dev_max (v > v_check),
         |heading error to the line| > ang_max, |trackPos| >= 1, or a damage jump > dmg_jump in one step.
         During fallback only real trouble (not the deviation) extends it; back to the map when within dev_back.
  Without a table (unknown track) MapDriver is exactly ExpertDriver.
C08 (standing start / exits), map mode only:
  launch: the reference line blends from the grid slot to the racing line over launch_d metres (launch_blend);
  traction: throttle ceiling tc integrated from the driven-wheel slip error (target tc_slip during the launch,
         tc_slip_run after it) instead of the expert's high-gain TCS that chatters 0/1 every step;
  gearbox: upshift at up_rpm_m; table speed built with fwd_k x the forward (traction) model, so the car's own
         power / TCS limit the corner exits instead of a lagging tracking of a conservative forward curve.
C11 (slip control, map mode only, every term off by default; see specs/C11-slip-control.md):
  yaw rate from the world heading (table heading - angle); body slip beta = atan(speedY/speedX);
  k_us understeer feed-forward, k_cs countersteer beyond beta0, alpha_f front-slip limiter (wheel angle within
  alpha_f of the front-axle velocity angle), throttle cap from body slip (k_bthr) / outward drift (k_uthr),
  abs_slip_m. Offline: margin_in (line may come closer to curbs on the inside of corners).
"""
import json
import math
import os
from dataclasses import dataclass, asdict, fields

from ws_pilot.expert.driver import ExpertDriver, _clip

DATA_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "track", "data")


@dataclass
class MapParams:
    # ---- offline (table build, ws_pilot.track.make_line) -------------------------------------------------
    margin_wall: float = 1.7    # m, car-centre distance from the asphalt edge next to a wall / near barrier
    margin_open: float = 1.2    # m, same next to grass / sand / run-off
    margin_pit: float = 3.0     # m, pit side in the pit-lane zone (entry..exit segments; dividers not in the data)
    line_smooth: float = 0.0    # weight of the 3rd-difference (curvature-rate) penalty
    line_ds: float = 2.0        # m, optimisation grid
    line_iters: int = 2500      # FISTA iterations per grid level
    opt_iters: int = 2          # minimum-time reweighting rounds (0 = pure minimum curvature)
    opt_pow: float = 1.0        # weight = (v_mean / v)^opt_pow
    mu: float = 2.0             # lateral friction on a reference surface (TORCS surface friction = surf_ref)
    surf_ref: float = 1.1       # surface friction the mu above was calibrated on (corkscrew / forza roads)
    surf_pow: float = 1.0       # mu scales with (surface friction / surf_ref)^surf_pow
    df: float = 0.00165         # aero downforce per mass, 1/m
    a_brake: float = 21.0       # m/s^2
    df_brake: float = 0.00125   # 1/m, aero part of the deceleration
    brake_scale: float = 1.1    # fraction of the braking model used for the braking curve
    comb_min: float = 0.3       # friction ellipse floor
    grade_k: float = 1.0        # weight of gravity along the road (dz/ds) in the braking / traction passes
    zpp_win: float = 11.0       # m, moving-average window of the vertical curvature (crest / dip)
    crest_k: float = 1.5        # crest (z''<0) weight in the normal load
    crest_n: float = 0.3        # minimum normal load on a crest, fraction of g
    dip_a: float = 22.0         # m/s^2, max v^2*z'' in dips (bottoming -> damage)
    dip_back: int = 3           # m behind / ahead of s where a dip limits the speed at s
    dip_fwd: int = 12
    p_mass: float = 516.0       # W/kg, engine power / mass (forward pass only)
    cd: float = 0.0005          # 1/m, aero drag / mass
    a_grip: float = 12.0        # m/s^2, traction limit
    v_max: float = 95.0         # m/s
    fwd_k: float = 5.0          # stored target speed: forward (traction) pass with fwd_k x (p_mass, a_grip) (C08)
    margin_in: float = 0.7      # m, C11: margin on the INSIDE (apex side) of corners |kc| > in_k where a curb or a
                                # road-like strip lies beyond the edge (0 = margin_open everywhere); walls keep margin_wall
    in_k: float = 0.004         # 1/m, centre-line curvature above which a side counts as the inside of a corner
    # ---- runtime --------------------------------------------------------------------------------------------
    v_scale: float = 1.0        # multiplier of the table speed
    t_lead: float = 0.0         # s, speed target = min of the table over the next v*t_lead metres
    look_t: float = 0.4         # s, pure-pursuit look-ahead time
    look_min: float = 8.0       # m
    look_max: float = 45.0      # m
    k_e: float = 0.05           # steer per metre of lateral error to the line (on top of pure pursuit)
    k_ang: float = 0.0          # steer per rad of heading error to the line tangent
    k_acc_m: float = 3.0        # map-mode speed loop: accel per m/s below target (+0.2 offset)
    k_brk_m: float = 0.5        # brake per m/s above target (+0.1 offset beyond brake_dead_m)
    brake_dead_m: float = 0.8   # m/s
    dev_slow: float = 0.7       # m outside of the line in a corner before the slide governor acts
    k_dev: float = 0.0          # speed cut (fraction of current speed) per metre beyond dev_slow
    sens_k: float = 0.0         # >0: speed <= sens_k * sensor-expert target (0 = off)
    dev_max: float = 4.0        # m, line deviation that triggers the sensor fallback
    dev_back: float = 2.0       # m, deviation required to return to the map
    v_check: float = 10.0       # m/s, below this the line deviation is not checked (start / recovery)
    ang_max: float = 0.5        # rad, |heading error to the line tangent| that triggers the fallback
    dmg_jump: float = 30.0      # damage increase (one step) that triggers the fallback
    fb_m: float = 150.0         # m, fallback duration
    brk_full: float = 0.0       # m/s above target from which the brake is fully applied (0 = off)
    ke_lim: float = 0.0         # m, C21: clamp of the lateral error in the k_e term (0 = off)
    off_d: float = 1.0          # m, C21: line deviation tolerated at full speed
    off_k: float = 0.0          # C21: speed cut (fraction of the line speed) per metre beyond off_d (0 = off)
    # ---- traction / launch (C08, map mode only; the sensor expert keeps its own TCS) -------------------------
    tc_slip: float = 0.25       # launch (first launch_d metres): target driven-wheel slip (TORCS tyre peak ~0.2)
    tc_slip_run: float = 0.12   # same after the launch (0 = expert's TCS)
    tc_steer: float = 0.6      # after the launch: target *= 1 - tc_steer*|steer|
    tc_ki: float = 2.0         # integral gain of the throttle ceiling per unit slip error (0 = expert's TCS)
    tc_v0: float = 2.0          # m/s, slip = (v_wheel - v) / max(v, tc_v0)
    launch_look: float = 0.0    # m, minimum pure-pursuit look-ahead during the launch (0 = off)
    launch_d: float = 150.0     # m of travel from the grid counted as the launch
    launch_blend: float = 1.0   # 1: reference line blends from the grid slot to the racing line over launch_d
    up_rpm_m: float = 18600.0   # upshift rpm in map mode (0 = expert's up_rpm); car1-ow1 limiter 18700, power peak ~18000+
    # ---- overtaking lane (C21, offline; 0 = the racing line)
    lane: float = 0.0             # +1 left of the centre, -1 right of it
    lane_off: float = 1.5         # m, closest the lane line may come to the centre line
    # ---- standing start (C16, ported from weshowspeed.py; map mode only, 0 = off)
    launch_slip: float = 0.0      # slip target replacing tc_slip on a standing start
    launch_nodown: float = 0.0    # m, no downshifts before this travel
    launch_clutch: float = 0.0    # clutch value for launch_clutch_t s after the green light
    launch_clutch_t: float = 0.4
    launch_look_min: float = 0.0  # m, pure-pursuit look-ahead minimum before launch_d
    # ---- slip control (C11, map mode only; every term off at 0) -----------------------------------------------
    k_us: float = 0.0           # rad of extra front-wheel angle per m/s^2 of line lateral accel v^2*k (understeer ff)
    t_us: float = 0.0           # s, the curvature of that feed-forward is read v*t_us metres ahead
    beta0: float = 0.0          # rad, body slip angle |atan(vy/vx)| tolerated before the slip terms act
    k_cs: float = 0.0           # countersteer: rad of front-wheel angle per rad of body slip beyond beta0
    k_bthr: float = 0.0         # throttle cut per rad of body slip beyond beta0 (oversteer on power)
    k_uthr: float = 0.0         # throttle cut per m/s of outward drift (line deviation rate) beyond uthr0
    uthr0: float = 0.5          # m/s outward drift tolerated (understeer on power)
    abs_slip_m: float = 0.0     # ABS slip threshold in map mode (0 = expert's abs_slip)
    alpha_f: float = 0.0        # rad, front-slip limiter: |wheel angle - front-axle velocity angle| <= alpha_f (0 = off).
                                # Steering past the tyre peak only scrubs speed; in a slide it turns into countersteer.
    a_front: float = 1.6        # m, CG -> front axle (front-axle lateral velocity = vy + a_front * yaw rate)
    yaw_ema: float = 0.5        # smoothing of the yaw-rate estimate (weight of the new sample)
    alpha_v0: float = 15.0      # m/s, limiter active above this speed (launch / recovery untouched)


OFFLINE = ("margin_wall", "margin_open", "margin_pit", "line_smooth", "line_ds", "line_iters", "opt_iters", "opt_pow", "mu",
           "surf_ref", "surf_pow", "grade_k", "zpp_win", "df",
           "a_brake", "df_brake", "brake_scale", "comb_min", "crest_k", "crest_n", "dip_a", "dip_back", "dip_fwd",
           "p_mass", "cd", "a_grip", "v_max", "fwd_k", "margin_in", "in_k")

# ES search bounds (min, max). Offline ones need a table rebuild per candidate (make_line, ~3 s per track).
BOUNDS = {
    # offline
    "mu": (1.7, 2.4), "brake_scale": (0.8, 1.3), "margin_wall": (1.2, 3.0), "margin_open": (0.8, 2.5),
    "margin_pit": (1.5, 5.0), "surf_pow": (0.0, 1.5), "crest_k": (1.0, 3.0), "dip_a": (12.0, 40.0),
    "df": (0.0, 0.003), "opt_pow": (0.0, 2.0),
    # runtime
    "v_scale": (0.9, 1.08), "t_lead": (0.0, 0.4), "look_t": (0.25, 0.8), "look_min": (5.0, 20.0),
    "look_max": (25.0, 80.0), "k_e": (0.0, 0.15), "k_ang": (0.0, 1.0), "k_acc_m": (0.5, 5.0),
    "k_brk_m": (0.2, 1.5), "brake_dead_m": (0.0, 1.5), "dev_max": (2.5, 6.0), "fb_m": (50.0, 400.0),
    "sens_k": (0.0, 2.0), "dev_slow": (0.2, 2.0), "k_dev": (0.0, 0.2),
    # C08 (launch / traction / exits); fwd_k is offline
    "fwd_k": (1.0, 8.0), "tc_slip": (0.1, 0.4), "tc_slip_run": (0.05, 0.3), "tc_ki": (0.5, 4.0), "tc_steer": (0.0, 1.5),
    "launch_d": (50.0, 400.0), "up_rpm_m": (17000.0, 18650.0),
    # C11 (offline): inside-of-corner margin next to curbs / road-like strips
    "margin_in": (0.4, 1.8),
}

# C11 slip-control gains (map mode, 0 = off). NOT in BOUNDS on purpose: on corkscrew every one of them was neutral or
# slower (specs/C11-slip-control.md), so they would only add noise dimensions to the "auto" ES set. Opt in explicitly:
# map_space.tunable_names([... + list(BOUNDS_SLIP)]) after copying them into BOUNDS.
BOUNDS_SLIP = {
    "k_us": (0.0, 0.003), "k_cs": (0.0, 1.0), "beta0": (0.05, 0.3), "k_bthr": (0.0, 8.0), "k_uthr": (0.0, 1.0),
    "uthr0": (0.2, 2.0), "abs_slip_m": (0.08, 0.25), "alpha_f": (0.15, 0.4),
}


def make_map_params(**kw):
    names = {f.name for f in fields(MapParams)}
    bad = set(kw) - names
    if bad:
        raise KeyError("unknown map params: %s" % sorted(bad))
    return MapParams(**kw)


def line_path(track, tag="v1"):
    return os.path.join(DATA_DIR, "%s.%s.line.json" % (track, tag))


def load_line(track, tag="v1"):
    p = line_path(track, tag)
    if not os.path.isfile(p):
        return None
    with open(p, "r") as f:
        return json.load(f)


class MapDriver(ExpertDriver):
    """ExpertDriver + racing-line table. table=None -> behaves exactly like the sensor expert."""

    def __init__(self, params=None, mparams=None, table=None, **kw):
        self.mp = mparams if mparams is not None else MapParams()
        self.tab = table
        if table is not None:
            self.L = float(table["length"])
            self.step = float(table["step"])
            self.n = len(table["e"])
            self.half = 0.5 * float(table["width"])
        ExpertDriver.__init__(self, params, **kw)
        if self.tac is not None and table is not None and self.tac.geo_map is None:
            from ws_pilot.tactics.tactics import TableGeom
            self.tac.geo_map = TableGeom(table)

    def reset(self):
        ExpertDriver.reset(self)
        self.fb_until = None      # absolute travelled distance until which the fallback is forced
        self.travel = 0.0         # unwrapped distance along the track (for fallback duration)
        self.s_prev = None
        self.dmg_prev = None
        self.n_fb = 0             # number of fallback entries (diagnostics)
        self.tc = 1.0             # traction-control throttle ceiling (map mode, tc_ki > 0)
        self.map_mode = False     # last step drove on the table (gearbox override applies)
        self.e0 = None            # grid offset to the line at the standing start (launch blend)
        self.standing = False     # first packet came at standstill (launch aids on)
        self.slip_cap = 1.0       # C11 throttle factor from body slip / outward drift (map mode)
        self.dev_prev = None
        self.hc_prev = None       # car heading (world) of the previous step -> yaw rate
        self.yaw = 0.0            # rad/s, smoothed

    # ------------------------------------------------------------------ traction / gearbox (map mode)
    def _pedals(self, s, v, v_t, gains=None):
        """Map mode with tc_ki > 0: smooth traction control instead of the expert's TCS / launch cap.
        The expert's TCS cuts the throttle 4/tcs_slip per unit slip (gain ~30) with a one-step plant delay, which
        chatters 0/1 every step at a launch (~6-8 m/s^2 instead of the ~10 the tyres give). Here the throttle is
        capped by a ceiling tc integrated from the slip error (target tc_slip, near the TORCS tyre force peak)."""
        mp = self.mp
        launch = self.travel < mp.launch_d
        if launch:
            target = mp.launch_slip if (self.standing and mp.launch_slip > 0) else mp.tc_slip
        else:
            target = mp.tc_slip_run
        if not launch:  # lateral grip in use on a corner exit -> less longitudinal slip allowed
            target *= max(0.2, 1.0 - mp.tc_steer * min(1.0, abs(self.steer)))
        if gains is None or mp.tc_ki <= 0 or target <= 0:
            self.tc = 1.0
            return ExpertDriver._pedals(self, s, v, v_t, gains)
        p = self.p
        k_acc, k_brk, dead = gains
        err = v_t - v
        accel, brake = 0.0, 0.0
        if err > 0:
            accel = _clip(k_acc * err + 0.2, 0.0, 1.0)
        elif -err > dead:
            brake = _clip(k_brk * (-err - dead) + 0.1, 0.0, 1.0)
            if mp.brk_full > 0 and -err > mp.brk_full:
                brake = 1.0
        w = s.get("wheelSpinVel", [])
        if len(w) == 4:
            wf = 0.5 * (w[0] + w[1]) * p.r_front
            wr = 0.5 * (w[2] + w[3]) * p.r_rear
            if brake > 0 and v > 3.0:  # ABS as the expert (map-mode threshold abs_slip_m if set)
                ab = mp.abs_slip_m if mp.abs_slip_m > 0 else p.abs_slip
                slip_b = (v - min(wf, wr)) / v
                if slip_b > ab:
                    brake *= max(0.0, 1.0 - 4.0 * (slip_b - ab) / ab)
            slip = (wr - v) / max(v, mp.tc_v0)
            self.tc = _clip(self.tc + mp.tc_ki * (target - slip), 0.0, 1.0)
            accel = min(accel, self.tc)
        accel *= self.slip_cap   # C11 (computed in __call__): oversteer / understeer on power -> throttle cap
        accel *= 1.0 - 0.5 * min(1.0, abs(self.steer)) ** 2
        brake *= 1.0 - p.k_fc * min(1.0, abs(self.steer))
        return accel, brake

    def _gearbox(self, s, v, accel=0.0):
        g0 = self.gear
        g = self._gearbox_map(s, v, accel)
        if self.map_mode and self.standing and self.travel < self.mp.launch_nodown and 1 <= g < g0:
            self.gear = g = g0      # rear wheels spinning: no downshift on the rpm dip after an upshift
            self.shift_cnt = 0
        return g

    def _gearbox_map(self, s, v, accel=0.0):
        mp = self.mp
        if not self.map_mode or mp.up_rpm_m <= 0:
            return ExpertDriver._gearbox(self, s, v, accel)
        up = self.p.up_rpm
        self.p.up_rpm = mp.up_rpm_m   # same shift logic, map-mode threshold (restored right after)
        try:
            return ExpertDriver._gearbox(self, s, v, accel)
        finally:
            self.p.up_rpm = up

    # ------------------------------------------------------------------ table access
    def _idx(self, s):
        x = (s % self.L) / self.step
        i = int(x)
        return i % self.n, x - i

    def _at(self, key, s):
        i, f = self._idx(s)
        a = self.tab[key]
        return a[i] + (a[(i + 1) % self.n] - a[i]) * f

    def _pose(self, s):
        i, f = self._idx(s)
        j = (i + 1) % self.n
        cx, cy = self.tab["cx"], self.tab["cy"]
        x = cx[i] + (cx[j] - cx[i]) * f
        y = cy[i] + (cy[j] - cy[i]) * f
        h0, h1 = self.tab["hd"][i], self.tab["hd"][j]
        dh = (h1 - h0 + math.pi) % (2 * math.pi) - math.pi
        return x, y, h0 + dh * f

    def _blend(self, travel):
        """Launch: lateral shift of the reference from the grid slot (e0 at travel 0) to the racing line, fading
        out over launch_d metres (cosine, zero slope at both ends) -> no swerve under full throttle, no dev fallback."""
        if not self.e0 or travel >= self.mp.launch_d:
            return 0.0
        return self.e0 * 0.5 * (1.0 + math.cos(math.pi * max(travel, 0.0) / self.mp.launch_d))

    def _vmin_ahead(self, s, d):
        i, _f = self._idx(s)
        k = int(d / self.step) + 2
        v = self.tab["v"]
        m = v[i]
        for j in range(1, k + 1):
            vj = v[(i + j) % self.n]
            if vj < m:
                m = vj
        return m

    # ------------------------------------------------------------------ main
    def __call__(self, s):
        if self.tab is None:
            return ExpertDriver.__call__(self, s)
        if self.rev_cnt > 0:
            self.map_mode = False
            out = self._reverse(s)
            self.dbg["mode"] = 2
            return out
        mp = self.mp
        v = s["speedX"] / 3.6
        tp = s["trackPos"]
        ang = s["angle"]
        dfs = s.get("distFromStart", 0.0)
        pos = dfs % self.L
        # unwrapped travel for the fallback timer
        if self.s_prev is not None:
            d = pos - self.s_prev
            if d < -0.5 * self.L:
                d += self.L
            elif d > 0.5 * self.L:
                d -= self.L
            self.travel += d
        self.s_prev = pos
        # yaw rate from the world heading of the car (table heading at s minus angle), smoothed (C11)
        hc_now = self._pose(pos)[2] - ang
        if self.hc_prev is not None:
            dh = (hc_now - self.hc_prev + math.pi) % (2 * math.pi) - math.pi
            self.yaw += mp.yaw_ema * (dh / 0.02 - self.yaw)
        self.hc_prev = hc_now

        # sensor plan always runs (keeps the expert's memory warm; used as cap / fallback)
        st_s, vt_s, dist, phi, r_est = self._plan(s)

        if self.e0 is None:
            # grid offset to the line; only for a standing start (a driver attached at speed does not blend)
            self.e0 = tp * self.half - self._at("e", pos) if (v < 5.0 and mp.launch_blend > 0) else 0.0
            self.standing = v < 5.0
        e_ref = self._at("e", pos) + self._blend(self.travel)
        plan = None
        if self.tac is not None:   # C17: opponents (None = nobody of interest -> bit-exact solo behaviour)
            plan = self.tac.step_map(s, pos, self.travel, lambda dx: self._at("e", pos + dx) + self._blend(self.travel + dx))
            if plan is not None:
                e_ref = plan.e_at(0.0, e_ref)
        dev = tp * self.half - e_ref
        dmg = s.get("damage", 0.0)
        jump = self.dmg_prev is not None and dmg - self.dmg_prev > mp.dmg_jump
        self.dmg_prev = dmg
        # heading error w.r.t. the line tangent (line slope de/ds added to the track axis); > 0: tangent to the left
        e_1 = self._at("e", pos + 1.0) + self._blend(self.travel + 1.0)
        if plan is not None:
            e_1 = plan.e_at(1.0, e_1)
        de = e_1 - e_ref
        head_err = ang + math.atan(de)
        hard = abs(head_err) > mp.ang_max or abs(tp) >= 1.0 or jump  # real trouble
        if self.fb_until is None:
            if hard or (abs(dev) > mp.dev_max and v > mp.v_check):
                self.n_fb += 1
                self.fb_until = self.travel + mp.fb_m
        elif hard:  # in fallback only real trouble extends it (the expert's own path deviates from the line)
            self.fb_until = self.travel + mp.fb_m
        if self.fb_until is not None and self.travel >= self.fb_until and abs(dev) < mp.dev_back \
                and abs(head_err) < 0.5 * mp.ang_max:
            self.fb_until = None
        self.map_mode = self.fb_until is None
        if self.fb_until is not None:
            self.dev_prev = None
            if plan is not None:
                vt_s = plan.speed(vt_s)
            return self._finish(s, st_s, vt_s, {"vt": vt_s, "dist": dist, "phi": phi, "R": r_est, "mode": 1,
                                                 "dev": dev})

        # --- pure pursuit on the racing line
        lmin = mp.look_min
        if self.standing and mp.launch_look_min > 0 and self.travel < mp.launch_d:
            lmin = mp.launch_look_min
        ld = _clip(mp.look_t * v, lmin, mp.look_max)
        if mp.launch_look > 0 and self.travel < mp.launch_d:
            # standing start off the line: merge over a long chord instead of a hard swerve under full throttle
            ld = max(ld, mp.launch_look)
        x0, y0, h0 = self._pose(pos)
        e_c = tp * self.half
        px, py = x0 - math.sin(h0) * e_c, y0 + math.cos(h0) * e_c
        hc = h0 - ang  # car heading (angle > 0: track axis left of the car heading)
        s_t = pos + ld
        x1, y1, h1 = self._pose(s_t)
        e_t = self._at("e", s_t) + self._blend(self.travel + ld)
        if plan is not None:
            e_t = plan.e_at(ld, e_t, log=True)
        tx, ty = x1 - math.sin(h1) * e_t - px, y1 + math.cos(h1) * e_t - py
        lx = math.cos(hc) * tx + math.sin(hc) * ty
        ly = -math.sin(hc) * tx + math.cos(hc) * ty
        alpha = math.atan2(ly, lx)
        dd = max(math.hypot(lx, ly), 1.0)
        delta = math.atan2(2.0 * self.p.wheelbase * math.sin(alpha), dd)
        st = (delta + mp.k_ang * head_err) / self.p.steer_lock - mp.k_e * (dev if mp.ke_lim <= 0 else _clip(dev, -mp.ke_lim, mp.ke_lim))

        # --- C11 slip control: understeer feed-forward, countersteer, throttle caps from slip / outward drift
        beta = math.atan2(s.get("speedY", 0.0), max(s["speedX"], 1.0))   # body slip, > 0: velocity left of the nose
        k_ref = self._at("k", pos)
        if mp.k_us > 0:
            k_ff = self._at("k", pos + v * mp.t_us)
            st += mp.k_us * v * v * k_ff / self.p.steer_lock
        b_ex = max(0.0, abs(beta) - mp.beta0)
        if mp.k_cs > 0 and b_ex > 0:
            st += math.copysign(mp.k_cs * b_ex, beta) / self.p.steer_lock
        dev_out = -dev if k_ref > 0 else dev
        drift = 0.0
        if self.dev_prev is not None:
            d_prev_out = -self.dev_prev if k_ref > 0 else self.dev_prev
            drift = (dev_out - d_prev_out) / 0.02 if abs(k_ref) > 0.004 else 0.0
        self.dev_prev = dev
        if mp.alpha_f > 0 and v > mp.alpha_v0:
            vx = s["speedX"] / 3.6
            b_f = math.atan2(s.get("speedY", 0.0) / 3.6 + mp.a_front * self.yaw, max(vx, 1.0))
            lk = self.p.steer_lock
            st = _clip(st, (b_f - mp.alpha_f) / lk, (b_f + mp.alpha_f) / lk)
        cap = 1.0 - mp.k_bthr * b_ex - mp.k_uthr * max(0.0, drift - mp.uthr0)
        self.slip_cap = _clip(cap, 0.0, 1.0)

        # --- speed
        v_t = mp.v_scale * self._vmin_ahead(pos, max(v * mp.t_lead, 0.0))
        if mp.sens_k > 0:
            v_t = min(v_t, mp.sens_k * vt_s)
        # slide governor: drifting to the outside of the line in a corner -> cap below the current speed
        if mp.k_dev > 0 and abs(k_ref) > 0.002 and dev_out > mp.dev_slow:
            v_t = min(v_t, v * (1.0 - mp.k_dev * (dev_out - mp.dev_slow)))
        if plan is not None:
            v_t = plan.speed(v_t)
        if plan is not None and mp.off_k > 0 and abs(dev) > mp.off_d:   # far from the reference line (traffic): slow down until back
            v_t = min(v_t, self._at("v", pos) * max(0.6, 1.0 - mp.off_k * (abs(dev) - mp.off_d)))
        a = self._finish(s, st, v_t, {"vt": v_t, "dist": dist, "phi": phi, "R": r_est, "mode": 0, "dev": dev,
                                       "vs": vt_s, "yaw": self.yaw, "slip_b": beta,
                                       "gains": (mp.k_acc_m, mp.k_brk_m, mp.brake_dead_m)})
        t = s.get("curLapTime", -1.0)
        if self.standing and mp.launch_clutch > 0 and 0.0 < t < mp.launch_clutch_t and self.travel < 100.0:
            a["clutch"] = mp.launch_clutch   # keep the countdown revs instead of dropping to tickover
        return a


def map_params_dict(mp):
    return asdict(mp)


def make_map_driver(track, params=None, mparams=None, tag="v1"):
    """MapDriver for a track; without a table for it -> sensor expert behaviour."""
    return MapDriver(params, mparams, load_line(track, tag))
