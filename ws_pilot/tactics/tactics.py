"""C17 opponent tactics: safety filter (following / side protection) + overtaking by a local lateral detour of the
reference line around the car ahead. Python 3.9, stdlib only, deterministic; all memory lives in the Tactics object.

Interface (the driver stays the owner of the control law):
  map mode   : plan = tac.step_map(s, pos, travel, eref)               (MapDriver, every step before steering)
  sensor mode: plan = tac.step_sensor(s, half, v_t)                    (ExpertDriver)
  plan is None when no opponent is in the zone of interest and no detour is active -> the driver acts exactly as
  without tactics (bit-exact invariant). Otherwise:
    plan.e_at(dx, e_base)  -> reference offset at pos + dx (detour + side-protection limits applied)
    plan.speed(v_t)        -> min(v_t, following cap, detour-path cap); logs proposed vs executed when it binds
    plan.tp_tgt            -> sensor mode: target trackPos while passing (None = expert's own centring)

Safety filter (priority over everything):
  longitudinal (RSS-like): for every opponent ahead whose lateral interval overlaps our planned path where we would
     reach it: v^2/(2 a_us) + rho v <= gap - d0 + v_o^2/(2 a_o)  (we can always stop behind it even if it brakes
     at a_o); below d0: v <= v_o - k_gap * shortfall. Gap and speeds along the centre line, converted to our metric
     speed (inside of a corner the same speed is a higher s-rate).
  lateral: an opponent beside us (|ds| < len_side, clearly to one side) -> reference kept >= lat_keep away from
     its lateral interval; no room for that (track edge) -> drop behind it (speed <= its speed - dv_sq).
  possibly spun / stopped car (slow while we are much faster): lateral extent of half a car length.
Overtaking (FREE -> FOLLOW -> COMMIT_L/R -> ALONGSIDE -> RETURN -> FREE; ABORT):
  the detour is a bump b(s) in our travel coordinate: rises (cosine) before the point x1 where we would reach the
  car, is 1 until x2 where we are ret_gap ahead of it, falls after; x1, x2 from the closing speed. Inside the bump
  the reference goes to the car's lateral interval + sep_pass on the chosen side (conservative over two hypotheses:
  the car keeps its lateral position / runs parallel to our line), clamped to the line bounds lo/hi - edge_m.
  The detour only ever moves away from the car (where our line is already beyond the target it is kept).
  Side: feasible = room >= sep_min between the bound and o's edge, o drifting towards us at lat_pred over t_feas,
  no car alongside o in that lane, and the detour speed cap above o's speed + dv_gain; most room wins (+side_bonus
  for the inside). Abort: the side stays infeasible for t_inf (not alongside), or no 2 m gain for t_commit.
  Speed on the detour: curvature k/(1 - k d) + d'' (finite differences), grip mu_t (g + df v^2), braking a_brk_t.
"""
import math
from dataclasses import dataclass, asdict, fields

from ws_pilot.tactics.tracker import Tracker, MapFrame, AxisFrame

G = 9.81
DT = 0.02
CAR_LEN = 4.8     # car1-ow1 length, m
CAR_W = 2.4       # car1-ow1 full width, m (body 1.8)

FREE, FOLLOW, COMMIT_L, COMMIT_R, ALONGSIDE, RETURN, ABORT = ("FREE", "FOLLOW", "COMMIT_L", "COMMIT_R", "ALONGSIDE",
                                                             "RETURN", "ABORT")


@dataclass
class TacParams:
    # ---- zone of interest / tracker
    d_int: float = 150.0      # m ahead (centre-line) that matters; nothing in [-d_back, d_int] -> transparent
    d_back: float = 8.0       # m behind (side protection only)
    acc_sd: float = 10.0      # m/s^2, tracker process noise (along track)
    lat_v: float = 0.8        # m/s, tracker lateral speed bound w.r.t. the predicted lateral motion
    lat_line: int = 1         # 1: lateral prediction follows the shape of the table line (map mode), 0: constant
    e_off: float = 5.0        # m beyond the track half-width: farther projections are ignored (other branch)
    # ---- longitudinal safety filter
    lat_m: float = 0.5        # m, lateral margin on top of the car width for the overlap test
    unc_k: float = 0.0        # extra lateral uncertainty per metre of distance
    d0: float = 4.0           # m, bumper gap kept at standstill
    rho: float = 0.15         # s, reaction time of the RSS envelope
    a_us: float = 16.0        # m/s^2, our braking assumed by the envelope
    a_o: float = 18.0         # m/s^2, the car ahead may brake this hard
    k_gap: float = 1.0        # 1/s, speed cut per metre below d0
    k_vsd: float = 1.0        # opponent speed taken as v_o - k_vsd * std(v_o)
    t_c_max: float = 2.0      # s, horizon of the "where do we reach it" overlap test
    t_now: float = 0.5        # s, within gap < d0 + t_now * v our current lateral position is tested as well
    t_now_sh: float = 0.0     # s, same while a detour is planned (the plan is checked at the catch point)
    # ---- side protection
    len_side: float = 6.5     # m, |ds| below which a car counts as beside us
    lat_keep: float = 2.8     # m, minimum centre-to-centre lateral distance to a car beside us
    gap_b: float = 0.5        # m, a car fully behind us counts as beside only if its gap to our tail is below
    t_back: float = 1.0       #    gap_b + its closing speed * t_back
    dv_sq: float = 2.0        # m/s, squeezed (no room to keep lat_keep): speed <= its speed - dv_sq
    v_spin: float = 12.0      # m/s, an opponent slower than this while we are dv_spin faster counts as
    dv_spin: float = 6.0      #      possibly spun (wider lateral extent)
    # ---- overtaking
    engage_d: float = 35.0    # m, consider a pass when the car ahead is closer
    dv_gain: float = 1.0      # m/s, the detour cap must exceed the opponent speed by this to commit
    dv_pass: float = 1.0      # m/s, want to pass: closing faster than this or the following cap binds
    sep_pass: float = 3.2     # m, lateral centre distance aimed at while passing (from the opponent interval)
    sep_min: float = 2.8      # m, below this room a side is infeasible
    t_feas: float = 1.0       # s, look-ahead of the room check along the opponent's path
    lat_pred: float = 1.5     # m/s, the opponent may drift this fast towards our side (its line is unknown)
    hyp_par: int = 0          # 1: also the hypothesis "opponent runs parallel to our line" for the detour target
    edge_m: float = 0.4       # m, the detour stays this much inside the table line bounds lo/hi
    t_tr: float = 1.6         # s, ramp length of the detour (x our speed) ...
    tr_min: float = 25.0      # m
    tr_max: float = 80.0      # m
    a_tr: float = 3.0         # m/s^2, ... at least long enough for this peak lateral acceleration of the ramp
    ret_gap: float = 4.0      # m, bumper margin ahead of the passed car before the detour ends
    clos_min: float = 1.5     # m/s, closing speed floor for the detour length
    pass_hor: float = 300.0   # m, longest detour
    lat_rate: float = 2.5     # m/s, rate limit of the detour target (the opponent interval jumps with sectors)
    lp_x: float = 0.15        # low-pass weight of the detour ends per step
    side_bonus: float = 1.0   # m of room credited to the inside of the corner where we reach the car
    t_inf: float = 2.0        # s, side infeasible this long (not alongside) -> abort
    t_commit: float = 12.0    # s, no gain of 2 m within this time -> abort
    t_abort: float = 1.0      # s, hold time of ABORT
    x_pass0: float = 200.0    # m of travel from the start before the first pass attempt (launch)
    v_pass_min: float = 12.0  # m/s, no pass attempts below this speed
    # ---- detour speed
    mu_t: float = 1.9         # lateral friction for the detour path
    df_t: float = 0.00165     # 1/m, aero downforce per mass (same meaning as the table build)
    a_brk_t: float = 16.0     # m/s^2, braking envelope for the detour cap
    f_min: float = 0.6        # floor of sqrt(1 - k delta)
    hor: float = 150.0        # m, horizon of the detour cap
    # ---- C21 overtaking lanes (used only when lane tables are given)
    lane_k: float = 0.95       # factor of the lane speed profile
    tran_k: float = 0.9       # speed factor while moving between the racing line and a lane
    k_commit: float = 0.006     # 1/m, no new pass while the line curvature over the ramp exceeds this
    sim_t: float = 9.0        # s, horizon of the forward prediction of a pass
    sim_acc: float = 8.0      # m/s^2, our acceleration in the prediction
    sim_brk: float = 18.0     # m/s^2, our braking in the prediction
    sim_hyp: float = 0.0      # share by which a predicted opponent follows the shape of the racing line (0: keeps e)
    # ---- C23 direct passing (map mode): shift to the free side at once, keep speed
    direct: int = 0           # 1: use it instead of the C17/C21 state machine
    p_sep: float = 3.0        # m, lateral centre distance aimed at while passing
    p_wn: float = 3.0         # 1/s, stiffness of the lateral move (critically damped)
    p_alat: float = 7.0       # m/s^2, lateral acceleration limit of the move
    p_look: float = 2.5       # s, react to a car we reach within this time ...
    p_dmin: float = 30.0      # m, ... or that is closer than this
    p_rate: float = 2.0       # m/s, lateral speed assumed when judging whether we get clear in time
    p_marg: float = 0.2       # s, spare time of that judgement
    p_vk: float = 1.0         # factor of the lane speed while off the line (C21 lane tables)
    p_hys: float = 2.0        # m, penalty for changing the side of the same car
    p_cross: float = 0.8      # s, closer than closing speed x this: no crossing to the other side
    p_vlat: float = 0.06      # lateral speed limit of the move as a fraction of our speed
    p_acor: float = 30.0      # m/s^2, cornering acceleration at which the move gets its floor p_amin
    p_amin: float = 0.3       # floor of the lateral-acceleration share left for moving in corners
    p_hyp: float = 1.0        # opponents follow this share of the line shape
    p_union: int = 0          # 1: keep clear of both predictions (holds lateral position / follows the line)
    p_trate: float = 8.0      # m/s, the target offset moves at most this fast
    p_stuck: float = 4.0      # s behind a car before mode 2 switches to direct passing ...
    p_near: float = 18.0      # m, ... "behind": closer than this
    p_kv: float = 0.08        # speed cut in corners when fully off the line
    # ---- sensor mode
    k_tp: float = 0.6         # steer per unit trackPos error to the passing target


BOUNDS = {
    "d0": (1.5, 8.0), "rho": (0.0, 0.6), "a_us": (8.0, 25.0), "a_o": (8.0, 30.0), "k_gap": (0.3, 3.0),
    "lat_m": (0.0, 1.5), "unc_k": (0.0, 0.05), "k_vsd": (0.0, 2.0), "t_c_max": (1.0, 5.0), "t_now": (0.0, 1.5),
    "t_now_sh": (0.0, 1.5), "len_side": (5.5, 9.0), "lat_keep": (2.7, 4.5), "dv_sq": (0.5, 6.0), "gap_b": (0.0, 3.0), "t_back": (0.0, 3.0),
    "v_spin": (5.0, 25.0), "dv_spin": (2.0, 15.0), "engage_d": (20.0, 120.0), "dv_pass": (0.0, 4.0), "dv_gain": (-2.0, 6.0),
    "sep_pass": (2.9, 5.0), "sep_min": (2.5, 3.6), "edge_m": (0.0, 1.5), "t_tr": (0.5, 2.5), "lat_rate": (0.5, 6.0), "a_tr": (2.0, 12.0),
    "ret_gap": (1.0, 15.0), "clos_min": (0.5, 5.0), "side_bonus": (0.0, 3.0), 
    "t_inf": (0.0, 2.0), "t_feas": (0.2, 3.0), "lat_pred": (0.0, 4.0), "t_commit": (3.0, 30.0), "x_pass0": (0.0, 1000.0), "v_pass_min": (5.0, 40.0),
    "mu_t": (1.4, 2.4), "a_brk_t": (8.0, 24.0), "f_min": (0.3, 0.9), "k_tp": (0.1, 2.0), "lat_v": (0.3, 6.0),
    "acc_sd": (3.0, 25.0), "p_sep": (2.4, 4.0), "p_wn": (1.5, 6.0), "p_alat": (3.0, 14.0), "p_look": (0.8, 4.0),
    "p_dmin": (10.0, 70.0), "p_rate": (1.0, 6.0), "p_marg": (0.0, 0.8), "p_vk": (0.85, 1.1), "p_hys": (0.0, 6.0),
    "p_cross": (0.2, 2.0), "p_vlat": (0.02, 0.15),
    "p_acor": (15.0, 45.0), "p_amin": (0.05, 1.0), "p_kv": (0.0, 0.25), "sim_hyp": (0.0, 1.2),
    "p_hyp": (0.0, 1.2), "p_trate": (2.0, 20.0), "p_stuck": (1.0, 12.0), "p_near": (10.0, 30.0),
}


def make_tac_params(**kw):
    names = {f.name for f in fields(TacParams)}
    bad = set(kw) - names
    if bad:
        raise KeyError("unknown tactics params: %s" % sorted(bad))
    return TacParams(**kw)


def tac_params_dict(tp):
    return asdict(tp)


def _clip(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


class TableGeom:
    """Line table access (same layout as ws_pilot/track/data/<track>.<tag>.line.json), stdlib only."""

    def __init__(self, tab):
        self.tab = tab
        self.L = float(tab["length"])
        self.step = float(tab["step"])
        self.n = len(tab["e"])
        self.half = 0.5 * float(tab["width"])
        self.has_bounds = "lo" in tab and "hi" in tab

    def _idx(self, s):
        x = (s % self.L) / self.step
        i = int(x)
        return i % self.n, x - i

    def at(self, key, s):
        i, f = self._idx(s)
        a = self.tab[key]
        return a[i] + (a[(i + 1) % self.n] - a[i]) * f

    def lo(self, s):
        return self.at("lo", s) if self.has_bounds else -self.half + 1.2

    def hi(self, s):
        return self.at("hi", s) if self.has_bounds else self.half - 1.2

    def pose(self, s):
        i, f = self._idx(s)
        j = (i + 1) % self.n
        cx, cy = self.tab["cx"], self.tab["cy"]
        h0, h1 = self.tab["hd"][i], self.tab["hd"][j]
        dh = (h1 - h0 + math.pi) % (2 * math.pi) - math.pi
        return cx[i] + (cx[j] - cx[i]) * f, cy[i] + (cy[j] - cy[i]) * f, h0 + dh * f


class _FlatGeom:
    """Sensor mode: straight track of the estimated width, line = centre."""

    def __init__(self, half, v_t):
        self.half = half
        self.v_t = v_t

    def at(self, key, s):
        if key == "v":
            return self.v_t
        return 0.0

    def lo(self, s):
        return -self.half + 1.3

    def hi(self, s):
        return self.half - 1.3


class Shift:
    """Scalar blend over the unwrapped travel x: cosine from d0 to d1 over [x0, x0 + L] plus a term that carries
    the initial slope s0 and fades out (slope-continuous re-planning). Used as the global weight of the detour."""
    __slots__ = ("x0", "L", "d0", "d1", "s0")

    def __init__(self, x0=-1e9, L=1.0, d0=0.0, d1=0.0, s0=0.0):
        self.x0, self.L, self.d0, self.d1, self.s0 = x0, L, d0, d1, s0

    def val(self, x):
        t = (x - self.x0) / self.L
        if t >= 1.0:
            return self.d1
        if t <= 0.0:
            return self.d0
        return (self.d0 + (self.d1 - self.d0) * 0.5 * (1.0 - math.cos(math.pi * t))
                + self.s0 * self.L * t * (1.0 - t) ** 2)

    def slope(self, x):
        t = (x - self.x0) / self.L
        if t >= 1.0:
            return 0.0
        if t <= 0.0:
            return self.s0
        return ((self.d1 - self.d0) * 0.5 * math.pi * math.sin(math.pi * t) / self.L
                + self.s0 * (1.0 - t) * (1.0 - 3.0 * t))

    def curv(self, x):
        t = (x - self.x0) / self.L
        if t >= 1.0 or t <= 0.0:
            return 0.0
        return ((self.d1 - self.d0) * 0.5 * math.pi ** 2 * math.cos(math.pi * t) / self.L ** 2
                + self.s0 * (6.0 * t - 4.0) / self.L)

    def idle(self, x):
        return self.d1 == 0.0 and (x - self.x0) >= self.L


def _bump(x, x1, x2, lin, lout):
    """0 before x1 - lin, cosine up to 1 at x1, 1 until x2, cosine down to 0 at x2 + lout."""
    if x <= x1 - lin or x >= x2 + lout:
        return 0.0
    if x < x1:
        return 0.5 * (1.0 - math.cos(math.pi * (x - x1 + lin) / lin))
    if x <= x2:
        return 1.0
    return 0.5 * (1.0 + math.cos(math.pi * (x - x2) / lout))


class Detour:
    """Lateral detour around one car: bump over [x1, x2] (travel coordinates) towards the side target
    e_need(s) = side * max(side * keep, side * (line(s) + c_par))."""
    __slots__ = ("x1", "x2", "lin", "lout", "side", "keep", "c_par", "lane")

    def __init__(self, x1, x2, lin, lout, side, keep, c_par, lane=None):
        self.lane = lane        # C21: TableGeom of the overtaking lane on this side (None: offset detour)
        self.x1, self.x2, self.lin, self.lout = x1, x2, lin, lout
        self.side, self.keep, self.c_par = side, keep, c_par

    def need(self, line_e):
        par = line_e + self.c_par
        return max(self.keep, par) if self.side > 0 else min(self.keep, par)


class Plan:
    def __init__(self, tac, vcap, lim_lo, lim_hi, mode, tp_tgt=None):
        self.tac = tac
        self.vcap = vcap
        self.lim_lo = lim_lo
        self.lim_hi = lim_hi
        self.mode = mode
        self.tp_tgt = tp_tgt
        self.cap_src = tac.cap_src

    def e_at(self, dx, e_base, log=False):
        t = self.tac
        e = t._detour_e(dx, e_base)
        s = t.pos + dx
        e1 = e
        # side protection: never towards a car beside us, but never pushed beyond the track bounds either
        if self.lim_hi is not None and e1 > self.lim_hi:
            e1 = max(self.lim_hi, min(e, t.geo.lo(s) + t.p.edge_m))
        if self.lim_lo is not None and e1 < self.lim_lo:
            e1 = min(self.lim_lo, max(e, t.geo.hi(s) - t.p.edge_m))
        if log and e1 != e:
            t.log_event("lat", e, e1)
        return e1

    def speed(self, v_t):
        v_t = self.tac._lane_speed(v_t)
        if self.vcap is None or self.vcap >= v_t:
            return v_t
        self.tac.n_cap += 1
        self.tac.cap_bind = True
        self.tac.log_event("vcap_" + self.cap_src, v_t, self.vcap)
        return self.vcap


class DirectPlan:
    """C23: reference line + a lateral offset that moves (critically damped) from delta/rate to target."""

    def __init__(self, tac, vcap, lim_lo, lim_hi, v):
        self.tac = tac
        self.vcap = vcap
        self.lim_lo = lim_lo
        self.lim_hi = lim_hi
        self.v = max(v, 10.0)
        self.mode = tac.mode
        self.tp_tgt = None
        self.cap_src = tac.cap_src

    def _delta(self, dx):
        t = self.tac
        w = t.p.p_wn
        tt = dx / self.v
        a = t.dl - t.dl_t
        return t.dl_t + (a + (t.dl_v + w * a) * tt) * math.exp(-w * tt)

    def e_at(self, dx, e_base, log=False):
        t = self.tac
        e = e_base + self._delta(dx)
        s = t.pos + dx
        lo, hi = t.geo.lo(s) + t.p.edge_m, t.geo.hi(s) - t.p.edge_m
        e = _clip(e, min(lo, e_base), max(hi, e_base))
        if self.lim_hi is not None and e > self.lim_hi:
            e = max(self.lim_hi, min(e, lo))
        if self.lim_lo is not None and e < self.lim_lo:
            e = min(self.lim_lo, max(e, hi))
        return e

    def speed(self, v_t):
        t = self.tac
        d = t.dl
        if t.lanes is not None and abs(d) > 0.3:   # off the line: toward the speed profile of that side's lane
            lane = t.lanes[1 if d > 0 else -1]
            span = abs(lane.at("e", t.pos) - t.geo.at("e", t.pos))
            a = _clip((abs(d) - 0.3) / max(span - 0.3, 1.5), 0.0, 1.0)
            vl = t.p.p_vk * lane.at("v", t.pos)
            if vl < v_t:
                v_t += a * (vl - v_t)
        if abs(d) > 0.3:
            k_c = max(abs(t.geo.at("k", t.pos + i)) for i in (0.0, 15.0, 30.0, 45.0))
            v_t *= 1.0 - t.p.p_kv * min(abs(d) / 3.0, 1.0) * min(k_c / 0.015, 1.0)
        if self.vcap is None or self.vcap >= v_t:
            return v_t
        t.n_cap += 1
        t.cap_bind = True
        return self.vcap


class Tactics:
    def __init__(self, params=None, table=None, log_max=200000, lanes=None):
        self.p = params if params is not None else TacParams()
        self.geo_map = TableGeom(table) if table is not None else None
        # C21: {+1: left lane table, -1: right lane table} (keys e, v, length, step, width) or None
        self.lanes = {k: TableGeom(v) for k, v in lanes.items()} if lanes else None
        self.log_max = log_max
        self.reset()

    def reset(self):
        p = self.p
        self.tracker = Tracker(acc_sd=p.acc_sd, lat_v=p.lat_v)
        self.mode = FREE
        self.tgt = None           # target opponent id
        self.side = 0             # +1 left, -1 right
        self.w = Shift()          # global weight of the detour (fade in / out)
        self.det = None           # Detour or None
        self.t_mode = 0.0         # s in the current mode
        self.x = 0.0              # our unwrapped travel
        self.pos = 0.0
        self.pos_prev = None
        self.t_prev = None
        self.vs = 0.0             # our along-track speed (centre line)
        self.step_n = 0
        self.cap_bind = False
        self.cap_src = ""
        self.n_cap = 0
        self.n_lat = 0
        self.n_pass = 0
        self.n_abort = 0
        self.n_commit = 0
        self.events = []          # (step, kind, proposed, executed)
        self.modes = []           # (step, old, new, target id, ds)
        self.geo = None
        self.line = None
        self.e_b = 0.0            # sensor mode: base lateral offset
        self.why = ""
        self.ds_best = 0.0
        self.t_best = 0.0
        self.t_bad = 0.0
        self.dbg = {}
        self.dumps = []
        self._shc = (0.0, 0.0, 0.0, 0.0)
        self.sim_time = {}
        self.dl = 0.0             # C23: lateral offset from the reference line, its rate and target
        self.dl_v = 0.0
        self.dl_t = 0.0
        self.p_side = {}          # C23: opponent id -> side we are passing on
        self.stuck = 0.0          # C23: s spent close behind a car
        self.esc = False          # C23: direct passing active (mode 2)

    dump_on = False

    # ------------------------------------------------------------------ logging
    def log_event(self, kind, prop, execd):
        if kind == "lat":
            self.n_lat += 1
        if len(self.events) < self.log_max:
            self.events.append((self.step_n, kind, round(prop, 3), round(execd, 3)))

    def _set_mode(self, m, ds=0.0):
        if m != self.mode:
            if len(self.modes) < self.log_max:
                self.modes.append((self.step_n, self.mode, m, self.tgt, round(ds, 1)))
            if m == ABORT:
                self.n_abort += 1
            if m in (COMMIT_L, COMMIT_R) and self.mode not in (COMMIT_L, COMMIT_R, ALONGSIDE):
                self.n_commit += 1
            self.mode = m
            self.t_mode = 0.0

    # ------------------------------------------------------------------ time / ego motion
    def _ego(self, s, pos, L):
        t = s.get("curLapTime", 0.0)
        dt = DT
        if self.t_prev is not None and 0.0 < t - self.t_prev < 1.0:
            dt = t - self.t_prev
        self.t_prev = t
        if self.pos_prev is not None:
            d = pos - self.pos_prev
            if L is not None:
                if d < -0.5 * L:
                    d += L
                elif d > 0.5 * L:
                    d -= L
            self.x += d
            self.vs = d / dt if dt > 0 else self.vs
        self.pos_prev = pos
        self.pos = pos
        self.step_n += 1
        self.t_mode += dt
        return dt

    # ------------------------------------------------------------------ public steps
    def step_map(self, s, pos, travel, eref, v_tab=None):
        """eref(dx) -> our reference line offset at pos + dx (table line + launch blend). Returns Plan or None."""
        g = self.geo_map
        p = self.p
        self.geo = g
        dt = self._ego(s, pos, g.L)
        e_c = s["trackPos"] * g.half
        frame = MapFrame(g, pos, e_c, s["angle"])
        meas = Tracker.measure(s.get("opponents", []), frame, e_max=g.half + p.e_off)
        line = lambda dx: g.at("e", pos + dx)   # noqa: E731  (opponents follow the table line, no launch blend)
        self.line = line
        self.tracker.update(meas, self.x, dt, self.vs, line if p.lat_line > 0 else None)
        v = s["speedX"] / 3.6
        if p.direct == 1 and self.x >= p.x_pass0:    # the launch keeps the cautious C17 logic
            return self._direct(e_c, eref, v, dt)
        if p.direct == 2:                            # C17 normally, direct passing once we are stuck behind a car
            behind = any(0.5 < o.x - self.x < p.p_near for o in self.tracker.opps)
            self.stuck = self.stuck + dt if behind else max(0.0, self.stuck - 2.0 * dt)
            if not self.esc and self.stuck > p.p_stuck and self.x >= p.x_pass0:
                self.esc = True
                self.dl = self._path(0.0, eref) - eref(0.0)
                self.dl_v, self.dl_t = 0.0, self.dl
                self.det, self.w, self.tgt = None, Shift(), None
            if self.esc:
                plan = self._direct(e_c, eref, v, dt)
                if plan is not None:
                    return plan
                self.esc, self.stuck = False, 0.0
        return self._plan(s, e_c, eref, line, v)

    def step_sensor(self, s, half, v_t):
        """Sensor mode (no map): flat track frame, line = centre, our base = current lateral offset."""
        g = _FlatGeom(half, v_t)
        self.geo = g
        v = s["speedX"] / 3.6
        dt = self._ego(s, 0.0, None)
        self.vs = v * math.cos(s["angle"])
        self.x += self.vs * dt
        e_c = s["trackPos"] * half
        frame = AxisFrame(e_c, s["angle"])
        meas = Tracker.measure(s.get("opponents", []), frame, e_max=half + self.p.e_off)
        self.tracker.update(meas, self.x, dt, self.vs, None)
        if self._idle():
            self.e_b = e_c
        base = self.e_b
        self.line = lambda dx: base
        plan = self._plan(s, e_c, lambda dx: base, self.line, v)
        if plan is not None and not self._idle():
            plan.tp_tgt = plan.e_at(min(max(v * 0.5, 8.0), 30.0), base) / half
        return plan

    def _idle(self):
        return self.det is None or self.w.idle(self.x)

    # ------------------------------------------------------------------ detour path
    def _detour_e(self, dx, e_base):
        d = self.det
        if d is None:
            return e_base
        xx = self.x + dx
        w = self.w.val(xx)
        if w == 0.0:
            return e_base
        b = _bump(xx, d.x1, d.x2, d.lin, d.lout)
        if b == 0.0:
            return e_base
        s = self.pos + dx
        if d.lane is not None:
            return e_base + w * b * (d.lane.at("e", s) - e_base)
        tgt = d.need(self.line(dx))
        lo, hi = self.geo.lo(s) + self.p.edge_m, self.geo.hi(s) - self.p.edge_m
        tgt = _clip(tgt, min(lo, e_base), max(hi, e_base))
        # only ever move away from the car: where our line already is beyond the target, keep the line
        tgt = max(tgt, e_base) if d.side > 0 else min(tgt, e_base)
        return e_base + w * b * (tgt - e_base)

    def _lane_speed(self, v_t):
        """C21: target speed while on (or moving to / from) an overtaking lane: the trained lane speed when fully on
        it, the lower of the two during the transition."""
        d = self.det
        if d is None or d.lane is None or self.geo is not self.geo_map:
            return v_t
        a = self.w.val(self.x)
        if a != 0.0:
            a *= _bump(self.x, d.x1, d.x2, d.lin, d.lout)
        if a <= 0.0:
            return v_t
        vl = self.p.lane_k * d.lane.at("v", self.pos)
        return vl if a >= 0.9 else self.p.tran_k * min(v_t, vl)

    def _sim_pass(self, o, side, v, eref, ramp):
        """C21 forward prediction: we move to the lane on `side` over `ramp` metres and drive its speed profile,
        every opponent keeps its lateral position and its speed relative to the table speed profile. Returns
        (time, our travel) at which we are ret_gap ahead of o without having come within sep_min of any car, or
        None."""
        p = self.p
        g = self.geo
        lane = self.lanes[side]
        a0 = 0.0
        d0 = self.det
        if d0 is not None and d0.side == side and d0.lane is not None:   # already (partly) there
            a0 = self.w.val(self.x) * _bump(self.x, d0.x1, d0.x2, d0.lin, d0.lout)
        cars = []
        for q in self.tracker.opps:
            ds = q.x - self.x
            if -p.len_side - 4.0 < ds < p.d_int:
                sq = self.pos + ds
                cars.append([q, ds, max(q.v, 0.0) / max(g.at("v", sq), 10.0), g.at("e", sq)])
        xs, vs, t, dt = 0.0, max(v, 1.0), 0.0, 0.1
        e_now = eref(0.0)
        while t < p.sim_t:
            t += dt
            f = 1.0 if xs >= ramp else 0.5 * (1.0 - math.cos(math.pi * xs / ramp))
            a = a0 + (1.0 - a0) * f
            s = self.pos + xs
            v_l = lane.at("v", s)
            v_r = g.at("v", s)
            v_tg = p.lane_k * v_l if a >= 0.9 else min(p.lane_k * v_l, v_r)
            vs += _clip(v_tg - vs, -p.sim_brk * dt, p.sim_acc * dt)
            xs += vs * dt
            base = eref(xs) if xs < p.hor else g.at("e", self.pos + xs)
            f = 1.0 if xs >= ramp else 0.5 * (1.0 - math.cos(math.pi * xs / ramp))
            us = base + (a0 + (1.0 - a0) * f) * (lane.at("e", self.pos + xs) - base)
            done = False
            for c in cars:
                q = c[0]
                c[1] += c[2] * g.at("v", self.pos + c[1]) * dt
                rel = c[1] - xs
                if abs(rel) < CAR_LEN + 0.8:
                    qe = q.e
                    if p.sim_hyp:   # C24: the car follows its racing line, assumed shaped like ours
                        qe = _clip(qe + p.sim_hyp * (g.at("e", self.pos + c[1]) - c[3]), 1.0 - g.half, g.half - 1.0)
                    need = p.sep_min if q is o else p.sep_min - 0.3
                    # a car that is already beside us only has to be kept away from, not by more than we are now
                    if abs(c[1] - xs) < p.len_side and t < 0.5:
                        need = min(need, abs(e_now - q.e))
                    if abs(us - qe) < need:
                        return None
                if q is o and rel < -(CAR_LEN + p.ret_gap):
                    done = True
            if done:
                return t, xs
        return None

    def _path(self, dx, eref):
        return self._detour_e(dx, eref(dx))

    def _cand_cap(self, det, eref):
        """Detour cap of a candidate detour (full weight)."""
        sd, sw = self.det, self.w
        self.det, self.w = det, Shift(-1e9, 1.0, 1.0, 1.0, 0.0)
        try:
            return self._detour_cap(eref, True)
        finally:
            self.det, self.w = sd, sw

    def _detour_cap(self, eref, force=False):
        """Speed cap on the detour path: curvature k/(1 - k d) + d'' (d = path - our line, d'' by finite differences
        on a 3 m grid), grip mu_t (g + df v^2), braking envelope a_brk_t."""
        p = self.p
        g = self.geo
        if not force and self._idle():
            return None
        if self.det is not None and self.det.lane is not None:   # lane speeds come from _lane_speed
            return None
        h = 3.0
        n = int(p.hor / h) + 2
        dd = [self._path(i * h - h, eref) - eref(i * h - h) for i in range(n + 1)]   # index i <-> dx = (i-1) h
        best = None
        for i in range(1, n):
            dx = (i - 1) * h
            d = dd[i]
            d2 = (dd[i + 1] - 2.0 * d + dd[i - 1]) / (h * h)
            if d == 0.0 and d2 == 0.0:
                continue
            s = self.pos + dx
            k = g.at("k", s)
            f = 1.0 - k * d
            vf = g.at("v", s) * math.sqrt(_clip(f, p.f_min ** 2, 1.0))
            kp = abs(k / max(f, 0.2) + d2)
            den = kp - p.mu_t * p.df_t
            if den > 1e-6:
                vf = min(vf, math.sqrt(p.mu_t * G / den))
            c = math.sqrt(vf * vf + 2.0 * p.a_brk_t * dx)
            if best is None or c < best:
                best = c
                self._shc = (dx, d, d2, k)
        if self.dump_on and not force and abs(self._shc[2]) > 0.012 and len(self.dumps) < 30:
            dt_ = self.det
            self.dumps.append({"step": self.step_n, "x": self.x, "det": [dt_.x1, dt_.x2, dt_.lin, dt_.lout, dt_.side,
                               dt_.keep], "w": self.w.val(self.x),
                               "rows": [(round(i * h - h, 1), round(self._path(i * h - h, eref), 3),
                                         round(eref(i * h - h), 3), round(self.geo.lo(self.pos + i * h - h), 2),
                                         round(self.geo.hi(self.pos + i * h - h), 2)) for i in range(0, n + 1, 1)]})
        return best

    def _ramp(self, D, v):
        p = self.p
        L = _clip(v * p.t_tr, p.tr_min, p.tr_max)
        return min(max(L, math.sqrt(4.935 * abs(D) * v * v / p.a_tr)), 200.0)

    def _detour_for(self, o, side, v, eref, line, x1=None):
        """Detour around o on `side`: rises from now over one ramp (x1 given: keep that start of the plateau),
        plateau until x2 = where we are ret_gap ahead of o at the current closing speed. Returns (Detour, room):
        room = smallest reachable centre distance from o's conservative edge (our centre at the line bound) over the
        next feasibility window (o keeps its lateral position or runs parallel to our line; conservative union)."""
        p = self.p
        g = self.geo
        ds = o.x - self.x
        if self.lanes is not None and g is self.geo_map:
            return self._lane_detour(o, side, v, eref, x1)
        v_o = max(o.v, 0.0)
        clos = max(self.vs - v_o, p.clos_min)
        t2 = max(ds + CAR_LEN + p.ret_gap, 0.0) / clos
        dx2 = min(ds + CAR_LEN + p.ret_gap + v_o * t2, p.pass_hor)
        u = o.e_unc + self._spun_w(o)
        if side > 0:
            keep, c_par = o.e + u + p.sep_pass, o.e + u - line(ds) + p.sep_pass
        else:
            keep, c_par = o.e - u - p.sep_pass, o.e - u - line(ds) - p.sep_pass
        if p.hyp_par <= 0:
            c_par = -1e9 if side > 0 else 1e9   # parallel hypothesis off: need() = keep
        det_tmp = Detour(0.0, 0.0, 1.0, 1.0, side, keep, c_par)
        # room over the near future of o: it may drift towards our side at lat_pred (its line is unknown)
        room = 1e9
        t_w = _clip(p.t_feas, 0.2, 5.0)
        dx_end = min(dx2, max(ds, 0.0) + CAR_LEN + v_o * t_w)
        dx = max(ds - CAR_LEN, 0.0)
        while True:
            s = self.pos + dx
            tt = max(dx - ds, 0.0) / max(v_o, 5.0)
            need = det_tmp.need(line(dx)) - side * (p.sep_pass - p.lat_pred * tt)   # o's edge on our side
            if side > 0:
                r = g.hi(s) - p.edge_m - need
            else:
                r = need - (g.lo(s) + p.edge_m)
            room = min(room, r)
            if dx >= dx_end:
                break
            dx = min(dx + 5.0, dx_end)
        for o2 in self.tracker.opps:   # a car (nearly) alongside o or beside us blocks the lane; cars farther ahead
            if o2 is o:                  # are handled by the following filter / the next pass
                continue
            ds2 = o2.x - self.x
            if abs(ds2 - ds) < CAR_LEN + p.ret_gap + 2.0 or abs(ds2) < p.len_side:
                d_lat = (o2.e - o.e) * side
                if d_lat > 0.6 * CAR_W:   # we must fit between o and o2: half of their centre gap
                    room = min(room, 0.5 * (d_lat - o2.e_unc - u))
        if x1 is None:
            D = abs(det_tmp.need(line(max(ds, 0.0))) - eref(0.0))
            L = self._ramp(D, v)
            x1 = self.x + L
        L = max(x1 - self.x, 1.0) if self.det is None or self.det.side != side else self.det.lin
        x2 = max(self.x + dx2, x1)
        det = Detour(x1, x2, L, self._ramp(abs(det_tmp.need(line(dx2)) - eref(min(dx2, p.hor))), v), side, keep,
                     c_par)
        return det, room

    def _lane_detour(self, o, side, v, eref, x1):
        """_detour_for with a lane table: "room" is large if the prediction completes the pass, else negative."""
        lane = self.lanes[side]
        same = self.det is not None and self.det.side == side
        D = lane.at("e", self.pos) - eref(0.0)
        L = self.det.lin if same else self._ramp(D, v)
        if x1 is None:
            x1 = self.x + L
        r = None
        if same or self.p.k_commit >= 1.0 or max(abs(self.geo.at("k", self.pos + i)) for i in range(0, int(L) + 1, 5)) < self.p.k_commit:
            r = self._sim_pass(o, side, v, eref, max(x1 - self.x, 1.0))
        if r is None:
            x2 = self.det.x2 if same else x1
            return Detour(x1, x2, L, L, side, 0.0, 0.0, lane), -1.0
        t, xs = r
        lout = self._ramp(lane.at("e", self.pos + xs) - eref(min(xs, self.p.hor)), v)
        self.sim_time[side] = t
        return Detour(x1, max(self.x + xs, x1), L, lout, side, 0.0, 0.0, lane), 100.0 - t

    # ------------------------------------------------------------------ core
    def _spun_w(self, o):
        """Extra lateral half-extent of an opponent that is (nearly) stopped while we are much faster: it may be
        spinning / sideways, so its corners reach up to half a car length sideways instead of half a width."""
        p = self.p
        if o.v < p.v_spin and self.vs > o.v + p.dv_spin:
            return 0.5 * (CAR_LEN - CAR_W)
        return 0.0

    def _opp_e(self, o, ds, t, h):
        """Lateral position of an opponent (now ds ahead) after t s: it follows the shape of the line by the share h."""
        if h == 0.0:
            return o.e
        g = self.geo
        s = self.pos + ds
        return o.e + h * (g.at("e", s + max(o.v, 0.0) * t) - g.at("e", s))

    def _direct(self, e_c, eref, v, dt):
        """C23: pick the free lateral position next to the cars we are about to reach and go there at once."""
        p = self.p
        g = self.geo
        self.cap_src = ""
        self.cap_bind = False
        sep = max(p.p_sep, CAR_W + 0.3)
        near = []                                    # (ds, opp, closing speed)
        for o in self.tracker.opps:
            ds = o.x - self.x
            clos = self.vs - o.v
            if -CAR_LEN - 1.0 < ds < p.len_side + 1.0 or (ds > 0 and clos > -1.0 and
                                                          ds - CAR_LEN < max(p.p_dmin, clos * p.p_look)):
                near.append((ds, o, clos))
        near.sort(key=lambda a: a[0])
        tgt, first, blocked = 0.0, None, False
        if near:
            front = [a for a in near if a[0] > p.len_side]
            lim = front[0][0] + 25.0 if front else p.len_side + 1.0
            group = [a for a in near if a[0] <= lim]
            ds0, o0, c0 = front[0] if front else group[-1]
            first = o0
            # forbidden offsets (relative to our reference line) over the stretch where we are next to each car: the
            # car keeps its lateral position while our line moves across the track
            bars, lo_d, hi_d = [], -1e9, 1e9
            beside_lo, beside_hi = -1e9, 1e9
            for ds, o, clos in group:
                c = max(clos, 3.0)
                t_in = _clip((ds - CAR_LEN) / c, 0.0, 2.0)
                t_out = _clip((ds + CAR_LEN) / c, t_in + 0.1, t_in + 1.5)
                half = sep + 0.5 * o.e_unc
                lows, highs = [], []
                for tt in (t_in, 0.5 * (t_in + t_out), t_out):
                    dx = max(self.vs, 0.0) * tt
                    base = eref(dx)
                    hs = (0.0, p.p_hyp) if p.p_union else (p.p_hyp,)
                    for h in hs:
                        oe = self._opp_e(o, ds, tt, h)
                        lows.append(oe - half - base)
                        highs.append(oe + half - base)
                    lo_d = max(lo_d, min(g.lo(self.pos + dx) + p.edge_m - base, 0.0))
                    hi_d = min(hi_d, max(g.hi(self.pos + dx) - p.edge_m - base, 0.0))
                lo_b, hi_b = min(lows), max(highs)
                # too close to cross behind it: the side is the one we are already on
                lat = e_c - o.e
                if ds - CAR_LEN < max(clos, 0.0) * p.p_cross + 2.0 and abs(lat) > 0.8:
                    if lat > 0:
                        lo_b = -1e9
                    else:
                        hi_b = 1e9
                bars.append((lo_b, hi_b))
            cands = [0.0]
            for a, b in bars:
                if a > -1e8:
                    cands.append(a)
                if b < 1e8:
                    cands.append(b)
            free = [c for c in cands if lo_d - 1e-6 <= c <= hi_d + 1e-6 and
                    all(c <= a + 0.05 or c >= b - 0.05 for a, b in bars)]
            prev = self.p_side.get(o0.id, 0)
            e0 = eref(0.0)

            def cost(c):
                side = 1 if e0 + c > o0.e else -1
                return abs(c) + 0.5 * abs(c - self.dl_t) + (p.p_hys if prev and side != prev else 0.0)
            if free:
                tgt = min(free, key=cost)
            else:                                    # both sides closed: line up in the wider one and follow
                blocked = True
                tgt = lo_d if o0.e - (g.lo(self.pos)) > g.hi(self.pos) - o0.e else hi_d
            if abs(tgt) > 0.3:
                self.p_side[o0.id] = 1 if e0 + tgt > o0.e else -1
        # lateral offset dynamics
        rt = p.p_trate * dt
        self.dl_t += _clip(tgt - self.dl_t, -rt, rt)
        tgt = self.dl_t
        acc = p.p_wn * p.p_wn * (tgt - self.dl) - 2.0 * p.p_wn * self.dl_v
        k_c = max(abs(g.at("k", self.pos + i)) for i in (0.0, 10.0, 20.0, 35.0))
        al = p.p_alat * _clip(1.0 - v * v * k_c / p.p_acor, p.p_amin, 1.0)
        self.dl_v += _clip(acc, -al, al) * dt
        r = max(0.5, p.p_vlat * max(v, 0.0))         # slow cars cannot move sideways quickly (launch)
        self.dl_v = _clip(self.dl_v, -r, r)
        self.dl += self.dl_v * dt
        if not near and abs(self.dl) < 0.05 and abs(self.dl_v) < 0.05:
            self.dl = self.dl_v = 0.0
            self._set_mode(FREE)
            self.dbg = {}
            return None
        # following cap: only for a car we are still behind and cannot get clear of in time
        vcap = None
        lim_lo, lim_hi = None, None
        f_us = _clip(1.0 - g.at("k", self.pos) * e_c, 0.7, 1.3)
        for ds, o, clos in near:
            lat = e_c - o.e
            if ds > CAR_LEN:
                gap = ds - CAR_LEN
                wid = CAR_W + p.lat_m
                tm = min(gap / max(clos, 0.5), 2.0)          # where shall we be when we reach it?
                dx = max(self.vs, 0.0) * tm
                us = eref(dx) + DirectPlan(self, None, None, None, v)._delta(dx)
                ov = clos > -0.5 and abs(us - self._opp_e(o, ds, tm, p.p_hyp)) < wid
                if not ov:                                   # close behind: where we are now counts too
                    ov = abs(lat) < wid and gap < p.d0 + p.p_marg * v
                if not ov and not (blocked and abs(lat) < wid):
                    continue
                v_o = max(o.v - p.k_vsd * o.v_sd, 0.0)
                if gap >= p.d0:
                    rhs = gap - p.d0 + v_o * v_o / (2.0 * p.a_o)
                    cap = p.a_us * (-p.rho + math.sqrt(p.rho * p.rho + 2.0 * rhs / p.a_us))
                else:
                    cap = max(0.0, v_o - p.k_gap * (p.d0 - gap))
                cap *= f_us
                if vcap is None or cap < vcap:
                    vcap, self.cap_src = cap, "fol"
            elif abs(ds) < p.len_side and abs(lat) >= 0.6 * CAR_W:   # beside us: keep the distance
                if o.e > e_c:
                    h = o.e_lo - p.lat_keep
                    lim_hi = h if lim_hi is None else min(lim_hi, h)
                else:
                    low = o.e_hi + p.lat_keep
                    lim_lo = low if lim_lo is None else max(lim_lo, low)
        if lim_lo is not None and lim_hi is not None and lim_lo > lim_hi:
            lim_lo = lim_hi = 0.5 * (lim_lo + lim_hi)
        self._set_mode(FOLLOW if vcap is not None else
                       (COMMIT_L if self.dl > 0.3 else COMMIT_R if self.dl < -0.3 else FREE))
        self.dbg = {"mode": self.mode, "delta": self.dl, "vcap": vcap}
        if first is not None:
            self.dbg["ds"] = first.x - self.x
        return DirectPlan(self, vcap, lim_lo, lim_hi, v)

    def _plan(self, s, e_c, eref, line, v):
        p = self.p
        g = self.geo
        opps = [o for o in self.tracker.opps if -p.d_back - CAR_LEN < (o.x - self.x) < p.d_int]
        if not opps and self.mode == FREE and self._idle():
            self.cap_bind = False
            self.det = None
            self.dbg = {}
            return None
        self.cap_src = ""
        path = lambda dx: self._path(dx, eref)   # noqa: E731
        shifted = not self._idle() and self.w.d1 > 0.0
        f_us = _clip(1.0 - g.at("k", self.pos) * e_c, 0.7, 1.3)   # our metric speed per centre-line s-rate
        # ---- longitudinal following filter
        vcap, ahead = None, []
        for o in opps:
            ds = o.x - self.x
            if ds <= 0.5:
                continue
            gap = ds - CAR_LEN
            v_o = o.v - p.k_vsd * o.v_sd
            clos = self.vs - v_o
            t_c = p.t_c_max if clos <= 0.1 else min(p.t_c_max, max(gap, 0.0) / clos)
            dx_e = min(ds + max(v_o, 0.0) * t_c, p.hor)
            # where is it when we get there? keep-lateral hypothesis (its line is unknown); on our own line also
            # the line-parallel one (a car on a different line converging towards ours is caught by either)
            e_p = path(dx_e)
            u = o.e_unc + p.unc_k * o.d + self._spun_w(o)
            sep = abs(e_p - o.e)
            if not shifted:
                sep = min(sep, abs(e_p - (line(dx_e) + o.e - line(ds))))
            ov = sep < CAR_W + p.lat_m + u
            t_now = p.t_now_sh if shifted else p.t_now
            if not ov and gap < p.d0 + p.rho * v + t_now * v:   # close: our actual lateral position counts too
                ov = abs(e_c - o.e) < CAR_W + p.lat_m + u
            if not ov:
                continue
            v_os = max(v_o, 0.0)
            if gap >= p.d0:
                rhs = gap - p.d0 + v_os * v_os / (2.0 * p.a_o)
                cap = p.a_us * (-p.rho + math.sqrt(p.rho * p.rho + 2.0 * rhs / p.a_us))
                cap = f_us * max(cap, 0.0)
            else:
                cap = f_us * max(0.0, v_os - p.k_gap * (p.d0 - gap))
            ahead.append((ds, o, self.vs - o.v, cap))
            if vcap is None or cap < vcap:
                vcap = cap
                self.cap_src = "fol"
        ahead.sort(key=lambda a: a[0])
        # ---- side protection
        lim_lo, lim_hi = None, None
        b_lo, b_hi = g.lo(self.pos) + p.edge_m, g.hi(self.pos) - p.edge_m
        for o in opps:
            ds = o.x - self.x
            if abs(ds) >= p.len_side or abs(o.e - e_c) < 0.6 * CAR_W:
                continue
            if ds < -CAR_LEN and -ds - CAR_LEN > p.gap_b + max(0.0, o.v - self.vs) * p.t_back:
                continue   # fully behind us and not about to reach our tail: we may take our line in front of it
            keep = p.lat_keep + self._spun_w(o)
            if o.e > e_c:
                h = o.e_lo - keep
                lim_hi = h if lim_hi is None else min(lim_hi, h)
                short = h < min(e_c, b_lo)
            else:
                lo = o.e_hi + keep
                lim_lo = lo if lim_lo is None else max(lim_lo, lo)
                short = lo > max(e_c, b_hi)
            if short and ds > -1.0:   # no room to keep the distance (track edge): drop behind it
                vq = f_us * max(0.0, o.v - p.dv_sq)
                if vcap is None or vq < vcap:
                    vcap, self.cap_src = vq, "sq"
        if lim_lo is not None and lim_hi is not None and lim_lo > lim_hi:   # squeezed: middle, drop back
            m = 0.5 * (lim_lo + lim_hi)
            lim_lo = lim_hi = m
            near = min((o for o in opps if abs(o.x - self.x) < p.len_side), key=lambda o: abs(o.x - self.x))
            vq = f_us * max(0.0, near.v - p.dv_sq)
            if vcap is None or vq < vcap:
                vcap, self.cap_src = vq, "sq"
        # ---- state machine
        self._decide(opps, ahead, e_c, eref, line, v)
        # ---- speed on the detour
        vsh = self._detour_cap(eref)
        if vsh is not None and (vcap is None or vsh < vcap):
            vcap, self.cap_src = vsh, "sh"
            self.why += " sh@%.0f d=%.2f d2=%.4f k=%.4f" % self._shc
        self.cap_bind = False
        self.dbg = {"mode": self.mode, "tgt": self.tgt, "n_opp": len(opps), "delta": self._path(0.0, eref) - eref(0.0),
                    "vcap": vcap, "why": self.why}
        if opps:
            o = min(opps, key=lambda q: abs(q.x - self.x))
            self.dbg.update(nid=o.id, nds=o.x - self.x, nlo=o.e_lo, nhi=o.e_hi, nv=o.v, lim=(lim_lo, lim_hi))
        if ahead:
            o = ahead[0][1]
            self.dbg.update(ds=o.x - self.x, elo=o.e_lo, ehi=o.e_hi, vo=o.v, vsd=o.v_sd, oid=o.id, ec=e_c)
        return Plan(self, vcap, lim_lo, lim_hi, self.mode)

    # ------------------------------------------------------------------ decisions
    def _fade(self, target, v, eref=None):
        """Global detour weight -> target. Fade in from idle is a step (the bump itself starts at zero here);
        otherwise a cosine over a ramp long enough for the largest detour offset ahead (lateral accel a_tr)."""
        if target == self.w.d1:
            return
        x = self.x
        if target > 0.0 and self._idle():
            self.w = Shift(-1e9, 1.0, target, target, 0.0)
            return
        D = 0.0
        if self.det is not None and eref is not None:
            for i in range(0, 21):
                dx = 10.0 * i
                D = max(D, abs(self._path(dx, eref) - eref(dx)))
        self.w = Shift(x, self._ramp(D, v), self.w.val(x), target, self.w.slope(x))

    def _set_det(self, det):
        """Low-pass the detour ends (the closing speed estimate jitters) and keep the ramps."""
        if self.det is None or self.det.side != det.side:
            self.det = det
            return
        a = self.p.lp_x
        o = self.det
        det.x1 = o.x1
        r = self.p.lat_rate * DT
        det.keep = o.keep + _clip(det.keep - o.keep, -r, r)
        det.x2 = o.x2 + a * (det.x2 - o.x2)
        det.lin = o.lin + a * (det.lin - o.lin)
        det.lout = o.lout + a * (det.lout - o.lout)
        self.det = det

    def _choose(self, o, v, eref, line, only=0):
        """Best feasible side for a detour around o: (score, side, Detour, room) or None."""
        p = self.p
        best = None
        ds = o.x - self.x
        k1 = self.geo.at("k", self.pos + max(ds, 0.0))
        diag = []
        for side in (1, -1):
            if only and side != only:
                continue
            x1 = self.det.x1 if (only and self.det is not None and self.det.side == side) else None
            det, room = self._detour_for(o, side, v, eref, line, x1)
            if room < p.sep_min:
                diag.append("%s:r%.1f" % ("L" if side > 0 else "R", room))
                continue
            c = None if det.lane is not None else self._cand_cap(det, eref)
            if c is not None and c < o.v + p.dv_gain:   # the detour itself would not be faster than the car
                diag.append("%s:c%.0f/%.0f" % ("L" if side > 0 else "R", c, o.v))
                continue
            score = room + (p.side_bonus if k1 * side > 0.002 and det.lane is None else 0.0)
            if best is None or score > best[0]:
                best = (score, side, det, room)
        self.why = " ".join(diag)
        return best

    def _decide(self, opps, ahead, e_c, eref, line, v):
        p = self.p
        byid = {o.id: o for o in opps}
        tgt = byid.get(self.tgt) if self.tgt is not None else None
        first = ahead[0] if ahead else None   # nearest car ahead overlapping our planned path
        m = self.mode
        self.why = ""
        if m == FREE:
            if first is not None and first[0] < p.engage_d:
                self.tgt = first[1].id
                self._set_mode(FOLLOW, first[0])
                m = FOLLOW
                tgt = first[1]
            else:
                if not self._idle():
                    self._fade(0.0, v, eref)
                return
        if m == FOLLOW:
            if first is None or first[0] > p.engage_d + 20.0:
                self.tgt = None
                self._set_mode(FREE)
                self._fade(0.0, v, eref)
                return
            o = first[1]
            self.tgt = o.id
            want = first[2] > p.dv_pass or self.cap_bind
            if not want:
                self.why = "nowant"
            if want and self.x > p.x_pass0 and v > p.v_pass_min and self._idle():
                best = self._choose(o, v, eref, line)
                if best is not None:
                    self.side = best[1]
                    self.det = None
                    self._set_det(best[2])
                    self.ds_best, self.t_best, self.t_bad = first[0], 0.0, 0.0
                    self._set_mode(COMMIT_L if self.side > 0 else COMMIT_R, first[0])
                    self._fade(1.0, v, eref)
            return
        if m in (COMMIT_L, COMMIT_R, ALONGSIDE):
            if tgt is None:
                self._set_mode(RETURN)
                self._fade(0.0, v, eref)
                return
            ds = tgt.x - self.x
            if ds < -(CAR_LEN + p.ret_gap):   # passed
                self.n_pass += 1
                nxt = first if (first is not None and first[1] is not tgt and first[0] < p.engage_d) else None
                if nxt is not None:
                    best = self._choose(nxt[1], v, eref, line, self.side)
                    if best is not None:
                        self.tgt = nxt[1].id
                        self.side = best[1]
                        self._set_det(best[2])
                        self.ds_best, self.t_best, self.t_bad = nxt[0], 0.0, 0.0
                        self._set_mode(COMMIT_L if self.side > 0 else COMMIT_R, nxt[0])
                        self._fade(1.0, v, eref)
                        return
                self.tgt = None
                self._set_mode(RETURN, ds)
                self._fade(0.0, v, eref)
                return
            x1 = self.det.x1 if (self.det is not None and self.det.side == self.side) else None
            det, room = self._detour_for(tgt, self.side, v, eref, line, x1)
            alongside = ds < CAR_LEN + 2.0
            self.why = "room=%.2f" % room
            ok = room >= p.sep_min
            self.t_bad = 0.0 if ok else self.t_bad + DT
            self.t_best += DT
            if ds < self.ds_best - 2.0:
                self.ds_best, self.t_best = ds, 0.0
            if not alongside:
                if self.t_bad > p.t_inf or self.t_best > p.t_commit or ds > p.engage_d + 30.0:
                    self._set_mode(ABORT, ds)
                    self._fade(0.0, v, eref)
                    return
            self._set_det(det)
            if alongside and m != ALONGSIDE and abs(e_c - tgt.e) - tgt.e_unc >= CAR_W:
                self._set_mode(ALONGSIDE, ds)
            elif not alongside and m == ALONGSIDE:
                self._set_mode(COMMIT_L if self.side > 0 else COMMIT_R, ds)
            return
        if m == ABORT:
            if self.t_mode > p.t_abort and self._idle():
                self._set_mode(FOLLOW if first is not None else FREE)
            return
        if m == RETURN:
            if first is not None and first[0] < p.engage_d:
                self.tgt = first[1].id
                self._set_mode(FOLLOW, first[0])
                return
            if self._idle():
                self._set_mode(FREE)
            return
