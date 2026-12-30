"""Races against TORCS bots (C17): our pilot + bots in one race (lockstep, deterministic), tactics on / off.

python -m ws_pilot.env.race_bots --track corkscrew --laps 3 --start last [--no-tac] [--driver map|expert]
       [--bots inferno:1 tita:1 olethros:2 bt:3] [--slot 3] [--tset name=value ...] [--tag x]
Bots on car1-ow1: inferno 1, tita 1, lliaw 1, olethros 2; bt 3 drives the slower car1-trb1 (specs/C15).
Prints one JSON line (lap times, damage, outs, race position per lap, tactics counters, damage events) and saves it
with the tactics mode / event log under runs/tactics/.
"""
import argparse
import json
import re
import time
from pathlib import Path

from ws_pilot.env import evaluate as E
from ws_pilot.expert.driver import ExpertDriver
from ws_pilot.expert.map_driver import MapDriver
from ws_pilot.tactics.tactics import Tactics, make_tac_params, tac_params_dict

ROOT = Path(__file__).resolve().parents[2]
OUT_DIR = ROOT / "runs" / "tactics"
DEFAULT_BOTS = [("inferno", 1), ("tita", 1), ("olethros", 2), ("bt", 3)]

CFG = {"bots": DEFAULT_BOTS, "start": "last", "tac": True, "tparams": {}}
LAST = []
_orig_xml = E.race_xml_for


def _sec(k, module, idx, start=False):
    if start:
        return '    <section name="%d">\n      <attstr name="module" val="%s"/>\n      <attnum name="idx" val="%d"/>\n    </section>' % (k, module, idx)
    return '    <section name="%d">\n      <attnum name="idx" val="%d"/>\n      <attstr name="module" val="%s"/>\n    </section>' % (k, idx, module)


def race_xml_bots(track, category="road", laps=3, display="results only", slot=0):
    p = _orig_xml(track, category, laps, display, slot)
    t = p.read_text(encoding="utf-8")
    order = list(CFG["bots"])
    me = ("scr_server", slot)
    st = CFG["start"]
    if st == "last":
        order.append(me)
    elif st == "first":
        order.insert(0, me)
    else:
        order.insert(int(st), me)
    drv = [_sec(k, m, i) for k, (m, i) in enumerate(order, 1)]
    start = [_sec(k, m, i, True) for k, (m, i) in enumerate(order, 1)]
    n = len(order)
    t = re.sub(r'(<attnum name="maximum number" val=")\d+(")', r"\g<1>%d\2" % n, t)
    t = re.sub(r'(<section name="Drivers">.*?<attnum name="focused idx" val="\d+"/>\n).*?(\n  </section>)',
               lambda m: m.group(1) + "\n".join(drv) + m.group(2), t, flags=re.S)
    t = re.sub(r'(<section name="Drivers Start List">\n).*?(\n  </section>)',
               lambda m: m.group(1) + "\n".join(start) + m.group(2), t, flags=re.S)
    p = p.with_name(p.stem + "_bots.xml")
    p.write_text(t, encoding="utf-8")
    return p


def _r(x):
    return None if x is None else round(x, 2)


class _Rec:
    """Per-step race statistics shared by both driver classes."""

    def _rec_reset(self):
        LAST[:] = [self]
        self.opp_min = 200.0
        self.close = 0
        self.dmg_prev = 0.0
        self.dmg_ev = []
        self.pos_lap = []
        self.last_lap = 0.0
        self.racepos = None
        self.n_step = 0
        self.trace = []

    def _rec(self, s):
        self.n_step += 1
        o = s.get("opponents", [])
        m = min(o) if o else 200.0
        self.opp_min = min(self.opp_min, m)
        self.close += m < 6.0
        d = s.get("damage", 0.0)
        if d > self.dmg_prev + 0.5:
            tac = self.tac
            self.dmg_ev.append({"step": self.n_step, "dmg": round(d - self.dmg_prev, 1), "dfs": round(s["distFromStart"], 1),
                                "opp_min": round(m, 2), "sect": o.index(m) if o else -1,
                                "tp": round(s["trackPos"], 2), "v": round(s["speedX"], 1),
                                "mode": tac.mode if tac is not None else "-"})
        self.dmg_prev = d
        self.racepos = s.get("racePos", self.racepos)
        last = s.get("lastLapTime", 0.0)
        if last > 0 and abs(last - self.last_lap) > 1e-6:
            self.pos_lap.append(self.racepos)
        self.last_lap = last
        if CFG.get("trace") and self.tac is not None and self.tac.dbg:
            dbg = self.tac.dbg
            self.trace.append([self.n_step, round(s["distFromStart"], 1), round(s["speedX"] / 3.6, 2), round(s["trackPos"], 3),
                               round(d), dbg.get("mode"), dbg.get("oid"), _r(dbg.get("ds")), _r(dbg.get("elo")),
                               _r(dbg.get("ehi")), _r(dbg.get("vo")), _r(dbg.get("vsd")), _r(dbg.get("ec")),
                               _r(dbg.get("delta")), _r(dbg.get("vcap")), dbg.get("why"), round(m, 2),
                               dbg.get("nid"), _r(dbg.get("nds")), _r(dbg.get("nlo")), _r(dbg.get("nhi")), _r(dbg.get("nv")),
                               [_r(x) for x in dbg.get("lim", (None, None))], o.index(m) if o else -1])


def _tac():
    if not CFG["tac"]:
        return None
    t = Tactics(make_tac_params(**CFG["tparams"]))
    t.dump_on = bool(CFG.get("trace"))
    return t


class TacMap(MapDriver, _Rec):
    def __init__(self, p=None, mp=None, tab=None):
        MapDriver.__init__(self, p, mp, tab, tac=_tac())

    def reset(self):
        MapDriver.reset(self)
        self._rec_reset()

    def __call__(self, s):
        self._rec(s)
        a = MapDriver.__call__(self, s)
        if CFG.get("trace") and self.trace and self.trace[-1][0] == self.n_step:
            self.trace[-1] += [round(a["accel"], 2), round(a["brake"], 2), round(a["steer"], 3), self.dbg.get("mode"),
                               _r(self.dbg.get("vt")), _r(self.dbg.get("dev"))]
        return a


class TacExpert(ExpertDriver, _Rec):
    def __init__(self, p=None):
        ExpertDriver.__init__(self, p, tac=_tac())

    def reset(self):
        ExpertDriver.reset(self)
        self._rec_reset()

    def __call__(self, s):
        self._rec(s)
        return ExpertDriver.__call__(self, s)


def run(track, laps=3, bots=None, start="last", tac=True, tparams=None, driver="map", slot=3, max_steps=40000,
        map_overrides=None):
    CFG["bots"] = list(bots if bots is not None else DEFAULT_BOTS)
    CFG["start"] = start
    CFG["tac"] = tac
    CFG["tparams"] = dict(tparams or {})
    E.race_xml_for = race_xml_bots if CFG["bots"] else _orig_xml
    E.MapDriver = TacMap
    E.ExpertDriver = TacExpert
    try:
        r = E.evaluate(track, laps=laps, driver=driver, slot=slot, max_steps=max_steps, map_overrides=map_overrides)
    finally:
        E.race_xml_for = _orig_xml
        E.MapDriver = MapDriver
        E.ExpertDriver = ExpertDriver
    d = LAST[0]
    out = {k: r[k] for k in ("track", "status", "laps_done", "lap_times", "damage", "outs", "max_abs_trackPos",
                             "v_min_kmh", "v_med_kmh", "steps", "skips") if k in r}
    out.update(fallbacks=r.get("fallbacks"), bots=["%s:%d" % b for b in CFG["bots"]], start=start, tac=tac,
               driver=driver, racepos_lap=d.pos_lap, racepos_end=d.racepos, opp_min=round(d.opp_min, 2),
               close_steps=d.close, dmg_events=d.dmg_ev[:30])
    t = d.tac
    if t is not None:
        out.update(n_reset=t.tracker.n_reset, n_commit=t.n_commit, n_pass=t.n_pass, n_abort=t.n_abort, n_cap_steps=t.n_cap, n_lat_steps=t.n_lat,
                   tparams=tac_params_dict(t.p))
        out["_modes"] = t.modes
        out["_events_n"] = len(t.events)
        out["_events_head"] = t.events[:2000]
        out["_trace"] = d.trace
        out["_dumps"] = t.dumps
        tab = getattr(d, "tab", None)
        if tab is not None and CFG.get("trace"):
            out["_tab"] = {k: tab[k][::5] for k in ("e", "v", "k", "lo", "hi") if k in tab}
            out["_tab"]["step"] = tab["step"] * 5
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--track", default="corkscrew")
    ap.add_argument("--laps", type=int, default=3)
    ap.add_argument("--bots", nargs="*", default=None, help="module:idx ... (empty list = solo)")
    ap.add_argument("--start", default="last", help="last | first | grid index")
    ap.add_argument("--no-tac", action="store_true")
    ap.add_argument("--driver", choices=("map", "expert"), default="map")
    ap.add_argument("--slot", type=int, default=3)
    ap.add_argument("--tset", nargs="*", default=[])
    ap.add_argument("--tag", default="race")
    ap.add_argument("--trace", action="store_true")
    a = ap.parse_args()
    bots = None
    if a.bots is not None:
        bots = [(b.split(":")[0], int(b.split(":")[1])) for b in a.bots]
    tp = {}
    for kv in a.tset:
        k, v = kv.split("=")
        tp[k] = float(v)
    CFG["trace"] = a.trace
    r = run(a.track, a.laps, bots, a.start, not a.no_tac, tp, a.driver, a.slot)
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    with open(OUT_DIR / ("%s_%s_%s.json" % (a.tag, a.track, time.strftime("%Y%m%d_%H%M%S"))), "w") as f:
        json.dump(r, f)
    short = {k: v for k, v in r.items() if not k.startswith("_") and k != "tparams"}
    print(json.dumps(short), flush=True)


if __name__ == "__main__":
    main()
