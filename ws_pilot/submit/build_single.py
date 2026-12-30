"""Fill the generated data block of the single-file submission (weshowspeed.py).

    py -3.14 -m ws_pilot.submit.build_single [--out weshowspeed.py] [--mset v_scale=1.02 ...] [--no-line-opt]
                                                 [--line-opt FILE] [--map-set mu=2.2 ...]

Builds the Corkscrew racing-line table exactly as drive_live --map does (per-track ES vector
models/es_map_per_track/corkscrew.json -> make_line.build_for (numpy) -> line_opt models/line_opt/corkscrew.json),
then writes into the block between the markers:
  CORKSCREW_LENGTH / STEP / WIDTH, EXPERT_TUNED (sensor expert vector), CORKSCREW_MAP (map runtime params),
  CORKSCREW_E / V / HD: integers (first value, then differences) in mm, mm/s and 1e-5 rad.
The submission file itself stays standard-library only.
"""
import argparse
import json
import math
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
BEGIN = "# ---- BEGIN GENERATED DATA (ws_pilot/submit/build_single.py) ----"
END = "# ---- END GENERATED DATA ----"
RUNTIME = ("v_scale", "t_lead", "look_t", "look_min", "look_max", "k_e", "k_ang", "k_acc_m", "k_brk_m", "brake_dead_m",
           "dev_max", "dev_back", "v_check", "ang_max", "dmg_jump", "fb_m", "tc_slip", "tc_slip_run", "tc_steer", "tc_ki",
           "tc_v0", "launch_d", "launch_blend", "up_rpm_m", "abs_slip_m")
# map-mode terms the single file does not implement: they must be at their "off" value
MUST_BE_OFF = {"sens_k": 0.0, "k_dev": 0.0, "launch_look": 0.0, "k_us": 0.0, "k_cs": 0.0, "k_bthr": 0.0, "k_uthr": 0.0,
               "alpha_f": 0.0}


def _kv(items):
    out = {}
    for kv in items or []:
        k, v = kv.split("=")
        out[k] = float(v)
    return out


def build_table(map_set=None, line_opt="auto"):
    from ws_pilot.learn.track_params import resolve
    from ws_pilot.track.make_line import build_for
    from ws_pilot.learn import line_opt as LO
    rs = resolve("corkscrew")
    mov = dict(rs["map_overrides"], **(map_set or {}))
    tab = build_for("corkscrew", mov)
    if line_opt:
        lo = LO.load("corkscrew", None if line_opt == "auto" else line_opt)
        if lo is not None:
            tab = LO.apply_to_table(tab, lo)
    return tab, rs["overrides"], mov


def pack(vals, scale):
    q = [int(round(x / scale)) for x in vals]
    d = [q[0]] + [q[i] - q[i - 1] for i in range(1, len(q))]
    return d


def fmt_ints(name, ints, width=118):
    lines, cur = [], ""
    for t in (str(x) for x in ints):
        if len(cur) + len(t) + 1 > width:
            lines.append(cur)
            cur = t
        else:
            cur = t if not cur else cur + " " + t
    lines.append(cur)
    return "%s= (\n%s\n)\n" % (name, "\n".join('    "%s "' % ln for ln in lines))


def unwrap(hd):
    u = [hd[0]]
    for i in range(1, len(hd)):
        u.append(u[-1] + (hd[i] - hd[i - 1] + math.pi) % (2 * math.pi) - math.pi)
    return u


def data_block(tab, overrides, mov, mset=None):
    from ws_pilot.expert.map_driver import MapParams
    mp = MapParams()
    for k, v in mov.items():
        setattr(mp, k, v)
    for k, v in (mset or {}).items():
        setattr(mp, k, v)
    for k, off in MUST_BE_OFF.items():
        if getattr(mp, k) != off:
            raise SystemExit("map param %s=%r is not supported by the single file" % (k, getattr(mp, k)))
    cmap = {k: getattr(mp, k) for k in RUNTIME}
    # C20 standing-start params: written only when given, otherwise the single file keeps its own class defaults
    given = set(mov) | set(mset or {})
    cmap.update({k: getattr(mp, k) for k in ("launch_slip", "launch_nodown", "launch_clutch", "launch_clutch_t",
                                             "launch_look_min", "brk_full") if k in given})
    out = [BEGIN, "# Corkscrew racing line: per-track ES vector + line_opt corrections, built offline; regenerate with",
           "# py -3.14 -m ws_pilot.submit.build_single. Do not edit by hand.",
           "CORKSCREW_LENGTH= %r" % float(tab["length"]), "CORKSCREW_STEP= %r" % float(tab["step"]),
           "CORKSCREW_WIDTH= %r" % float(tab["width"]), ""]
    out.append("EXPERT_TUNED= {\n%s\n}" % "\n".join("    %r: %r," % (k, float(v)) for k, v in sorted(overrides.items())))
    out.append("CORKSCREW_MAP= {\n%s\n}" % "\n".join("    %r: %r," % (k, float(v)) for k, v in cmap.items()))
    out.append("# line offset, mm (first value, then per-metre differences)")
    out.append(fmt_ints("CORKSCREW_E", pack(tab["e"], 0.001)))
    out.append("# target speed, mm/s")
    out.append(fmt_ints("CORKSCREW_V", pack(tab["v"], 0.001)))
    out.append("# centre-line heading, 1e-5 rad (unwrapped)")
    out.append(fmt_ints("CORKSCREW_HD", pack(unwrap(tab["hd"]), 0.00001)))
    out.append(END)
    return "\n".join(out)


def write(path, block):
    src = Path(path).read_text(encoding="utf-8")
    pat = re.compile(re.escape(BEGIN) + r".*?" + re.escape(END), re.S)
    if not pat.search(src):
        raise SystemExit("markers not found in %s" % path)
    Path(path).write_text(pat.sub(lambda m: block, src, count=1), encoding="utf-8", newline="\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "weshowspeed.py"))
    ap.add_argument("--mset", nargs="*", default=[], help="map runtime overrides name=value (on top of the ES vector)")
    ap.add_argument("--map-set", nargs="*", default=[], help="offline (table build) overrides name=value")
    ap.add_argument("--line-opt", default="auto")
    ap.add_argument("--no-line-opt", action="store_true")
    ap.add_argument("--edge", type=float, default=None, help="line_opt --edge the line was trained with (default 0.3)")
    a = ap.parse_args()
    if a.edge is not None:
        from ws_pilot.learn import line_opt as LO
        LO.set_bounds(edge=a.edge)
    tab, ov, mov = build_table(_kv(a.map_set), None if a.no_line_opt else a.line_opt)
    mset = _kv(a.mset)
    if not a.no_line_opt and a.line_opt != "auto":     # C20: controller parameters stored with the line
        x = json.loads(Path(a.line_opt).read_text(encoding="utf-8")).get("x") or {}
        ov = dict(ov, **x.get("e", {}))
        mset = dict(mset, **x.get("m", {}))
    block = data_block(tab, ov, mov, mset)
    write(a.out, block)
    print("wrote %s (%d points, %.1f KB data)" % (a.out, len(tab["e"]), len(block) / 1024.0))


if __name__ == "__main__":
    main()
