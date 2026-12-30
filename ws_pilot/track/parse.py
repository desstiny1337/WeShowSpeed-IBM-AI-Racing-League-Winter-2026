"""Parser of TORCS trackdef XML -> sampled centre-line geometry.

The integration mimics ``track4.cpp::CreateSegRing`` of vtorcs:
  * the lap starts at the beginning of the first segment of 'Track Segments'
    (``lgfromstart == 0``), x=0, heading=0, right edge at y=0;
  * each segment is split into ``steps`` pieces (spline profile: 'profil steps'
    or length/'profil steps length'+1); a spiral (radius -> end radius) changes
    radius per piece, exactly as the simulator does;
  * left turn = positive curvature (heading grows CCW), right = negative.
Pure stdlib (math, json, re, xml).
"""
import json
import math
import os
import re
import xml.etree.ElementTree as ET

TRACKS_DIR = r"C:\RaceYourCode\torcs_test\tracks\road"  # TORCS install copy (read only)
DATA_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data")

# surface classes of the side strip (kind_l / kind_r)
K_ROAD, K_GRASS, K_SAND, K_WALL = 0, 1, 2, 3
# border classes (bkind_l / bkind_r)
B_NONE, B_PLAIN, B_CURB, B_WALL = 0, 1, 2, 3

_WALL_WORDS = ("wall", "barrier", "armco", "fence", "tire", "tyre")
_SAND_WORDS = ("sand", "gravel", "dirt")
_GRASS_WORDS = ("grass",)


def classify_surface(name):
    """Coarse class of a TORCS surface name (heuristic on the name)."""
    n = (name or "").lower()
    if any(w in n for w in _WALL_WORDS):
        return K_WALL
    if any(w in n for w in _SAND_WORDS):
        return K_SAND
    if any(w in n for w in _GRASS_WORDS):
        return K_GRASS
    return K_ROAD


def _num(sec, name, default=None):
    """Numeric attribute of a section with GfParm-like unit conversion."""
    if sec is None:
        return default
    for a in sec:
        if a.tag == "attnum" and a.get("name") == name:
            v = float(a.get("val"))
            u = (a.get("unit") or "").lower()
            if u in ("deg", "degree", "degrees"):
                v = math.radians(v)
            elif u in ("%", "percent"):
                v = v / 100.0
            return v
    return default


def _str(sec, name, default=None):
    if sec is None:
        return default
    for a in sec:
        if a.tag == "attstr" and a.get("name") == name:
            return a.get("val")
    return default


def _sub(sec, name):
    if sec is None:
        return None
    for a in sec:
        if a.tag == "section" and a.get("name") == name:
            return a
    return None


def _hermite(z0, z1, t0, t1, t):
    t2 = t * t
    t3 = t2 * t
    return (z0 * (2 * t3 - 3 * t2 + 1) + z1 * (-2 * t3 + 3 * t2)
            + t0 * (t3 - 2 * t2 + t) + t1 * (t3 - t2))


def _hermite_d(z0, z1, t0, t1, t):
    t2 = t * t
    return (z0 * (6 * t2 - 6 * t) + z1 * (-6 * t2 + 6 * t)
            + t0 * (3 * t2 - 4 * t + 1) + t1 * (3 * t2 - 2 * t))


def _load_root(text):
    """Parse XML text, dropping the DOCTYPE/entities (external DTD)."""
    text = re.sub(r"<!DOCTYPE.*?\]>", "", text, flags=re.S)
    text = re.sub(r"<!DOCTYPE[^>]*>", "", text)
    text = re.sub(r"&[A-Za-z][A-Za-z0-9_-]*;", "", text)
    return ET.fromstring(text.encode("utf-8"))


def build_pieces(root):
    """Return (pieces, segments, info).

    piece: dict(seg, len, k, z0, z1, t0, t1, u0, u1 (hermite param range),
                zlen (segment length for tangent scaling), sw/ew side widths, ...)
    """
    main = None
    for s in root.iter("section"):
        if s.get("name") == "Main Track":
            main = s
            break
    if main is None:
        raise ValueError("no 'Main Track' section")
    width = _num(main, "width", 15.0)
    glob_step = _num(main, "profil steps length", 0.0)
    segs_sec = _sub(main, "Track Segments")
    # side/border/barrier state (index 0 = right, 1 = left), persists across segments
    sides = ("Right", "Left")
    st = []
    for i in range(2):
        sd = _sub(main, sides[i] + " Side")
        bd = _sub(main, sides[i] + " Border")
        bar = _sub(main, sides[i] + " Barrier")
        bstyle = _str(bd, "style", "plan")
        barstyle = _str(bar, "style", "fence")
        st.append(dict(
            sw=_num(sd, "width", 0.0), ew=_num(sd, "width", 0.0),
            smat=_str(sd, "surface", "grass"),
            bw=_num(bd, "width", 0.0), bh=_num(bd, "height", 0.0),
            bmat=_str(bd, "surface", "grass"), bstyle=bstyle,
            barmat=_str(bar, "surface", "barrier"), barstyle=barstyle,
            barh=_num(bar, "height", 0.6), barw=_num(bar, "width", 0.5)))
    z_end = 0.0
    grade = None
    etgt = 0.0
    pieces = []
    segments = []
    x = y = 0.0
    h = 0.0
    total = 0.0
    radius = 0.0
    notes = []
    for seg in segs_sec:
        if seg.tag != "section":
            continue
        typ = _str(seg, "type")
        if typ is None:
            continue
        name = seg.get("name")
        if typ == "str":
            length = _num(seg, "lg", 0.0)
            radius = radius_end = 0.0
            arc = 0.0
            sign = 0.0
        elif typ in ("lft", "rgt"):
            radius = _num(seg, "radius", 0.0)
            radius_end = _num(seg, "end radius", radius)
            arc = _num(seg, "arc", 0.0)
            length = (radius + radius_end) / 2.0 * arc
            sign = 1.0 if typ == "lft" else -1.0
        else:
            raise ValueError("unknown segment type %r in %s" % (typ, name))
        # elevation (centre line)
        zs = _num(seg, "z start")
        ze = _num(seg, "z end")
        g = _num(seg, "grade")
        if g is not None:
            grade = g
        if zs is None:
            zs = z_end
        if ze is None:
            ze = zs + length * grade if grade is not None else zs
        # profile / steps
        prof = _str(seg, "profil", "spline")
        stg = etgt
        if prof == "spline":
            steps = int(_num(seg, "profil steps", 1.0))
            if steps == 1:
                sl = _num(seg, "profil steps length", glob_step)
                steps = int(length / sl) + 1 if sl else 1
            t_end = _num(seg, "profil end tangent")
            t_start = _num(seg, "profil start tangent")
            if t_start is not None:
                stg = t_start
            if t_end is not None:
                etgt = t_end
        else:
            steps = 1
            stg = etgt = (ze - zs) / length if length else 0.0
        steps = max(steps, 1)
        # sides
        for i in range(2):
            s_ = st[i]
            sd = _sub(seg, sides[i] + " Side")
            sw = _num(sd, "start width", s_["ew"])
            w = _num(sd, "width", sw)
            s_["sw"], s_["ew"] = sw, _num(sd, "end width", w)
            s_["smat"] = _str(sd, "surface", s_["smat"])
            bd = _sub(seg, sides[i] + " Border")
            s_["bw"] = _num(bd, "width", s_["bw"])
            s_["bh"] = _num(bd, "height", 0.0)
            s_["bmat"] = _str(bd, "surface", s_["bmat"])
            s_["bstyle"] = _str(bd, "style", s_["bstyle"])
            bar = _sub(seg, sides[i] + " Barrier")
            s_["barmat"] = _str(bar, "surface", s_["barmat"])
            s_["barh"] = _num(bar, "height", s_["barh"])
            bst = _str(bar, "style", s_["barstyle"])
            s_["barstyle"] = bst
            s_["barw"] = _num(bar, "width", s_["barw"]) if bst != "fence" else 0.0
        # spiral piece geometry
        cur_len = length / steps
        cur_arc = arc / steps
        dr = (radius_end - radius) / steps
        if radius_end != radius:
            if steps != 1:
                dr = (radius_end - radius) / (steps - 1)
                tmp_a, tmp_r = 0.0, radius
                for _ in range(steps):
                    tmp_a += cur_len / tmp_r
                    tmp_r += dr
                cur_len *= arc / tmp_a
        r = radius
        segments.append(dict(name=name, type=typ, s0=total, length=length,
                             radius=radius, radius_end=radius_end, arc=arc,
                             steps=steps))
        for k in range(steps):
            if dr != 0:
                cur_arc = cur_len / r
            kappa = 0.0
            if sign != 0.0 and r > 0:
                kappa = sign / r
            pc = dict(seg=name, s0=total, len=cur_len, k=kappa, x0=x, y0=y, h0=h,
                      z0=zs, z1=ze, t0=stg * length, t1=etgt * length, zlen=length,
                      u0=k / float(steps), u1=(k + 1) / float(steps))
            for i in range(2):
                s_ = st[i]
                kew = (s_["ew"] - s_["sw"]) / float(steps)
                pc["sw%d" % i] = s_["sw"] + k * kew
                pc["ew%d" % i] = s_["sw"] + (k + 1) * kew
                pc["smat%d" % i] = s_["smat"]
                pc["bw%d" % i] = s_["bw"]
                pc["bmat%d" % i] = s_["bmat"]
                pc["bstyle%d" % i] = s_["bstyle"]
                pc["barw%d" % i] = s_["barw"]
                pc["barh%d" % i] = s_["barh"]
                pc["barstyle%d" % i] = s_["barstyle"]
                pc["bh%d" % i] = s_["bh"]
            pieces.append(pc)
            # advance pose to piece end
            if sign == 0.0:
                x += cur_len * math.cos(h)
                y += cur_len * math.sin(h)
            else:
                dh = sign * cur_arc
                # exact arc of radius cur_len/cur_arc (== r for constant-radius pieces)
                rr = cur_len / cur_arc if cur_arc else r
                x += rr * (math.sin(h + dh) - math.sin(h)) * sign
                y += -rr * (math.cos(h + dh) - math.cos(h)) * sign
                h += dh
            total += cur_len
            if sign != 0.0:
                r += dr
        z_end = ze
    info = dict(width=width, total=total, end_x=x, end_y=y, end_h=h,
                n_segments=len(segments))
    return pieces, segments, info


def _piece_kind(pc, i):
    sk = classify_surface(pc["smat%d" % i])
    if pc["bw%d" % i] > 0:
        if pc["bstyle%d" % i] == "curb":
            bk = B_CURB
        elif pc["bstyle%d" % i] == "wall" and (pc["bh%d" % i] > 0 or
                                               classify_surface(pc["bmat%d" % i]) == K_WALL):
            bk = B_WALL
        else:
            bk = B_PLAIN
    else:
        bk = B_NONE
    return sk, bk


def sample(pieces, info, name, step=1.0):
    """Sample pieces at s = 0, step, 2*step, ... < length."""
    total = info["total"]
    n = int(total / step) + (1 if total / step - int(total / step) > 1e-9 else 0)
    out = dict(name=name, length=total, step=step,
               s=[], x=[], y=[], z=[], heading=[], curvature=[], width=[],
               side_l=[], side_r=[], border_l=[], border_r=[],
               kind_l=[], kind_r=[], bkind_l=[], bkind_r=[],
               barrier_l=[], barrier_r=[], grade=[])
    width = info["width"]
    j = 0
    for i in range(n):
        s = i * step
        while j < len(pieces) - 1 and s >= pieces[j]["s0"] + pieces[j]["len"]:
            j += 1
        pc = pieces[j]
        d = s - pc["s0"]
        k = pc["k"]
        h = pc["h0"] + k * d
        if abs(k) < 1e-12:
            px = pc["x0"] + d * math.cos(pc["h0"])
            py = pc["y0"] + d * math.sin(pc["h0"])
        else:
            px = pc["x0"] + (math.sin(h) - math.sin(pc["h0"])) / k
            py = pc["y0"] - (math.cos(h) - math.cos(pc["h0"])) / k
        frac = d / pc["len"] if pc["len"] > 0 else 0.0
        u = pc["u0"] + (pc["u1"] - pc["u0"]) * frac
        zlen = pc["zlen"]
        z = _hermite(pc["z0"], pc["z1"], pc["t0"], pc["t1"], u)
        dz = _hermite_d(pc["z0"], pc["z1"], pc["t0"], pc["t1"], u) / zlen if zlen else 0.0
        out["s"].append(s)
        out["x"].append(px)
        out["y"].append(py)
        out["z"].append(z)
        out["heading"].append(h)
        out["curvature"].append(k)
        out["width"].append(width)
        out["grade"].append(dz)
        for i2, tag in ((1, "l"), (0, "r")):
            sw = pc["sw%d" % i2] + (pc["ew%d" % i2] - pc["sw%d" % i2]) * frac
            sk, bk = _piece_kind(pc, i2)
            out["side_" + tag].append(sw)
            out["border_" + tag].append(pc["bw%d" % i2])
            out["kind_" + tag].append(sk)
            out["bkind_" + tag].append(bk)
            wall = 1 if (pc["barstyle%d" % i2] == "wall" and pc["barh%d" % i2] > 0) else 0
            out["barrier_" + tag].append(wall)
    return out


def parse_xml_text(text, name="track", step=1.0):
    """Parse trackdef XML text into the geometry dict (see load_track)."""
    root = _load_root(text)
    pieces, segments, info = build_pieces(root)
    out = sample(pieces, info, name, step)
    out["closure"] = closure_error(out, info)
    out["segments"] = [dict(name=s["name"], type=s["type"], s0=round(s["s0"], 3),
                            length=round(s["length"], 3), radius=s["radius"],
                            radius_end=s["radius_end"]) for s in segments]
    out["legend"] = dict(
        heading="rad, CCW from +x; curvature 1/m, + = left turn",
        kind="0 road/curb-like, 1 grass, 2 sand/gravel/dirt, 3 wall/barrier (side strip surface by name)",
        bkind="0 none, 1 plain border, 2 curb, 3 wall border",
        barrier="1 = wall barrier beyond the side (height>0)",
        side="strip width beyond asphalt edge (m); border_* extra width beyond side")
    return out


def closure_error(out, info):
    """End pose minus start pose: dx,dy (m), dist (m), dheading (deg, wrapped)."""
    dx = info["end_x"] - out["x"][0]
    dy = info["end_y"] - out["y"][0]
    dh = info["end_h"] - out["heading"][0]
    dh = (dh + math.pi) % (2 * math.pi) - math.pi
    return dict(dx=dx, dy=dy, dist=math.hypot(dx, dy), dheading_deg=math.degrees(dh),
                end_heading_unwrapped_deg=math.degrees(info["end_h"]))


def xml_path(name):
    return os.path.join(TRACKS_DIR, name, name + ".xml")


def list_tracks():
    return sorted(d for d in os.listdir(TRACKS_DIR)
                  if os.path.isfile(xml_path(d)))


def load_track(name, step=1.0):
    """Load track geometry: from data/<name>.json if step matches, else parse XML."""
    p = os.path.join(DATA_DIR, name + ".json")
    if os.path.isfile(p):
        with open(p, "r") as f:
            d = json.load(f)
        if abs(d.get("step", 0) - step) < 1e-9:
            return d
    with open(xml_path(name), "r", encoding="utf-8", errors="replace") as f:
        text = f.read()
    return parse_xml_text(text, name, step)
