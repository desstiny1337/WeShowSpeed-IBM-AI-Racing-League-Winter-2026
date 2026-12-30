"""Main-track surface friction per centre-line sample (offline, read-only use of the TORCS track XML).

TORCS takes the surface of each main-track segment from its "surface" attribute; when a segment has none, the
previous one carries over (initial value: the "Main Track" surface). Friction / roughness come from the track's own
"Surfaces" section, else from data/tracks/surfaces.xml.
"""
import json
import os
import re

from ws_pilot.track import parse

GLOBAL_SURF = os.path.join(os.path.dirname(os.path.dirname(parse.TRACKS_DIR)), "data", "tracks", "surfaces.xml")
_SEC = re.compile(r'<section\s+name="([^"]+)">((?:(?!<section).)*?)</section>', re.S)
_NUM = re.compile(r'<attnum\s+name="([^"]+)"[^>]*?val="([^"]+)"')


def _surfaces(text):
    out = {}
    for m in _SEC.finditer(text):
        v = dict(_NUM.findall(m.group(2)))
        if "friction" in v:
            out[m.group(1)] = (float(v["friction"]), float(v.get("roughness", 0.0)))
    return out


def surface_table(name):
    """{surface name: (friction, roughness)} visible to a track (track-local entries override global ones)."""
    tab = {}
    if os.path.isfile(GLOBAL_SURF):
        with open(GLOBAL_SURF, "r", encoding="latin-1") as f:
            tab.update(_surfaces(f.read()))
    with open(parse.xml_path(name), "r", encoding="utf-8", errors="replace") as f:
        tab.update(_surfaces(f.read()))
    return tab


def _bounds_from_xml(name, default=1.1):
    """[(s0, s1, friction)] of the main-track segments (reads the TORCS track XML)."""
    with open(parse.xml_path(name), "r", encoding="utf-8", errors="replace") as f:
        root = parse._load_root(f.read())
    tab = surface_table(name)
    pieces, segments, info = parse.build_pieces(root)
    main = None
    for s in root.iter("section"):
        if s.get("name") == "Main Track":
            main = s
            break
    cur = parse._str(main, "surface", None)
    seg_mu = {}
    for seg in parse._sub(main, "Track Segments"):
        if seg.tag != "section" or parse._str(seg, "type") is None:
            continue
        cur = parse._str(seg, "surface", cur)
        seg_mu[seg.get("name")] = tab.get(cur, (default, 0.0))[0] if cur else default
    return [(sg["s0"], sg["s0"] + sg["length"], seg_mu.get(sg["name"], default)) for sg in segments]


def _pit_from_xml(name):
    with open(parse.xml_path(name), "r", encoding="utf-8", errors="replace") as f:
        root = parse._load_root(f.read())
    pits = None
    for s in root.iter("section"):
        if s.get("name") == "Pits":
            pits = s
            break
    if pits is None:
        return None
    side = parse._str(pits, "side", None)
    entry, exit_ = parse._str(pits, "entry", None), parse._str(pits, "exit", None)
    if side not in ("left", "right") or not entry or not exit_:
        return None
    _p, segments, info = parse.build_pieces(root)
    byname = {sg["name"]: sg for sg in segments}
    if entry not in byname or exit_ not in byname:
        return None
    return byname[entry]["s0"], byname[exit_]["s0"] + byname[exit_]["length"], side


def static_path(name):
    return os.path.join(parse.DATA_DIR, name + ".static.json")


def write_static(name):
    """Cache of everything the racing-line build needs from the XML (friction bounds, pit zone): the cluster
    container has no copy of the TORCS XML tree. Same numbers as reading the XML (see test)."""
    out = {"name": name, "bounds": _bounds_from_xml(name), "pit": _pit_from_xml(name)}
    with open(static_path(name), "w") as f:
        json.dump(out, f)
    return out


def _static(name):
    p = static_path(name)
    if os.path.isfile(p):
        with open(p, "r") as f:
            return json.load(f)
    return None


def friction_profile(name, s_samples, default=1.1):
    """Main-track friction at each s (list of floats, centre-line metres)."""
    st = _static(name)
    bounds = [tuple(b) for b in st["bounds"]] if st else _bounds_from_xml(name, default)
    out = []
    j = 0
    for s in s_samples:
        while j < len(bounds) - 1 and s >= bounds[j][1]:
            j += 1
        out.append(bounds[j][2])
    return out


def pit_zone(name):
    """(s_from, s_to, side) of the pit lane zone (entry segment start .. exit segment end, may wrap past s=0),
    side 'left' / 'right'; None if the track has no pits. Pit walls / lane dividers are not in the side data."""
    st = _static(name)
    if st is not None:
        return tuple(st["pit"]) if st["pit"] else None
    return _pit_from_xml(name)


def in_zone(s, zone, total):
    a, b = zone[0] % total, zone[1] % total
    s = s % total
    return a <= s <= b if a <= b else (s >= a or s <= b)


if __name__ == "__main__":   # python -m ws_pilot.track.surface --all   (needs the XML tree; writes data/<name>.static.json)
    import sys
    names = [n for n in parse.list_tracks() if n != "e-track-1"] if "--all" in sys.argv else sys.argv[1:]
    for n in names:
        write_static(n)
        print("static", n)
