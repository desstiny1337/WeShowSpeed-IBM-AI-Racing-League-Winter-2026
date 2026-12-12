#!/usr/bin/env python3
"""Build maps/track_maps.json: centre-line geometry of every TORCS track (spec 0030).

The driver (snakeoil3_gym.py, map_db) uses the file to recognise the track on the
first lap and to plan the speed / line from the start instead of from lap 2.

For every <root>/<category>/<name>/<name>.xml (TORCS track files; in the HPC image
root = /usr/local/torcs/share/games/torcs/tracks) the 'Main Track' segments are
expanded exactly as TORCS builds them (track4.cpp ReadTrack4 / CreateSegRing; the older
format 3 files - section 'segments' - follow the same rules in track3.cpp):
- 'str' -> length 'lg'; 'lft' / 'rgt' -> centre-line length (radius + end radius)/2 * arc;
- spirals (end radius != radius) and 'profil' spline segments are split into 'steps'
  sub-segments ('profil steps', or length / 'profil steps length' + 1; the Main Track
  value is the default), radius changing linearly over steps - 1 and the sub-segment
  length rescaled so the total angle equals 'arc'; a spiral with 1 step has
  arc = length / radius (TORCS quirk, kept);
- the result is a list of (length m, curvature 1/m, > 0 = left) along distFromStart
  (0 = start of the first segment = the start line), consecutive pieces with the same
  curvature merged. The main track width is constant in TORCS (Main Track 'width').
- spec 0032: the elevation of the centre line at every piece end (z start / end, left /
  right, grade, banking, 'profil' spline tangents, as track4.cpp; TORCS makes the surface
  linear in z between the pieces) -> "z": [[s, z], ...], points where the slope does not
  change left out. The driver derives the vertical curvature (sags / crests) from it.

Output (one JSON object, compact):
  {"format": 1, "_source": ..., "_license": ...,
   "tracks": {"road/corkscrew": {"len": L, "width": w, "turn": total heading change (rad),
              "copyright": "<from the xml header>", "segs": [[length, kappa], ...],
              "z": [[s, z], ...]}, ...}}

Usage (inside the image, where the track files are):
  python3 tools/build_track_maps.py [--root DIR] [--out maps/track_maps.json]
  python3 tools/build_track_maps.py --check <log.csv> ... [--db maps/track_maps.json]
                                    [--without-self] [--params p.json]
      replays driver --log CSVs (with track_0..18 columns; file name <category>_<track>.csv
      as written by fitness.py --keep-logs): track length vs the largest distFromStart,
      curvature of the driver's map vs the database (lap 2 bins), and the track
      recognition of snakeoil3_gym.py (map_db) step by step.
"""
import argparse
import glob
import json
import math
import os
import re
import sys
import xml.etree.ElementTree as ET

DEFAULT_ROOT = '/usr/local/torcs/share/games/torcs/tracks'
HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_OUT = os.path.join(os.path.dirname(HERE), 'maps', 'track_maps.json')

UNITS = {'m': 1.0, 'M': 1.0, None: 1.0, '': 1.0, 'deg': math.pi / 180, 'rad': 1.0,
         'ft': 0.3048, 'km': 1000.0, 'cm': 0.01, 'mm': 0.001, 'in': 0.0254,
         '%': 0.01, 'percent': 0.01}       # grade / profile tangents (spec 0032)


def _load(path):
    """Parse a TORCS params xml (entities / DOCTYPE removed: the default surfaces are
    not needed for the geometry)."""
    x = open(path, encoding='latin-1').read()
    x = re.sub(r'<!DOCTYPE.*?\]>', '', x, flags=re.S)
    x = re.sub(r'&[\w.-]+;', '', x)
    x = re.sub(r'<\?xml[^>]*\?>', '', x)
    return ET.fromstring(x)


def _sec(el, name):
    for c in el:
        if c.tag == 'section' and c.get('name') == name:
            return c
    return None


def _num(el, name, default=None):
    for c in el:
        if c.tag == 'attnum' and c.get('name') == name:
            return float(c.get('val')) * UNITS.get(c.get('unit'), 1.0)
    return default


def _str(el, name, default=None):
    for c in el:
        if c.tag == 'attstr' and c.get('name') == name:
            return c.get('val')
    return default


def _spline(p0, p1, t0, t1, t):
    """TORCS TrackSpline() (trackutil.cpp): cubic Hermite from p0 to p1, tangents t0 / t1."""
    t2 = t * t
    t3 = t * t2
    h1 = 3 * t2 - 2 * t3
    return (1 - h1) * p0 + h1 * p1 + (t3 - 2 * t2 + t) * t0 + (t3 - t2) * t1


def track_segments(path, prof=None):
    """Returns (width, [(length, kappa), ...]) of the main track, as TORCS builds it.
    Spec 0032: with a list `prof`, appends (length, z of the centre line at the piece end)
    for every piece (same pieces as the result; TORCS makes the surface linear in z
    between them): elevation / banking / grade / profile tangents as in track4.cpp
    (centre = mean of the left and right edge splines; values not given carry over
    from the previous segment, start at z = 0)."""
    root = _load(path)
    main = _sec(root, 'Main Track')
    width = _num(main, 'width', 15.0)
    glob_step = _num(main, 'profil steps length', 0.0)
    segs_el = _sec(main, 'Track Segments')        # track format 4 (track4.cpp)
    if segs_el is None:
        segs_el = _sec(main, 'segments')          # format 3 (track3.cpp: same segment rules)
    out = []
    zel = zer = etl = etr = 0.0                   # spec 0032: elevation state carried between segments
    grade = None
    for seg in segs_el:
        if seg.tag != 'section':
            continue
        t = _str(seg, 'type')
        if t is None:
            continue
        if t == 'str':
            length = _num(seg, 'lg', 0.0)
            r = re_ = 0.0
            arc = 0.0
        else:
            r = _num(seg, 'radius', 0.0)
            re_ = _num(seg, 'end radius', r)
            arc = _num(seg, 'arc', 0.0)
            length = (r + re_) / 2.0 * arc
        profil = _str(seg, 'profil', 'spline')
        if profil == 'spline':
            steps = int(_num(seg, 'profil steps', 1.0))
            if steps == 1:
                stepslg = _num(seg, 'profil steps length', glob_step)
                steps = int(length / stepslg) + 1 if stepslg else 1
        else:
            steps = 1
        cur_len = length / steps
        dr = (re_ - r) / steps
        if re_ != r and steps != 1:
            dr = (re_ - r) / (steps - 1)
            ta, tr = 0.0, r
            for _ in range(steps):
                ta += cur_len / tr
                tr += dr
            cur_len *= arc / ta
        if prof is not None:
            # Spec 0032: elevation of the segment (track4.cpp, "elevation and banking", "profil").
            zsl = _num(seg, 'z start left', zel)
            zsr = _num(seg, 'z start right', zer)
            zel = _num(seg, 'z end left', zel)
            zer = _num(seg, 'z end right', zer)
            zs = _num(seg, 'z start')
            ze = _num(seg, 'z end')
            grade = _num(seg, 'grade', grade)
            if zs is not None:
                zsl = zsr = zs
            else:
                zs = (zsl + zsr) / 2.0
            if ze is not None:
                zel = zer = ze
            elif grade is not None:
                ze = zs + length * grade
            else:
                ze = (zel + zer) / 2.0
            bks = _num(seg, 'banking start', math.atan2(zsl - zsr, width))
            bke = _num(seg, 'banking end', math.atan2(zel - zer, width))
            dz = math.tan(bks) * width / 2.0
            zsl, zsr = zs + dz, zs - dz
            dz = math.tan(bke) * width / 2.0
            zel, zer = ze + dz, ze - dz
            if profil == 'spline':
                stl = _num(seg, 'profil start tangent left', etl)
                etl = _num(seg, 'profil end tangent left', etl)
                stren = _num(seg, 'profil start tangent right', etr)
                etr = _num(seg, 'profil end tangent right', etr)
                st_ = _num(seg, 'profil start tangent')
                et_ = _num(seg, 'profil end tangent')
                if st_ is not None:
                    stl = stren = st_
                if et_ is not None:
                    etl = etr = et_
            else:
                stl = etl = (zel - zsl) / length if length else 0.0
                stren = etr = (zer - zsr) / length if length else 0.0
            if not prof:
                prof.append((0.0, zs))            # z at the start line
            for i in range(1, steps + 1):
                u = i / steps
                prof.append((cur_len, 0.5 * (_spline(zsl, zel, stl * length, etl * length, u)
                                             + _spline(zsr, zer, stren * length, etr * length, u))))
        rad = r
        for _ in range(steps):
            if t == 'str':
                out.append((cur_len, 0.0))
            else:
                k = 1.0 / rad
                out.append((cur_len, k if t == 'lft' else -k))
                rad += dr
    return width, out


def header_copyright(path):
    """'copyright : ...' line of the xml header comment (author of the track file)."""
    raw = open(path, 'rb').read()
    try:
        text = raw.decode('utf-8')
    except UnicodeDecodeError:
        text = raw.decode('latin-1')
    for line in text.splitlines():
        m = re.match(r'\s*copyright\s*:\s*(.*\S)', line, re.I)
        if m:
            return m.group(1)
    return ''


def merge(segs):
    """Merge consecutive pieces with the same curvature; round for a compact file
    (length 1 mm, curvature 6 significant digits)."""
    out = []
    for l, k in segs:
        if l <= 0.0:
            continue
        if out and out[-1][1] == k:
            out[-1][0] += l
        else:
            out.append([l, k])
    return [[round(l, 3), float('%.6g' % k)] for l, k in out]


def profile_points(prof):
    """Spec 0032: (length, z at the end) pieces (the first one: (0, z at the start line))
    -> [[s, z], ...] from s = 0 to the lap length; points where the slope does not change
    are left out (the profile is linear between the points). s rounded to 1 mm, z to 0.1 mm."""
    pts = [[0.0, prof[0][1] if prof else 0.0]]
    s = 0.0
    for l, z in prof:
        if l <= 0.0:
            continue
        s += l
        pts.append([s, z])
    out = [pts[0]]
    for i in range(1, len(pts) - 1):
        (s0, z0), (s1, z1), (s2, z2) = out[-1], pts[i], pts[i + 1]
        if abs((z2 - z1) / (s2 - s1) - (z1 - z0) / (s1 - s0)) > 1e-6:
            out.append(pts[i])
    if len(pts) > 1:
        out.append(pts[-1])
    return [[round(s, 3), round(z, 4)] for s, z in out]


def vertical_kinks(pts, L):
    """Spec 0032 (report only): slope change (rad, > 0 = sag / dip, < 0 = crest) at every
    profile point, the lap closed over the start line."""
    n = len(pts)
    out = []
    for i in range(n - 1):
        s0, z0 = pts[i - 1] if i else (pts[-2][0] - L, pts[-2][1])
        s1, z1 = pts[i]
        s2, z2 = pts[i + 1]
        if s1 - s0 > 0 and s2 - s1 > 0:
            out.append((s1, (z2 - z1) / (s2 - s1) - (z1 - z0) / (s1 - s0)))
    return out


def build(root):
    tracks = {}
    for xp in sorted(glob.glob(os.path.join(root, '*', '*', '*.xml'))):
        name = os.path.basename(os.path.dirname(xp))
        cat = os.path.basename(os.path.dirname(os.path.dirname(xp)))
        if os.path.basename(xp)[:-4] != name:
            continue
        prof = []
        try:
            width, segs = track_segments(xp, prof)
        except Exception as why:            # a broken / unusual file: skip it, say so
            print('skip %s/%s: %s' % (cat, name, why), file=sys.stderr)
            continue
        L = sum(l for l, _ in segs)
        turn = sum(l * k for l, k in segs)
        zp = profile_points(prof)
        tracks['%s/%s' % (cat, name)] = {
            'len': round(L, 3), 'width': round(width, 3), 'turn': round(turn, 5),
            'copyright': header_copyright(xp), 'segs': merge(segs), 'z': zp}
        kinks = vertical_kinks(zp, L)
        print('%-18s len %8.2f  width %5.1f  turn %+7.3f rad  pieces %4d  z %6.1f..%5.1f m (end %+.2f)  '
              'kink max sag %+.3f crest %+.3f' % (
                  '%s/%s' % (cat, name), L, width, turn, len(tracks['%s/%s' % (cat, name)]['segs']),
                  min(z for _, z in zp), max(z for _, z in zp), zp[-1][1],
                  max([k for _, k in kinks] or [0.0]), min([k for _, k in kinks] or [0.0])))
    return tracks


def check(csvs, db_path, without_self=False, params=None):
    """Replay --log CSVs through the driver's map and track recognition (spec 0030).
    without_self: the log's own track is removed from the database (false positives)."""
    import csv
    import time
    sys.path.insert(0, os.path.dirname(HERE))
    import snakeoil3_gym as so
    db = so.mapdb_load(db_path)
    if not db:
        sys.exit('cannot read %s' % db_path)
    for cp in csvs:
        base = os.path.basename(cp)[:-4]
        cat, _, name = base.partition('_')
        key = '%s/%s' % (cat, name)
        so.MAPDB = dict(db)
        if without_self:
            so.MAPDB.pop(key, None)
        rows = list(csv.DictReader(open(cp)))
        P = so.load_params(params) if params else dict(so.DEFAULT_PARAMS)
        P['map_on'] = 1.0
        P['map_db'] = max(1.0, P['map_db'])
        st = {}
        found = None
        dfs_max = max(float(r['distFromStart']) for r in rows)
        t_max = 0.0
        width = so.TRACK_WIDTH_DEFAULT
        for i, r in enumerate(rows):
            S = {k: float(r[k]) for k in ('distFromStart', 'distRaced', 'speedX', 'speedY', 'trackPos',
                                          'angle', 'damage')}
            S['track'] = [float(r['track_%d' % j]) for j in range(19)]
            if 'mapdb' not in st or st['mapdb']['state'] == 'search':
                # track width estimate as in drive_example() (set from the database once recognised)
                _, w = so.corner_radius(S['track'], S['angle'], st.get('track_width', width))
                if w is not None:
                    st['track_width'] = st.get('track_width', width) + so.TRACK_WIDTH_RATE * (
                        w - st.get('track_width', width))
            t0 = time.perf_counter()
            so.map_observe(st, P, S, False)
            t_max = max(t_max, time.perf_counter() - t0)
            D = st.get('mapdb')
            if found is None and D is not None and D['state'] in ('build', 'on'):
                found = (D['track'], S['distFromStart'], float(r['distRaced']), i)
        D = st.get('mapdb') or {}
        ent = db.get(key)
        print('%-16s len xml %s, max dfs %.2f | recognised %s | end: %s %s (%s), worst window rms %.4f, '
              'slowest step %.1f ms' % (
                  key, '%.2f' % ent['len'] if ent else '-', dfs_max,
                  ('%s at dfs %.0f (raced %.0f m, step %d)' % found) if found else 'no',
                  D.get('state'), D.get('track'), D.get('why'), D.get('win_max', 0.0), t_max * 1000))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--root', default=DEFAULT_ROOT, help='TORCS tracks directory [%(default)s]')
    ap.add_argument('--out', default=DEFAULT_OUT, help='output JSON [%(default)s]')
    ap.add_argument('--check', nargs='+', metavar='CSV', help='replay driver logs against --db')
    ap.add_argument('--db', default=DEFAULT_OUT, help='database for --check [%(default)s]')
    ap.add_argument('--without-self', action='store_true',
                    help='--check: remove the log\'s own track from the database (false positives)')
    ap.add_argument('--params', default=None, help='--check: driver params JSON (map_db forced >= 1)')
    a = ap.parse_args()
    if a.check:
        check(a.check, a.db, a.without_self, a.params)
        return
    tracks = build(a.root)
    if not tracks:
        sys.exit('no tracks under %s' % a.root)
    data = {
        'format': 1,
        '_source': 'Generated by tools/build_track_maps.py from the TORCS 1.3.7 track files '
                   '(tracks/<category>/<name>/<name>.xml, Main Track segments) of the HPC image '
                   '(hpc/torcs-env.def). len/width m, segs = [length m, curvature 1/m (> 0 = left)] '
                   'from the start line along distFromStart; z = [s m, centre-line elevation m] points, '
                   'linear between them.',
        '_license': 'Derived from TORCS track files: GPL v2 or later; authors per track in "copyright" '
                    '(from the track file header).',
        'tracks': tracks,
    }
    folder = os.path.dirname(a.out)
    if folder and not os.path.isdir(folder):
        os.makedirs(folder)
    with open(a.out, 'w', encoding='utf-8', newline='\n') as f:
        json.dump(data, f, separators=(',', ':'), sort_keys=True)
        f.write('\n')
    print('%d tracks -> %s (%d bytes)' % (len(tracks), a.out, os.path.getsize(a.out)))


if __name__ == '__main__':
    main()
