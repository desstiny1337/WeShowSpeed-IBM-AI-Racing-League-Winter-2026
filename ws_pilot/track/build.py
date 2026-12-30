"""CLI: build track JSON + SVG maps + validation table.

  python -m ws_pilot.track.build --all
  python -m ws_pilot.track.build --tracks corkscrew aalborg
"""
import argparse
import json
import math
import os
import sys

from ws_pilot.track import parse, validate

MAPS_DIR = os.path.join(validate.RUNS_DIR, "maps")
ROUND = 4  # decimals kept in JSON arrays
K_FULL = 1.0 / 40.0  # curvature mapped to full red on the map


def _color(k):
    t = min(abs(k) / K_FULL, 1.0)
    r = int(255 * t)
    b = int(255 * (1 - t))
    return "#%02x40%02x" % (r, b)


def write_svg(tr, path, size=900):
    xs, ys = tr["x"], tr["y"]
    hd, w = tr["heading"], tr["width"]
    lx, ly, rx, ry = [], [], [], []
    for i in range(len(xs)):
        nx, ny = -math.sin(hd[i]), math.cos(hd[i])
        lx.append(xs[i] + nx * w[i] / 2.0)
        ly.append(ys[i] + ny * w[i] / 2.0)
        rx.append(xs[i] - nx * w[i] / 2.0)
        ry.append(ys[i] - ny * w[i] / 2.0)
    allx, ally = lx + rx, ly + ry
    x0, x1, y0, y1 = min(allx), max(allx), min(ally), max(ally)
    sc = (size - 40) / max(x1 - x0, y1 - y0, 1.0)

    def P(x, y):  # flip y so that north is up
        return "%.1f,%.1f" % (20 + (x - x0) * sc, 20 + (y1 - y) * sc)

    o = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" '
         'viewBox="0 0 %d %d"><rect width="100%%" height="100%%" fill="white"/>'
         % (size, size, size, size)]
    for X, Y in ((lx, ly), (rx, ry)):
        o.append('<polyline fill="none" stroke="#999" stroke-width="1" points="%s"/>'
                 % " ".join(P(a, b) for a, b in zip(X, Y)))
    ks = tr["curvature"]
    for i in range(len(xs) - 1):
        o.append('<line x1="%s" y1="%s" x2="%s" y2="%s" stroke="%s" stroke-width="2.5"/>'
                 % (P(xs[i], ys[i]).split(",")[0], P(xs[i], ys[i]).split(",")[1],
                    P(xs[i + 1], ys[i + 1]).split(",")[0], P(xs[i + 1], ys[i + 1]).split(",")[1],
                    _color(ks[i])))
    segs = tr.get("segments", [])
    every = 1 if len(segs) <= 100 else 5
    for n, sg in enumerate(segs):
        if n % every:
            continue
        i = min(int(sg["s0"] / tr["step"]), len(xs) - 1)
        px, py = P(xs[i], ys[i]).split(",")
        o.append('<text x="%s" y="%s" font-size="9" fill="#060">%d</text>' % (px, py, n + 1))
    sx, sy = P(xs[0], ys[0]).split(",")
    o.append('<circle cx="%s" cy="%s" r="6" fill="none" stroke="black" stroke-width="2"/>' % (sx, sy))
    o.append('<text x="12" y="16" font-size="14">%s  L=%.0f m  start=circle  '
             'red=tight curvature  numbers=segment index</text>' % (tr["name"], tr["length"]))
    o.append("</svg>")
    with open(path, "w") as f:
        f.write("\n".join(o))


def _round_arrays(tr):
    out = {}
    for k, v in tr.items():
        if isinstance(v, list) and v and isinstance(v[0], float):
            out[k] = [round(a, ROUND) for a in v]
        else:
            out[k] = v
    return out


def build_one(name, step=1.0):
    with open(parse.xml_path(name), "r", encoding="utf-8", errors="replace") as f:
        tr = parse.parse_xml_text(f.read(), name, step)
    os.makedirs(parse.DATA_DIR, exist_ok=True)
    os.makedirs(MAPS_DIR, exist_ok=True)
    with open(os.path.join(parse.DATA_DIR, name + ".json"), "w") as f:
        json.dump(_round_arrays(tr), f, separators=(",", ":"))
    write_svg(tr, os.path.join(MAPS_DIR, name + ".svg"))
    return tr


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--all", action="store_true")
    ap.add_argument("--tracks", nargs="*", default=[])
    ap.add_argument("--step", type=float, default=1.0)
    a = ap.parse_args(argv)
    names = parse.list_tracks() if a.all else a.tracks
    if not names:
        ap.error("give --all or --tracks")
    hdr = ("track", "L,m", "nseg", "close,m", "dHead,deg", "minR,m", "wmax/wmin", "logLmax", "steer==k%")
    print("%-11s %8s %5s %8s %9s %7s %9s %8s %10s" % hdr)
    lines = []
    for n in names:
        tr = build_one(n, a.step)
        st = validate.stats(tr)
        c = tr["closure"]
        ll = validate.lap_length_from_logs(n)
        fr, cnt = validate.steer_sign_check(tr)
        line = "%-11s %8.1f %5d %8.2f %9.2f %7.1f %4.0f/%-4.0f %8s %10s%s" % (
            n, tr["length"], len(tr["segments"]), c["dist"], c["dheading_deg"],
            st["min_radius"], st["wmax"], st["wmin"],
            "-" if ll is None else "%.1f" % ll,
            "-" if fr is None else "%.0f(%d)" % (fr * 100, cnt),
            "" if validate.closure_ok(tr) else "  <-- NOT CLOSED")
        print(line)
        lines.append(line)
    with open(os.path.join(MAPS_DIR, "summary.txt"), "w") as f:
        f.write("\n".join(lines) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
