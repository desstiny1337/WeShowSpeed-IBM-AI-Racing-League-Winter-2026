"""Attach the expert pilot to an ALREADY RUNNING TORCS (GUI: Race -> Practice -> New Race, driver scr_server).

Usage: python -m ws_pilot.env.drive_live [port] [--params ws_pilot/models/es_full2_best.json]
       py -3.14 -m ws_pilot.env.drive_live --map corkscrew [--params general.json] [--no-per-track]   (MapDriver; needs numpy)
       --map takes models/es_map_per_track/<track>.json if it exists, else --params, else models/es_map_best.json.
       --map also applies models/line_opt/<track>.json (C12 per-node speed / offset corrections) if present; --no-line-opt disables.
Prints speed / lap info once a second; Ctrl+C to stop.
"""
import json
import sys

from ws_pilot.env.scr_client import SCRClient
from ws_pilot.expert.driver import ExpertDriver, make_params

argv = sys.argv[1:]
overrides = {}
map_ov = {}
params_arg = None
if "--params" in argv:
    i = argv.index("--params")
    params_arg = argv[i + 1]
    pj = json.load(open(argv[i + 1], encoding="utf-8"))
    overrides = pj["overrides"]
    map_ov = pj.get("map_overrides") or {}
    del argv[i:i + 2]
    print("ES params loaded (%d overrides, %d map overrides)" % (len(overrides), len(map_ov)))
track = None
use_line_opt = "--no-line-opt" not in argv
if not use_line_opt:
    argv.remove("--no-line-opt")
use_per_track = "--no-per-track" not in argv
if not use_per_track:
    argv.remove("--no-per-track")
if "--map" in argv:
    i = argv.index("--map")
    track = argv[i + 1]
    del argv[i:i + 2]
    from ws_pilot.learn.track_params import resolve
    rs = resolve(track, general=params_arg, use_per_track=use_per_track)
    overrides, map_ov = rs["overrides"] or overrides, rs["map_overrides"] or map_ov
    print("%s vector for %s (%s)" % (rs["source"], track, rs["path"]))
port = int(argv[0]) if argv else 3001
if track:
    from ws_pilot.expert.map_driver import MapDriver, load_line, make_map_params
    if map_ov:
        from ws_pilot.track.make_line import build_for
        tab = build_for(track, map_ov)
    else:
        tab = load_line(track, "v1")
    if tab is None:
        sys.exit("no line table for %s" % track)
    if use_line_opt:
        from ws_pilot.learn import line_opt as LO
        lo = LO.load(track)
        if lo is not None:
            tab = LO.apply_to_table(tab, lo)
            print("line_opt applied (K=%d)" % lo["K"])
    drv = MapDriver(make_params(**overrides), make_map_params(**map_ov), tab)
    print("MapDriver on %s" % track)
else:
    drv = ExpertDriver(make_params(**overrides) if overrides else None)
c = SCRClient(port=port)
print("waiting for TORCS on UDP %d (press New Race in TORCS) ..." % port, flush=True)
if not c.connect(tries=600):
    sys.exit("no TORCS answer")
print("connected, driving", flush=True)
n = 0
try:
    while True:
        s = c.recv()
        if s is None:
            continue
        if "_shutdown" in s or "_restart" in s:
            print("server:", s)
            break
        n += 1
        c.send(**drv(s))
        if n % 50 == 0:
            print("t=%6.1f speed=%5.1f km/h gear=%d dist=%7.0f dmg=%d last=%.2f" % (
                s["curLapTime"], s["speedX"], s["gear"], s["distRaced"], s["damage"], s["lastLapTime"]), flush=True)
except KeyboardInterrupt:
    pass
c.close()
