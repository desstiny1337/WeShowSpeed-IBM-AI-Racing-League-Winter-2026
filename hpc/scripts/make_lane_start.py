"""C21: start vectors of the overtaking lanes (speed x0.85 of the physics table) with the controller parameters of a racing-line
result (its "x" block). usage: python make_lane_start.py [winner.json]  -> models/line_opt/corkscrew_lane_{L,R}_start.json"""
import json
import math
import sys
from pathlib import Path

LO_DIR = Path(__file__).resolve().parents[2] / "ws_pilot" / "models" / "line_opt"
K, LENGTH = 132, 3608.450045078824
x = json.loads(Path(sys.argv[1]).read_text()).get("x") if len(sys.argv) > 1 else None
for tag in ("L", "R"):
    p = {"version": 1, "track": "corkscrew", "K": K, "length": LENGTH, "v": [math.log(0.85)] * K, "d": [0.0] * K, "meta": {}}
    if x:
        p["x"] = x
    (LO_DIR / ("corkscrew_lane_%s_start.json" % tag)).write_text(json.dumps(p))
    print("lane", tag, "controller params:", "from " + sys.argv[1] if x else "current")
