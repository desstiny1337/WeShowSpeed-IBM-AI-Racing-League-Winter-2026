"""Preflight of ws-lap1: one episode of the start vector through the real worker chain; exit 6 if it does not finish cleanly.
usage: lap1_preflight.py EXCHANGE START_JSON name=value...  (Python 3.9, numpy, PYTHONPATH=$CODE)"""
import json
import sys

from ws_pilot.learn import line_opt as LO
from ws_pilot.learn.backends import ClusterBackend

ex, start = sys.argv[1], sys.argv[2]
mset = {k: float(v) for k, v in (kv.split("=") for kv in sys.argv[3:])}
be = ClusterBackend(ex, stall_s=600)
be.token = "preflight_" + be.token
pb = LO.Problem("corkscrew", be, laps=2, mset=mset)
(c, r), = pb.evaluate([LO.load("corkscrew", start)])
print("preflight", json.dumps(LO.brief(r, 2, c)), "skips=%s" % r.get("skips"), "table_sig=%s" % pb.sig)
ok = r.get("status") == "done" and len(r.get("lap_times") or []) >= 2 and not r.get("outs") and not r.get("damage")
sys.exit(0 if ok else 6)
