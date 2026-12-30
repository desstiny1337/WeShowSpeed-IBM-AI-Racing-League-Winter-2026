"""Сводка line_opt по трассам из final_seg.json (на кластере, stdlib). usage: python3 lopt_sum.py RUN_DIR OUT_JSON"""
import glob
import json
import os
import sys

run, out = sys.argv[1], sys.argv[2]
res = {}
for f in sorted(glob.glob(os.path.join(run, "*", "final_seg.json"))):
    t = os.path.basename(os.path.dirname(f))
    try:
        d = json.load(open(f))
    except Exception as e:
        res[t] = {"error": str(e)}
        continue
    b, o = d.get("baseline", {}), d.get("optimised", {})
    res[t] = {"accepted": d.get("accepted"), "reason": d.get("reason"), "base_laps": b.get("laps"), "opt_laps": o.get("laps"),
              "base_dmg": b.get("damage"), "opt_dmg": o.get("damage"), "base_outs": b.get("outs"), "opt_outs": o.get("outs"),
              "base_tp": b.get("max_tp"), "opt_tp": o.get("max_tp"), "keys": sorted(d.keys())}
json.dump(res, open(out, "w"), indent=1)
print(len(res), "tracks")
