"""Сводка кросс-проверки lo_r на ноутбуке: python hpc/scripts/xc_summary.py [--install]
--install копирует в ws_pilot/models/line_opt/<трасса>.json только трассы, где verdict.accepted и круг 1 лучше базы на ноутбуке
(corkscrew/wheel-1 уже стоят от локального робастного обучения и не перезаписываются)."""
import json, os, shutil, sys

D = "runs/line_opt_robust/xc_lo_r"
SKIP = {"corkscrew", "wheel-1"}
install = "--install" in sys.argv
rows = []
for fn in sorted(os.listdir(D)):
    if not fn.startswith("xc_"):
        continue
    x = json.load(open(os.path.join(D, fn)))
    t = x["track"]
    v = x.get("verdict") or {}
    lap = x["laptop"][0]["laps"] if x["laptop"] else []
    base = (x.get("base") or [{}])[0].get("laps") or []
    ens = [r["laps"][0] for r in x["ensemble"] if r["laps"]]
    gain1 = (base[0] - lap[0]) if lap and base else None
    gainb = (min(base) - min(lap)) if lap and base else None
    ok = bool(v.get("accepted")) and gain1 is not None and gain1 > 0.2
    rows.append((t, ok, lap, base, gain1, gainb, v.get("why", [])[:2], max(ens) if ens else None))
    if install and ok and t not in SKIP:
        shutil.copyfile(x["file"], "ws_pilot/models/line_opt/%s.json" % t)
for t, ok, lap, base, g1, gb, why, w in rows:
    print("%-11s %-9s lap1 %s base %s  d1=%s dbest=%s  %s" % (
        t, "ACCEPT" if ok else "reject", lap[:1], base[:1], "%.2f" % g1 if g1 is not None else "-",
        "%.2f" % gb if gb is not None else "-", "; ".join(why)))
