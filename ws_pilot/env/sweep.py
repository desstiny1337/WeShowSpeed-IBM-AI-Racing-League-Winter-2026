"""Small grid/one-at-a-time sweep: python -m ws_pilot.env.sweep --tracks a b --cfg "k=v k=v" "k=v" ...
Prints one line per config: per-track (sum of lap times, damage, outs) and total; JSON to runs/eval/."""
import argparse
import json
import time

from ws_pilot.env.evaluate import evaluate, EVAL_DIR


def parse(cfg):
    ov = {}
    for kv in cfg.split():
        k, v = kv.split("=")
        ov[k] = int(v) if v.lstrip("-").isdigit() else float(v)
    return ov


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tracks", nargs="+", default=["corkscrew"])
    ap.add_argument("--laps", type=int, default=3)
    ap.add_argument("--base", default="")
    ap.add_argument("--cfg", nargs="+", default=[""])
    ap.add_argument("--tag", default="sweep")
    a = ap.parse_args()
    allres = []
    for cfg in a.cfg:
        ov = parse(a.base)
        ov.update(parse(cfg))
        parts, tot, bad = [], 0.0, 0
        for tr in a.tracks:
            r = evaluate(tr, a.laps, ov)
            allres.append(dict(cfg=cfg, **{k: r[k] for k in r if k != "params"}))
            ok = r["laps_done"] == a.laps and r["damage"] == 0 and r["outs"] == 0
            bad += not ok
            t = sum(r["lap_times"])
            tot += t
            parts.append("%s:%.2f/%d/%d" % (tr[:6], t, r["damage"], r["outs"]))
            time.sleep(1)
        print("%-40s %s TOT=%.2f BAD=%d" % (cfg or "<base>", " ".join(parts), tot, bad), flush=True)
    with open(EVAL_DIR / ("%s_%s.json" % (a.tag, time.strftime("%Y%m%d_%H%M%S"))), "w") as f:
        json.dump(allres, f, indent=1)


if __name__ == "__main__":
    main()
