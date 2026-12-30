"""Stage 0A check: N back-to-back automatic episodes; prints ok/fail per episode."""
import sys
import time
from ws_pilot.env.runner import run_episode


def naive(s):
    spd = s["speedX"]
    steer = (s["angle"] - s["trackPos"] * 0.3) / 0.785
    return dict(accel=0.6 if spd < 60 else 0.0, gear=max(1, min(6, int(spd // 45) + 1)),
                steer=max(-1.0, min(1.0, steer)))


n = int(sys.argv[1]) if len(sys.argv) > 1 else 3
steps = int(sys.argv[2]) if len(sys.argv) > 2 else 300
ok = 0
for i in range(n):
    t = time.time()
    r = run_episode(naive, max_steps=steps)
    good = r["status"] == "ok" and r["last"] is not None
    ok += good
    print("ep %d: %s steps=%d dist=%.0f wall=%.1fs" % (
        i + 1, r["status"], r["steps"], r["last"]["distRaced"] if r["last"] else -1, time.time() - t), flush=True)
    time.sleep(2)
print("OK %d/%d" % (ok, n))
