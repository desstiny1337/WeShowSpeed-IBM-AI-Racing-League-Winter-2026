"""Smoke test: connect, drive a naive controller for N steps, print key sensors."""
import sys
from ws_pilot.env.scr_client import SCRClient

port = int(sys.argv[1]) if len(sys.argv) > 1 else 3001
steps = int(sys.argv[2]) if len(sys.argv) > 2 else 600
c = SCRClient(port=port)
print("connected:", c.connect(), flush=True)
n = 0
while n < steps:
    s = c.recv()
    if s is None:
        print("timeout"); break
    if "_shutdown" in s or "_restart" in s:
        print("server says", s); break
    n += 1
    steer = (s["angle"] - s["trackPos"] * 0.3) / 0.785
    spd = s["speedX"]
    c.send(accel=0.6 if spd < 60 else 0.0, gear=max(1, min(6, int(spd // 45) + 1)), steer=max(-1, min(1, steer)))
    if n % 100 == 1:
        print("n=%d t=%.1f speedX=%.1f trackPos=%.2f dist=%.0f dmg=%d tracklen=%d" % (
            n, s["curLapTime"], spd, s["trackPos"], s["distRaced"], s["damage"], len(s["track"])), flush=True)
c.close()
