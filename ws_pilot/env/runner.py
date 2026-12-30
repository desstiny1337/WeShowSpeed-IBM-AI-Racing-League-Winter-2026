"""Start our private TORCS copy, run one episode with a controller, always stop only our own PID."""
import subprocess
import time
import os
from pathlib import Path

from ws_pilot.env.scr_client import SCRClient

TORCS_DIR = Path(os.environ.get("TORCS_DIR", r"C:\RaceYourCode\torcs_test"))
RACE_XML = Path(__file__).resolve().parents[2] / "runs" / "env" / "race_corkscrew.xml"


def run_episode(controller, port=3001, max_steps=2000, race_xml=RACE_XML, startup_timeout=60, stop=None,
                udp_timeout_us=1000000):
    """controller(sensors) -> dict(accel, brake, gear, steer). Returns dict with result/step count/last sensors.
    stop(sensors) -> True ends the episode early with status 'done' (e.g. after N laps)."""
    # -t: scr_server UDP reply timeout in microseconds; large value = lockstep (deterministic) stepping
    proc = subprocess.Popen([str(TORCS_DIR / "wtorcs.exe"), "-t", str(int(udp_timeout_us)),
                             "-r", str(race_xml).replace("\\", "/")],
                            cwd=str(TORCS_DIR), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    res = {"status": "infra_fail", "steps": 0, "last": None}
    c = SCRClient(port=port)
    try:
        time.sleep(3)
        if not c.connect(tries=startup_timeout):
            return res
        while res["steps"] < max_steps:
            s = c.recv()
            if s is None:
                res["status"] = "infra_timeout"
                break
            if "_shutdown" in s or "_restart" in s:
                res["status"] = "server_end"
                break
            res["steps"] += 1
            res["last"] = s
            if stop is not None and stop(s):
                res["status"] = "done"
                break
            c.send(**controller(s))
        else:
            res["status"] = "ok"
        if res["status"] in ("ok", "done"):
            c.send(meta=1)  # ask server to end the race cleanly
    finally:
        res["drained"] = c.drained
        c.close()
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                proc.kill()
    return res
