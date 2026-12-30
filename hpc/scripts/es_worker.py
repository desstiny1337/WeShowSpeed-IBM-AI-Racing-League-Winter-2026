"""Хост-сторона воркеров ES (внутри sbatch, вне контейнера). Python 3.9, stdlib (+ ws_pilot только для --mock).
Слот idx (порт SCR 3001+idx): берёт задачу из <ex>/tasks (атомарный rename -> claimed/), запускает
apptainer ... es_episode.sh, пишет <ex>/results/<id>.json. Инфра-сбои (нет json, статус infra_*/server_end, rc 8/9)
повторяются до --retries раз. Остановка: файл <ex>/STOP или --deadline (epoch).
usage: es_worker.py --exchange DIR --slots 10 [--mock]"""
import argparse
import json
import os
import random
import shutil
import signal
import subprocess
import sys
import threading
import time

BASE = os.path.join(os.environ.get("HOME", "."), "ws_pilot")
INFRA = ("infra_fail", "infra_timeout", "server_end")


def claim(ex, slot, shuffle=False):
    td = os.path.join(ex, "tasks")
    try:
        names = sorted(n for n in os.listdir(td) if n.endswith(".json"))
    except OSError:
        return None
    if shuffle:                            # several coordinators on one exchange: no starvation by id order
        random.shuffle(names)
    for n in names:
        dst = os.path.join(ex, "claimed", "s%d__%s" % (slot, n))
        try:
            os.rename(os.path.join(td, n), dst)
        except OSError:
            continue                       # другой слот успел
        with open(dst) as f:
            return json.load(f)
    return None


def run_real(a, slot, task, attempt):
    w = os.path.join(a.tmp, "es-%s-%d" % (os.environ.get("SLURM_JOB_ID", "x"), slot))
    shutil.rmtree(w, ignore_errors=True)
    os.makedirs(w)
    with open(os.path.join(w, "task.json"), "w") as f:
        json.dump(task, f)
    port_idx, extra = slot, []
    if a.netns:                           # own network namespace per episode -> SCR ports 3001-3010 can repeat on one node
        port_idx, extra = slot % 10, ["--net", "--network", "none"]
    cmd = ["apptainer", "exec"] + extra + ["--cleanenv", "--home", w, "--bind", "%s:%s" % (a.code, a.code), "--bind", "%s:%s" % (w, w),
           a.sif, "env", "CODE=" + a.code, "WORK=" + w, "MODE=expert", "TRACK=" + task["track"], "LAPS=%d" % task["laps"],
           "OUT=" + os.path.join(w, "out.json"), "ES_TASK=" + os.path.join(w, "task.json"), "TORCS_OPTS=-t 1000000",
           "DNUM=%d" % (100 + slot),           # X display locks live in the shared /tmp: unique per slot
           "ES_BUILD=%d" % (task.get("driver") == "map"),   # map driver: es_episode.sh builds the line table in parallel to TORCS start-up
           "bash", os.path.join(a.code, "hpc/scripts/es_episode.sh"), str(port_idx), str(task.get("max_steps", 30000))]
    with open(os.path.join(w, "worker.log"), "w") as lg:
        p = subprocess.Popen(cmd, stdout=lg, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            rc = p.wait(timeout=a.task_timeout)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
            p.wait()
            rc = -9
    try:
        with open(os.path.join(w, "out.json")) as f:
            res = json.load(f)
    except Exception:
        res = {"status": "infra_fail", "laps_done": 0, "lap_times": []}
    res["rc"] = rc
    if rc in (8, 9, -9):
        res["status"] = "infra_fail"
        time.sleep(5)
    return res


def run_mock(a, slot, task, attempt):
    sys.path.insert(0, a.code)
    from ws_pilot.learn.backends import mock_episode
    time.sleep(a.mock_sleep)
    return mock_episode(task)


def slot_loop(a, slot):
    fn = run_mock if a.mock else run_real
    while not os.path.exists(os.path.join(a.exchange, "STOP")) and not (a.deadline and time.time() > a.deadline):
        task = claim(a.exchange, slot, a.shuffle)
        if task is None:
            time.sleep(0.5 + random.random())   # many slots on several nodes poll one NFS directory: spread the polls
            continue
        t0 = time.time()
        for attempt in range(a.retries + 1):
            res = fn(a, slot, task, attempt)
            if res.get("status") not in INFRA:
                break
        res.update(slot=slot, attempts=attempt + 1, worker_wall=round(time.time() - t0, 1))
        out = os.path.join(a.exchange, "results", task["id"] + ".json")
        with open(out + ".tmp", "w") as f:
            json.dump(res, f)
        os.replace(out + ".tmp", out)
        print("slot %d %s %s %s -> %s laps=%s t=%.0fs" % (slot, task["id"], task["track"], res.get("status"),
              res.get("lap_times"), res.get("laps_done"), time.time() - t0), flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--exchange", required=True)
    ap.add_argument("--slots", type=int, default=10)
    ap.add_argument("--code", default=os.path.join(BASE, "code"))
    ap.add_argument("--sif", default=os.path.join(BASE, "torcs-env.sif"))
    ap.add_argument("--tmp", default=os.environ.get("TMPDIR", "/tmp"))
    ap.add_argument("--deadline", type=float, default=0)
    ap.add_argument("--task-timeout", type=float, default=600)
    ap.add_argument("--retries", type=int, default=2)
    ap.add_argument("--mock", action="store_true")
    ap.add_argument("--mock-sleep", type=float, default=0.05)
    ap.add_argument("--netns", action="store_true", help="apptainer --net --network none per episode (slots may exceed 10)")
    ap.add_argument("--shuffle", action="store_true", help="claim tasks in random order")
    a = ap.parse_args()
    if not 1 <= a.slots <= (160 if a.netns else 10):
        sys.exit("slots 1..10 (ports 3001-3010), up to 160 with --netns")
    for d in ("tasks", "claimed", "results"):
        os.makedirs(os.path.join(a.exchange, d), exist_ok=True)
    ths = [threading.Thread(target=slot_loop, args=(a, i), daemon=True) for i in range(a.slots)]
    for t in ths:
        t.start()
    try:
        for t in ths:
            while t.is_alive():
                t.join(1.0)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
