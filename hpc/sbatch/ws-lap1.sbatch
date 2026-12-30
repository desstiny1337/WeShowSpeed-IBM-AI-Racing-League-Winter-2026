#!/bin/bash
#SBATCH --job-name=ws-lap1
#SBATCH --partition=cpu_short
#SBATCH --nodes=1
#SBATCH --ntasks=1
#SBATCH --exclusive
#SBATCH --time=01:15:00
#SBATCH --output=/mnt/home/pahrke883/ws_pilot/runs/%x-%j.out
# Corkscrew: line_opt под ПЕРВЫЙ КРУГ С МЕСТА, старт от models/line_opt/corkscrew.json, рантайм-оверрайды файла сдачи (--mset).
# Несколько независимых вариантов (seg/cma, K, границы, seed) делят один пул воркеров на одном узле. Без --install.
# Env: VARIANTS (из segA segB segC segD cmaE cmaF), LAP1_TAG, MINUTES (55), SLOTS (96), NETNS (1: своя сеть на эпизод, >10 слотов),
#      MSET, ENS_M (4). Малый режим без netns: NETNS=0 SLOTS=10 + sbatch --cpus-per-task=24 --exclusive=user (см. push_lap1.ps1 -Small).
BASE=$HOME/ws_pilot; CODE=$BASE/code
TAG=${LAP1_TAG:-lap1}; RUN=$BASE/runs/lap1/$TAG; EX=$RUN/exchange
export PYTHONPATH=$CODE
mkdir -p "$RUN" "$EX"; rm -f "$EX/STOP"; rm -f "$EX"/tasks/* "$EX"/claimed/* "$EX"/results/* 2>/dev/null
SIF=$BASE/torcs-env.sif
PY="apptainer exec --cleanenv --home $RUN --bind $BASE:$BASE --env PYTHONPATH=$CODE $SIF python3"
MSET=${MSET:-"tc_slip_run=0.16 tc_slip=0.4 k_acc_m=3.5"}
NETNS=${NETNS:-1}; SLOTS=${SLOTS:-96}; MINUTES=${MINUTES:-55}
VARIANTS=${VARIANTS:-"segA segB segC segD cmaE cmaF"}
START=$CODE/ws_pilot/models/line_opt/corkscrew.json

getent passwd "$(id -u)" >/dev/null 2>&1 && $PY -c "import numpy, sys; print('node ok', sys.version.split()[0])" || { echo "NODE_APPTAINER_FAIL on $(hostname): resubmit with --exclude=$(hostname)"; exit 75; }

WFLAGS="--shuffle"
if [ "$NETNS" = 1 ]; then
  if apptainer exec --net --network none --cleanenv "$SIF" python3 -c "import socket as s; a=s.socket(s.AF_INET,s.SOCK_DGRAM); a.bind(('127.0.0.1',3001)); a.settimeout(3); b=s.socket(s.AF_INET,s.SOCK_DGRAM); b.sendto(b'x',('127.0.0.1',3001)); a.recv(1); print('netns ok')"; then
    WFLAGS="$WFLAGS --netns"
  else
    echo "NETNS_UNAVAILABLE: only 10 slots possible, an exclusive node would be wasted -> exit 76 (use push_lap1.ps1 -Small)"; exit 76
  fi
fi

python3 $CODE/hpc/scripts/es_worker.py --exchange "$EX" --slots "$SLOTS" $WFLAGS --code "$CODE" --sif "$SIF" \
    --deadline $(( $(date +%s) + (MINUTES + 18) * 60 )) > "$RUN/workers-$SLURM_JOB_ID.log" 2>&1 &
WPID=$!
trap 'touch "$EX/STOP"; kill $WPID 2>/dev/null' EXIT

$PY $CODE/hpc/scripts/lap1_preflight.py "$EX" "$START" $MSET || { echo "PREFLIGHT_FAIL: see $RUN/workers-$SLURM_JOB_ID.log"; exit 6; }

run_variant() {
  local n=$1 A
  case $n in
    segA) A="--algo seg --laps 1 --seed 1" ;;                                                   # as C13: K=66, vk<=0.06, |dk|<=1
    segB) A="--algo seg --laps 1 --seed 2 --vk-hi 0.12 --dk-max 1.6 --edge 0.35" ;;             # wider bounds (17 v / 21 d nodes sit on the C13 limits)
    segC) A="--algo seg --laps 1 --seed 3 --vk-hi 0.12 --dk-max 1.6 --edge 0.35 --ds 27.35" ;;     # denser nodes, K=132 (the resampled start keeps the lap time)
    segD) A="--algo seg --laps 1 --seed 4 --ds 27.35" ;;                                           # K=132, C13 bounds
    cmaE) A="--algo cma --laps 2 --w-rest 0.15 --seed 5 --lam 40 --sigma0 0.2 --vk-hi 0.12 --dk-max 1.6 --edge 0.35" ;;
    cmaF) A="--algo cma --laps 2 --w-rest 0.15 --seed 6 --lam 40 --sigma0 0.2" ;;
    *) echo "unknown variant $n"; return ;;
  esac
  $PY -m ws_pilot.learn.line_opt --track corkscrew $A --backend cluster --exchange "$EX" --run-dir "$RUN/$n" \
      --minutes "$MINUTES" --start "$START" --mset $MSET --robust --ens-m "${ENS_M:-4}" > "$RUN/$n.log" 2>&1
  echo "[$n] exit $? $(tail -n 2 "$RUN/$n.log" | tr '\n' ' ' | cut -c1-250)"
}
for v in $VARIANTS; do run_variant "$v" & PIDS="$PIDS $!"; done
wait $PIDS
touch "$EX/STOP"; wait $WPID
$PY -c "
import json, glob, os
for f in sorted(glob.glob('$RUN/*/final_*.json')):
    d = json.load(open(f)); o, e = d['optimised'], d['ens_optimised']
    print('%-5s nom %s dmg %s outs %s tp %s | ens lap1 mean %.3f worst %.3f tp %s | %s %s' % (os.path.basename(os.path.dirname(f)), o['laps'], o['damage'], o['outs'], o['max_tp'], e['laps'][0] if e['laps'] else 0, e['lap_worst'][0] if e['lap_worst'] else 0, e['max_tp'], d.get('accepted'), d.get('reason')))
" | tee "$RUN/summary.txt"
