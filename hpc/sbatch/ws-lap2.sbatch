#!/bin/bash
#SBATCH --job-name=ws-lap2
#SBATCH --partition=cpu_short
#SBATCH --nodes=4
#SBATCH --ntasks-per-node=1
#SBATCH --exclusive
#SBATCH --time=03:10:00
#SBATCH --output=/mnt/home/pahrke883/ws_pilot/runs/%x-%j.out
# C18: Corkscrew line_opt на НЕСКОЛЬКИХ узлах. Один пул воркеров на каждом узле (srun, общий exchange в $HOME, атомарный rename),
# координаторы вариантов — на первом узле. Старт от быстрых кандидатов C16 (segC / cmaE), границы шире, длиннее поиск,
# две цели: первый круг с места (laps 1 / w_rest 0.15) и быстрый круг (w_rest 1.0). Робастность (ансамбль M) как в C13/C16.
# Env: VARIANTS, LAP2_TAG, MINUTES (150), SLOTS (120 на узел), ENS_M (4).
BASE=$HOME/ws_pilot; CODE=$BASE/code
TAG=${LAP2_TAG:-lap2}; RUN=$BASE/runs/lap2/$TAG; EX=$RUN/exchange
export PYTHONPATH=$CODE
mkdir -p "$RUN" "$EX"; rm -f "$EX/STOP"; rm -f "$EX"/tasks/* "$EX"/claimed/* "$EX"/results/* 2>/dev/null
SIF=$BASE/torcs-env.sif
PY="apptainer exec --cleanenv --home $RUN --bind $BASE:$BASE --env PYTHONPATH=$CODE $SIF python3"
MSET=${MSET:-"tc_slip_run=0.16 tc_slip=0.4 k_acc_m=3.5"}
SLOTS=${SLOTS:-120}; MINUTES=${MINUTES:-150}
VARIANTS=${VARIANTS:-"A1 A2 A3 A4 A5 A6 A7 A8"}
LO=$CODE/ws_pilot/models/line_opt
SEGC=$LO/corkscrew_lap1_segC.json; CMAE=$LO/corkscrew_lap1_cmaE.json
WIDE="--vk-hi 0.2 --dk-max 2.2 --edge 0.3"

getent passwd "$(id -u)" >/dev/null 2>&1 && $PY -c "import numpy, sys; print('node ok', sys.version.split()[0])" || { echo "NODE_APPTAINER_FAIL on $(hostname)"; exit 75; }
apptainer exec --net --network none --cleanenv "$SIF" python3 -c "import socket as s; a=s.socket(s.AF_INET,s.SOCK_DGRAM); a.bind(('127.0.0.1',3001)); a.settimeout(3); b=s.socket(s.AF_INET,s.SOCK_DGRAM); b.sendto(b'x',('127.0.0.1',3001)); a.recv(1); print('netns ok')" \
  || { echo "NETNS_UNAVAILABLE"; exit 76; }

DEADLINE=$(( $(date +%s) + (MINUTES + 25) * 60 ))
srun --overlap --nodes=$SLURM_NNODES --ntasks-per-node=1 -o "$RUN/workers-%j-%n.log" \
    python3 $CODE/hpc/scripts/es_worker.py --exchange "$EX" --slots "$SLOTS" --shuffle --netns --code "$CODE" --sif "$SIF" \
    --deadline $DEADLINE &
WPID=$!
trap 'touch "$EX/STOP"; kill $WPID 2>/dev/null' EXIT

$PY $CODE/hpc/scripts/lap1_preflight.py "$EX" "$SEGC" $MSET || { echo "PREFLIGHT_FAIL: see $RUN/workers-*.log"; exit 6; }

run_variant() {
  local n=$1 A
  case $n in
    A1) A="--algo seg --laps 1 --seed 11 $WIDE --ds 27.35 --start $SEGC" ;;                        # lap 1, from segC
    A2) A="--algo seg --laps 2 --w-rest 1.0 --seed 12 $WIDE --ds 27.35 --start $SEGC" ;;           # flying lap weight = lap 1
    A3) A="--algo cma --laps 2 --w-rest 0.3 --seed 13 --lam 64 --sigma0 0.2 $WIDE --ds 27.35 --start $SEGC" ;;
    A4) A="--algo cma --laps 2 --w-rest 1.0 --seed 14 --lam 64 --sigma0 0.2 $WIDE --ds 27.35 --start $CMAE" ;;
    A5) A="--algo seg --laps 2 --w-rest 0.5 --seed 15 $WIDE --ds 18.2 --start $SEGC" ;;            # denser nodes, K~198
    A6) A="--algo seg --laps 1 --seed 16 $WIDE --ds 27.35 --start $CMAE" ;;
    A7) A="--algo cma --laps 2 --w-rest 0.5 --seed 17 --lam 64 --sigma0 0.25 --vk-hi 0.25 --dk-max 2.5 --edge 0.25 --ds 27.35 --start $SEGC" ;;
    A8) A="--algo seg --laps 2 --w-rest 0.5 --seed 18 --vk-hi 0.25 --dk-max 2.5 --edge 0.25 --ds 27.35 --start $SEGC" ;;
    *) echo "unknown variant $n"; return ;;
  esac
  $PY -m ws_pilot.learn.line_opt --track corkscrew $A --backend cluster --exchange "$EX" --run-dir "$RUN/$n" \
      --minutes "$MINUTES" --mset $MSET --robust --ens-m "${ENS_M:-4}" > "$RUN/$n.log" 2>&1
  echo "[$n] exit $? $(tail -n 2 "$RUN/$n.log" | tr '\n' ' ' | cut -c1-250)"
}
for v in $VARIANTS; do run_variant "$v" & PIDS="$PIDS $!"; done
wait $PIDS
touch "$EX/STOP"; wait $WPID
$PY -c "
import json, glob, os
for f in sorted(glob.glob('$RUN/*/final_*.json')):
    d = json.load(open(f)); o, e = d['optimised'], d['ens_optimised']
    print('%-3s nom %s dmg %s outs %s tp %s | ens lap1 mean %.3f worst %.3f tp %s | %s %s' % (os.path.basename(os.path.dirname(f)), o['laps'], o['damage'], o['outs'], o['max_tp'], e['laps'][0] if e['laps'] else 0, e['lap_worst'][0] if e['lap_worst'] else 0, e['max_tp'], d.get('accepted'), d.get('reason')))
" | tee "$RUN/summary.txt"
