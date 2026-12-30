#!/bin/bash
#SBATCH --job-name=ws-lanes
#SBATCH --partition=cpu_short
#SBATCH --nodes=4
#SBATCH --ntasks-per-node=1
#SBATCH --exclusive
#SBATCH --time=03:10:00
#SBATCH --output=/mnt/home/pahrke883/ws_pilot/runs/%x-%j.out
# C21: left / right overtaking lanes of Corkscrew (own line and speed profile, controller params from the start file).
# Env: VARIANTS, LANES_TAG, MINUTES (150), SLOTS (120 per node), ENS_M (4).
BASE=$HOME/ws_pilot; CODE=$BASE/code
TAG=${LANES_TAG:-lanes}; RUN=$BASE/runs/lanes/$TAG; EX=$RUN/exchange
export PYTHONPATH=$CODE
mkdir -p "$RUN" "$EX"; rm -f "$EX/STOP"; rm -f "$EX"/tasks/* "$EX"/claimed/* "$EX"/results/* 2>/dev/null
SIF=$BASE/torcs-env.sif
PY="apptainer exec --cleanenv --home $RUN --bind $BASE:$BASE --env PYTHONPATH=$CODE $SIF python3"
MSET=${MSET:-"tc_slip_run=0.16 tc_slip=0.4 k_acc_m=3.5 launch_slip=20 launch_nodown=150 launch_clutch=0.65 launch_look_min=4 ang_max=0.9"}
SLOTS=${SLOTS:-120}; MINUTES=${MINUTES:-150}
VARIANTS=${VARIANTS:-"L1 L2 L3 R1 R2 R3"}
LO=$CODE/ws_pilot/models/line_opt
SEGC=$LO/corkscrew_lap2_A7.json
WIDE="--vk-hi 0.25 --dk-max 2.5 --edge 0.25"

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
    L1) LANE=1;  A="--algo seg --ds 27.35 --vk-hi 0.25 --dk-max 2.5 --edge 0.25 --laps 2 --w-rest 3.0 --seed 41 --start $LO/corkscrew_lane_L_start.json" ;;
    L2) LANE=1;  A="--algo cma --lam 64 --sigma0 0.25 --ds 27.35 --vk-hi 0.25 --dk-max 2.5 --edge 0.25 --laps 2 --w-rest 3.0 --seed 42 --start $LO/corkscrew_lane_L_start.json" ;;
    L3) LANE=1;  A="--algo seg --ds 55 --vk-hi 0.25 --dk-max 2.5 --edge 0.25 --laps 2 --w-rest 3.0 --seed 43 --start $LO/corkscrew_lane_L_start.json" ;;
    R1) LANE=-1; A="--algo seg --ds 27.35 --vk-hi 0.25 --dk-max 2.5 --edge 0.25 --laps 2 --w-rest 3.0 --seed 51 --start $LO/corkscrew_lane_R_start.json" ;;
    R2) LANE=-1; A="--algo cma --lam 64 --sigma0 0.25 --ds 27.35 --vk-hi 0.25 --dk-max 2.5 --edge 0.25 --laps 2 --w-rest 3.0 --seed 52 --start $LO/corkscrew_lane_R_start.json" ;;
    R3) LANE=-1; A="--algo seg --ds 55 --vk-hi 0.25 --dk-max 2.5 --edge 0.25 --laps 2 --w-rest 3.0 --seed 53 --start $LO/corkscrew_lane_R_start.json" ;;
    *) echo "unknown variant $n"; return ;;
  esac
  $PY -m ws_pilot.learn.line_opt --track corkscrew $A --backend cluster --exchange "$EX" --run-dir "$RUN/$n" \
      --minutes "$MINUTES" --mset $MSET lane=$LANE --robust --ens-m "${ENS_M:-4}" > "$RUN/$n.log" 2>&1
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
