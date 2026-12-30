#!/bin/bash
#SBATCH --job-name=ws-lap4
#SBATCH --partition=cpu_short
#SBATCH --nodes=4
#SBATCH --ntasks-per-node=1
#SBATCH --exclusive
#SBATCH --time=03:10:00
#SBATCH --output=/mnt/home/pahrke883/ws_pilot/runs/%x-%j.out
# C20: Corkscrew, flying-lap pace from B4 (lap 1 = flying + 3.5 s); brk_full added, finer speed nodes. Line AND controller parameters (--extra) with the C16 launch
# now inside the package. Env: VARIANTS, LAP4_TAG, MINUTES (150), SLOTS (120 per node), ENS_M (4).
BASE=$HOME/ws_pilot; CODE=$BASE/code
TAG=${LAP4_TAG:-lap4}; RUN=$BASE/runs/lap4/$TAG; EX=$RUN/exchange
export PYTHONPATH=$CODE
mkdir -p "$RUN" "$EX"; rm -f "$EX/STOP"; rm -f "$EX"/tasks/* "$EX"/claimed/* "$EX"/results/* 2>/dev/null
SIF=$BASE/torcs-env.sif
PY="apptainer exec --cleanenv --home $RUN --bind $BASE:$BASE --env PYTHONPATH=$CODE $SIF python3"
MSET=${MSET:-"tc_slip_run=0.16 tc_slip=0.4 k_acc_m=3.5 launch_slip=20 launch_nodown=150 launch_clutch=0.65 launch_look_min=4 ang_max=0.9"}
SLOTS=${SLOTS:-120}; MINUTES=${MINUTES:-150}
VARIANTS=${VARIANTS:-"B1 B2 B3 B4 B5 B6 B7 B8"}
LO=$CODE/ws_pilot/models/line_opt
SEGC=$LO/corkscrew_lap3_B4.json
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
    B1) A="--algo cma --lam 64 --extra --laps 2 --w-rest 1.0 --start $SEGC --vk-hi 0.35 --dk-max 2.8 --edge 0.25 --ds 27.35 --seed 61 --sigma0 0.2" ;;
    B2) A="--algo cma --lam 64 --extra --laps 2 --w-rest 1.0 --start $SEGC --vk-hi 0.35 --dk-max 2.8 --edge 0.25 --ds 27.35 --seed 62 --sigma0 0.4" ;;
    B3) A="--algo cma --lam 64 --extra --laps 2 --w-rest 1.0 --start $SEGC --vk-hi 0.35 --dk-max 2.8 --edge 0.25 --ds 13.7 --seed 63 --sigma0 0.2" ;;
    B4) A="--algo cma --lam 64 --extra --laps 2 --w-rest 1.0 --start $SEGC --vk-hi 0.35 --dk-max 2.8 --edge 0.25 --ds 13.7 --seed 64 --sigma0 0.35" ;;
    B5) A="--algo cma --lam 64 --extra --laps 2 --w-rest 1.0 --start $SEGC --vk-hi 0.35 --dk-max 2.8 --edge 0.25 --ds 13.7 --lam 96 --seed 65 --sigma0 0.25" ;;
    B6) A="--algo cma --lam 64 --extra --laps 2 --w-rest 1.0 --start $SEGC --vk-hi 0.35 --dk-max 2.8 --edge 0.25 --ds 27.35 --lam 128 --seed 66 --sigma0 0.3" ;;
    B7) A="--algo cma --lam 64 --extra --laps 2 --w-rest 1.0 --start $SEGC --vk-hi 0.35 --dk-max 2.8 --edge 0.25 --ds 20 --seed 67 --sigma0 0.3" ;;
    B8) A="--algo cma --lam 64 --extra --laps 2 --w-rest 1.0 --start $SEGC --vk-hi 0.35 --dk-max 2.8 --edge 0.25 --ds 55 --seed 68 --sigma0 0.3" ;;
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
