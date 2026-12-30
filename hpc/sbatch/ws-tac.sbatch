#!/bin/bash
#SBATCH --job-name=ws-tac
#SBATCH --partition=cpu_short
#SBATCH --nodes=1
#SBATCH --ntasks-per-node=1
#SBATCH --exclusive
#SBATCH --time=01:50:00
#SBATCH --output=/mnt/home/pahrke883/ws_pilot/runs/%x-%j.out
# C22: diagonal CMA-ES over the traffic parameters of weshowspeed.py (ws_pilot/learn/tac_es.py), one node.
# Env: TAC_TAG, MINUTES (80), WORKERS (128), LAM, SCN, SEED. Cost: 256 cores x walltime (~470 core-h).
BASE=$HOME/ws_pilot; CODE=$BASE/code
RUN=$BASE/runs/tac/${TAC_TAG:-tac1}; mkdir -p "$RUN"
W=${TMPDIR:-/tmp}/ws-tac-$SLURM_JOB_ID; mkdir -p "$W"
trap 'rm -rf "$W"' EXIT
getent passwd "$(id -u)" >/dev/null 2>&1 || { echo "NODE_APPTAINER_FAIL on $(hostname)"; exit 75; }
export PYTHONUNBUFFERED=1
python3 $CODE/ws_pilot/learn/tac_es.py search --sif $BASE/torcs-env.sif --file $CODE/weshowspeed.py --run-dir "$RUN" \
    --start $CODE/ws_pilot/models/${START_FILE:-tactics_tuned.json} --work "$W" --workers ${WORKERS:-128} --minutes ${MINUTES:-80} --lam ${LAM:-40} --scn ${SCN:-24} --seed ${SEED:-1}
echo "exit $?"
