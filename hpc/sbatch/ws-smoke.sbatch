#!/bin/bash
#SBATCH --job-name=ws-smoke
#SBATCH --partition=cpu_short
#SBATCH --nodes=1
#SBATCH --ntasks=1
#SBATCH --exclusive
#SBATCH --cpus-per-task=4
#SBATCH --time=00:10:00
#SBATCH --output=/mnt/home/pahrke883/ws_pilot/runs/%x-%j.out
# Аккаунт не указан: если потребуется -- узнать: sacctmgr недоступен, см. README (scontrol/sbatch ошибка).
set -u
BASE=$HOME/ws_pilot
SIF=$BASE/torcs-env.sif
CODE=$BASE/code
for IDX in 0 1; do                         # idx=0 -> 300 шагов (ожидаем 3001); idx=1 -> 50 шагов (ожидаем 3002)
  STEPS=300; [ "$IDX" = 1 ] && STEPS=50
  W=${TMPDIR:-/tmp}/ws-smoke-$SLURM_JOB_ID-$IDX; mkdir -p "$W"
  echo "##### IDX=$IDX"
  apptainer exec --cleanenv --home "$W" --bind "$CODE:$CODE" --bind "$W:$W" "$SIF" \
    env CODE="$CODE" WORK="$W" bash "$CODE/hpc/scripts/run_episode.sh" $IDX $STEPS
  echo "IDX=$IDX exit=$?"
  tail -n 15 "$W/torcs.out"
  cp "$W/torcs.out" "$BASE/runs/ws-smoke-$SLURM_JOB_ID-idx$IDX.torcs.out" 2>/dev/null
done
