#!/bin/bash
#SBATCH --job-name=ws-scale
#SBATCH --partition=cpu_short
#SBATCH --nodes=1
#SBATCH --ntasks=1
#SBATCH --exclusive
#SBATCH --time=00:08:00
#SBATCH --array=0-4
#SBATCH --output=/mnt/home/pahrke883/ws_pilot/runs/%x-%A_%a.out
# Масштабирование. Задачи массива (каждая на своём --exclusive узле):
#   0: 1 воркер   1: 4 воркера   2: 8 воркеров   3: 10 воркеров (максимум на узел: порты 3001-3010)
#   4: "16" = задачи 2 и 4 вместе (8+8 на двух узлах, суммируются в summarize_scale.py)
# Эпизод: эксперт, 1 круг corkscrew. RAM узла семплируется каждые 2 с (MemAvailable).
BASE=$HOME/ws_pilot
TABLE=(1 4 8 10 8); N=${TABLE[$SLURM_ARRAY_TASK_ID]}
OUT=$BASE/runs/ws-scale-$SLURM_ARRAY_JOB_ID/n${N}_t$SLURM_ARRAY_TASK_ID
mkdir -p "$OUT"
( while true; do echo "$(date +%s) $(awk '/MemTotal/{t=$2}/MemAvailable/{a=$2}END{print t, a}' /proc/meminfo)"; sleep 2; done ) >"$OUT/mem.txt" &
MPID=$!
T0=$(date +%s)
MODE=expert bash $BASE/code/hpc/scripts/run_workers.sh "$OUT" $N "corkscrew" 1 8000
echo "total_wall_s=$(( $(date +%s) - T0 )) nproc=$(nproc)" | tee "$OUT/job.txt"
kill $MPID 2>/dev/null
