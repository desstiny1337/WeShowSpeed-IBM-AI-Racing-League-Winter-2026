#!/bin/bash
#SBATCH --job-name=ws-expert
#SBATCH --partition=cpu_short
#SBATCH --nodes=1
#SBATCH --ntasks=1
#SBATCH --exclusive
#SBATCH --time=00:15:00
#SBATCH --output=/mnt/home/pahrke883/ws_pilot/runs/%x-%j.out
# Эксперт, 3 круга, 4 трассы параллельно (idx 0..3 -> порты 3001-3004). Результат: runs/ws-expert-<jobid>/w*.json + сводка.
BASE=$HOME/ws_pilot
OUT=$BASE/runs/ws-expert-$SLURM_JOB_ID
MODE=expert bash $BASE/code/hpc/scripts/run_workers.sh "$OUT" 4 "corkscrew aalborg alpine-1 forza" 3 30000
python3 $BASE/code/hpc/scripts/summarize_expert.py "$OUT" | tee "$OUT/summary.txt"
