#!/bin/bash
#SBATCH --job-name=ws-all
#SBATCH --partition=cpu_short
#SBATCH --nodes=1
#SBATCH --ntasks=1
#SBATCH --exclusive
#SBATCH --time=00:50:00
#SBATCH --output=/mnt/home/pahrke883/ws_pilot/runs/%x-%j.out
# Эксперт с параметрами ES на ВСЕХ трассах road: пачки по 10 параллельно (порты 3001-3010), LAPS кругов.
# Env: TRACKS (список через пробел), PARAMS (json), LAPS (3), MAXSTEPS (30000), LINE_OPT=1 (C12: + models/line_opt/<трасса>.json), PER_TRACK=1 (DRIVER=map: вектор models/es_map_per_track/<трасса>.json, иначе PARAMS).
# Запуск: sbatch hpc/sbatch/ws-all.sbatch   (по умолчанию PARAMS=models/es_full2_best.json)
BASE=$HOME/ws_pilot; CODE=$BASE/code
export DRIVER=${DRIVER:-expert}
OUT=$BASE/runs/ws-all-$DRIVER-$SLURM_JOB_ID
TRACKS=${TRACKS:-"corkscrew aalborg alpine-1 alpine-2 brondehach e-track-1 e-track-2 e-track-3 e-track-4 e-track-6 eroad forza g-track-1 g-track-2 g-track-3 ole-road-1 ruudskogen spring street-1 wheel-1 wheel-2"}
export PARAMS=${PARAMS:-$CODE/ws_pilot/models/es_full2_best.json}
read -ra T <<<"$TRACKS"
mkdir -p "$OUT"; echo "tracks=${#T[@]} params=$PARAMS"
for ((b = 0; b < ${#T[@]}; b += 10)); do
  B="${T[*]:$b:10}"; N=$(wc -w <<<"$B")
  echo "== batch $((b / 10)): $B"
  MODE=expert bash $CODE/hpc/scripts/run_workers.sh "$OUT/b$((b / 10))" "$N" "$B" "${LAPS:-3}" "${MAXSTEPS:-30000}"
done
for d in "$OUT"/b*; do python3 $CODE/hpc/scripts/summarize_expert.py "$d"; done | tee "$OUT/summary.txt"
