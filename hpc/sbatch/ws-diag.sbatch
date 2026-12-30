#!/bin/bash
#SBATCH --job-name=ws-diag
#SBATCH --partition=cpu_short
#SBATCH --nodes=1
#SBATCH --ntasks=1
#SBATCH --exclusive
#SBATCH --time=00:05:00
#SBATCH --output=/mnt/home/pahrke883/ws_pilot/runs/%x-%j.out
# Диагностика: 1 воркер, corkscrew, 1500 шагов эксперта -> diag.csv; + файлы машины/драйвера из сборки.
BASE=$HOME/ws_pilot; SIF=$BASE/torcs-env.sif; CODE=$BASE/code
OUT=$BASE/runs/ws-diag-$SLURM_JOB_ID; mkdir -p "$OUT"
MODE=diag bash $CODE/hpc/scripts/run_workers.sh "$OUT" 1 "corkscrew" 3 1500
mv "$OUT/w0.json" "$OUT/diag.csv" 2>/dev/null   # OUT воркера = w0.json -> это CSV
D=/usr/local/share/games/torcs
apptainer exec --cleanenv "$SIF" bash -c "
  cp $D/cars/car1-ow1/car1-ow1.xml '$OUT/car1-ow1.xml'
  find $D/drivers/scr_server -name '*.xml' -exec cp {} '$OUT/' \;
  ls $D/drivers/scr_server > '$OUT/scr_server_files.txt'
  cp $D/tracks/road/corkscrew/corkscrew.xml '$OUT/corkscrew.xml' 2>/dev/null
  strings \$(which torcs) | grep -E 'UDP Timeout|nodamage' > '$OUT/torcs_flags.txt'
"
# Главные параметры машины (для быстрого сравнения с Windows, тот же grep там)
grep -nE 'mass|Cx|Cz|frontal area|mu"|maximum power|revs maxi|revs limiter|ratio|tires|Cd|wing' "$OUT/car1-ow1.xml" > "$OUT/car_key.txt"
echo "готово: $OUT"; head -3 "$OUT/diag.csv"; cat "$OUT/scr_server_files.txt"
