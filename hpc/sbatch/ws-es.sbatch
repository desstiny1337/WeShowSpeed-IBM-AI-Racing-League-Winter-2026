#!/bin/bash
#SBATCH --job-name=ws-es
#SBATCH --partition=cpu_short
#SBATCH --nodes=1
#SBATCH --ntasks=1
#SBATCH --exclusive
#SBATCH --time=00:22:00
#SBATCH --output=/mnt/home/pahrke883/ws_pilot/runs/%x-%j.out
# ES-оптимизация параметров эксперта: координатор (es_run) + 10 воркеров (es_worker.py) в одном задании.
# Env: ES_CFG (json, по умолчанию es_trial), ES_TAG (каталог прогона; повторный sbatch с тем же ES_TAG = возобновление),
#      ES_WALL_MIN (минут до остановки координатора, по умолчанию 40; должно быть < --time).
# Запуск: sbatch hpc/sbatch/ws-es.sbatch   |   ES_TAG=es1 ES_CFG=$PWD/ws_pilot/learn/configs/es_full.json sbatch --time=02:00:00 hpc/sbatch/ws-es.sbatch
BASE=$HOME/ws_pilot; CODE=$BASE/code
CFG=${ES_CFG:-$CODE/ws_pilot/learn/configs/es_trial.json}
TAG=${ES_TAG:-es_trial}
RUN=$BASE/runs/es/$TAG; EX=$RUN/exchange
DEADLINE=$(( $(date +%s) + ${ES_WALL_MIN:-17} * 60 ))
export PYTHONPATH=$CODE
mkdir -p "$RUN" "$EX"; rm -f "$EX/STOP"
# host python3 (3.9) has no numpy: the coordinator runs inside the image (numpy there); the worker is stdlib-only
PY="apptainer exec --cleanenv --home $RUN --bind $BASE:$BASE --env PYTHONPATH=$CODE $BASE/torcs-env.sif python3"
$PY -c "import numpy" || { echo "no numpy in image"; exit 4; }
python3 $CODE/hpc/scripts/es_worker.py --exchange "$EX" --slots 10 --code "$CODE" --sif "$BASE/torcs-env.sif" --deadline $((DEADLINE + 600)) > "$RUN/workers-$SLURM_JOB_ID.log" 2>&1 &
WPID=$!
trap 'touch "$EX/STOP"; kill $WPID 2>/dev/null' EXIT
$PY -m ws_pilot.learn.es_run --config "$CFG" --backend cluster --run-dir "$RUN" --exchange "$EX" \
    --deadline "$DEADLINE" ${ES_EXTRA:-}
touch "$EX/STOP"; wait $WPID
bash $CODE/hpc/scripts/portcheck.sh 3001 && echo "порт 3001 свободен"
echo "результаты: $RUN (gens.jsonl, evals.jsonl, ckpt.json) ; модель: $CODE/ws_pilot/models/$TAG/best.json"
