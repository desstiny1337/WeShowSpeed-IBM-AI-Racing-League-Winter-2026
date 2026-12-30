#!/bin/bash
#SBATCH --job-name=ws-es-map
#SBATCH --partition=cpu_short
#SBATCH --nodes=1
#SBATCH --ntasks=1
#SBATCH --exclusive
#SBATCH --time=01:50:00
#SBATCH --output=/mnt/home/pahrke883/ws_pilot/runs/%x-%j.out
# ES-подбор параметров MapDriver (driver "map": 9 офлайн + 9 рантайм параметров; таблица линии пересчитывается на воркере для каждого
# кандидата и трассы внутри образа, параллельно старту TORCS). Координатор (es_run, в образе) + 10 воркеров (es_worker.py, хост, stdlib).
# Env: ES_CFG (по умолчанию ws_pilot/learn/configs/es_map.json), ES_TAG (по умолчанию es_map; повторный sbatch с тем же ES_TAG = возобновление),
#      ES_WALL_MIN (минут до остановки координатора; по умолчанию 95, должно быть < --time), ES_EXTRA (напр. --heldout).
# Стоимость (узел 256 ядер, --exclusive): ~13.8 с/эпизод * 153 эп/пок. / 10 слотов = 3.7 мин/пок.; 22 пок. + 5 elite + база + финал ~ 88 мин ~ 375 core-h.
# Потолок: ES_WALL_MIN=95 + финальная оценка ~ 97 мин = 414 core-h (<= 430). Held-out (отдельный запуск, ~5 мин ~ 20 core-h):
#   ES_TAG=es_map ES_EXTRA=--heldout sbatch --time=00:10:00 hpc/sbatch/ws-es-map.sbatch
BASE=$HOME/ws_pilot; CODE=$BASE/code
CFG=${ES_CFG:-$CODE/ws_pilot/learn/configs/es_map.json}
TAG=${ES_TAG:-es_map}
RUN=$BASE/runs/es/$TAG; EX=$RUN/exchange
DEADLINE=$(( $(date +%s) + ${ES_WALL_MIN:-95} * 60 ))
export PYTHONPATH=$CODE
mkdir -p "$RUN" "$EX"; rm -f "$EX/STOP"
# host python3 (3.9) has no numpy: the coordinator and the line-table builds run inside the image; the worker is stdlib-only
PY="apptainer exec --cleanenv --home $RUN --bind $BASE:$BASE --env PYTHONPATH=$CODE $BASE/torcs-env.sif python3"
$PY -c "import numpy" || { echo "no numpy in image"; exit 4; }
# fail fast: the image must be able to build a table (numpy, track json + static caches from ws_pilot/track/data)
$PY -c "import time; t=time.time(); from ws_pilot.track.make_line import build_for; b=build_for('corkscrew'); print('table ok pred=%.2f build=%.1fs' % (b['lap_pred'], time.time()-t))" || { echo "line build failed in image"; exit 5; }
python3 $CODE/hpc/scripts/es_worker.py --exchange "$EX" --slots 10 --code "$CODE" --sif "$BASE/torcs-env.sif" --deadline $((DEADLINE + 600)) > "$RUN/workers-$SLURM_JOB_ID.log" 2>&1 &
WPID=$!
trap 'touch "$EX/STOP"; kill $WPID 2>/dev/null' EXIT
$PY -m ws_pilot.learn.es_run --config "$CFG" --backend cluster --run-dir "$RUN" --exchange "$EX" \
    --deadline "$DEADLINE" ${ES_EXTRA:-}
touch "$EX/STOP"; wait $WPID
bash $CODE/hpc/scripts/portcheck.sh 3001 && echo "порт 3001 свободен"
echo "результаты: $RUN (gens.jsonl, evals.jsonl, ckpt.json) ; модель: $CODE/ws_pilot/models/$TAG/best.json"
