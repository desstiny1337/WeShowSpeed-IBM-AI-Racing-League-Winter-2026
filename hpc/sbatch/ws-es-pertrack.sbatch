#!/bin/bash
#SBATCH --job-name=ws-es-pt
#SBATCH --partition=cpu_short
#SBATCH --nodes=1
#SBATCH --ntasks=1
#SBATCH --exclusive
#SBATCH --time=01:50:00
#SBATCH --output=/mnt/home/pahrke883/ws_pilot/runs/%x-%j.out
# ES MapDriver ПО ТРАССАМ (C09): независимый ES на каждую трассу группы TRACKS, старт = общий models/es_map_best.json, малая sigma.
# Один узел --exclusive, 10 воркеров (порты 3001-3010); PARALLEL (5) трасс идут одновременно, чтобы слоты не простаивали.
# После ES для каждой трассы: проверка на повторах и jitter-вариантах; принятый вектор -> ws_pilot/models/es_map_per_track/<трасса>.json.
# Env: TRACKS (через пробел; по умолчанию 10 трасс группы A), GENS (12), POP (число кандидатов/пок., чётное; 16 -> 8 пар), LAPS (3),
#      PARALLEL (5), ES_TAG (по умолчанию pt_a; повторный sbatch с тем же ES_TAG = возобновление), ES_CFG, ES_WALL_MIN (минут до остановки ES,
#      должно оставлять запас на проверку: ~ 10 эп. на трассу; по умолчанию 85 при --time 01:50), ES_EXTRA.
# Стоимость и состав групп: python -m ws_pilot.learn.budget  (узел 256 ядер: 1 ч узла = 256 core-h; > 500 core-h только с явным OK).
BASE=$HOME/ws_pilot; CODE=$BASE/code
CFG=${ES_CFG:-$CODE/ws_pilot/learn/configs/es_pertrack.json}
TAG=${ES_TAG:-pt_a}
TRACKS=${TRACKS:-"corkscrew aalborg alpine-2 brondehach e-track-3 e-track-4 g-track-2 ole-road-1 wheel-2 forza"}
RUN=$BASE/runs/es/$TAG; EX=$RUN/exchange
DEADLINE=$(( $(date +%s) + ${ES_WALL_MIN:-85} * 60 ))
export PYTHONPATH=$CODE
mkdir -p "$RUN" "$EX"; rm -f "$EX/STOP"
PY="apptainer exec --cleanenv --home $RUN --bind $BASE:$BASE --env PYTHONPATH=$CODE $BASE/torcs-env.sif python3"
$PY -c "import numpy" || { echo "no numpy in image"; exit 4; }
$PY -c "import time; t=time.time(); from ws_pilot.track.make_line import build_for; b=build_for('corkscrew'); print('table ok pred=%.2f build=%.1fs' % (b['lap_pred'], time.time()-t))" || { echo "line build failed in image"; exit 5; }
python3 $CODE/hpc/scripts/es_worker.py --exchange "$EX" --slots 10 --code "$CODE" --sif "$BASE/torcs-env.sif" --deadline $((DEADLINE + 900)) > "$RUN/workers-$SLURM_JOB_ID.log" 2>&1 &
WPID=$!
trap 'touch "$EX/STOP"; kill $WPID 2>/dev/null' EXIT
ARGS=(--config "$CFG" --backend cluster --run-dir "$RUN" --exchange "$EX" --deadline "$DEADLINE" --laps "${LAPS:-3}" --parallel "${PARALLEL:-5}" --tracks $TRACKS)
[ -n "${GENS:-}" ] && ARGS+=(--generations "$GENS")
[ -n "${POP:-}" ] && ARGS+=(--pairs $(( POP / 2 )))
$PY -m ws_pilot.learn.es_pertrack "${ARGS[@]}" ${ES_EXTRA:-}
touch "$EX/STOP"; wait $WPID
bash $CODE/hpc/scripts/portcheck.sh 3001 && echo "порт 3001 свободен"
echo "результаты: $RUN/<трасса>/ (gens.jsonl, evals.jsonl, validation.json); модели: $CODE/ws_pilot/models/es_map_per_track/ (<трасса>.json, rejected/, _summary.json)"
