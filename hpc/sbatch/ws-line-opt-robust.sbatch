#!/bin/bash
#SBATCH --job-name=ws-lopt-r
#SBATCH --partition=cpu_short
#SBATCH --nodes=1
#SBATCH --ntasks=1
#SBATCH --exclusive
#SBATCH --requeue
#SBATCH --time=02:00:00
#SBATCH --output=/mnt/home/pahrke883/ws_pilot/runs/%x-%j.out
# РОБАСТНАЯ оптимизация линии / скорости по узлам (C13, ws_pilot.learn.line_opt --robust): каждый кандидат и каждое принятие шага проверяются на
# ансамбле из ENS_M возмущённых эпизодов (микрошум руля/газа, пропуск кадра, ±0.5% скорости, ±0.05 м линии), цель = (среднее + λ·худший)/(1+λ), vk<=0.06,
# |dk|<=1 м, max|tp|<=0.88. Эпизодов в ENS_M раз больше, чем в ws-line-opt. Один узел --exclusive, 10 воркеров (порты 3001-3010), по координатору на трассу.
# Файлы НЕ ставятся в models/line_opt (нет --install): результат runs/lopt/<TAG>/<трасса>/result_seg.json (+ final_seg.json: ансамбль независимых seed, scale 1.5).
# Принимать поправку можно ТОЛЬКО после кросс-проверки на ноутбуке: py -3.14 -m ws_pilot.learn.cross_check run/verdict (см. модуль и specs/C13).
# Только подготовка: на кластер НЕ отправлялось.
# Env: TRACKS (через пробел; по умолчанию 20 трасс), ENS_M (4), ENS_SCALE (1.0), ITERS (итераций seg на трассу, 6), TRACK_MIN (минут поиска на трассу, 70),
#      PARALLEL (10), LAPS (2), LO_TAG (lo_r; повторный sbatch с тем же тегом продолжает seg с cur.json), LO_EXTRA (доп. аргументы line_opt).
# Стоимость: python -m ws_pilot.learn.line_opt_budget --robust-m 4 --iters 6 10  (узел 256 ядер: 1 ч = 256 core-h; > 500 core-h только с явным OK).
# Сбой узла "unknown userid" (apptainer не стартует): проверка ниже; при провале - до 3 повторов, затем requeue (до 2 раз) или выход с кодом 75.
BASE=$HOME/ws_pilot; CODE=$BASE/code
TAG=${LO_TAG:-lo_r}; ALGO=${ALGO:-seg}
TRACKS=${TRACKS:-"corkscrew aalborg alpine-1 alpine-2 brondehach e-track-2 e-track-3 e-track-4 e-track-6 eroad forza g-track-1 g-track-2 g-track-3 ole-road-1 ruudskogen spring street-1 wheel-1 wheel-2"}
RUN=$BASE/runs/lopt/$TAG; EX=$RUN/exchange
export PYTHONPATH=$CODE
mkdir -p "$RUN" "$EX"; rm -f "$EX/STOP"
PY="apptainer exec --cleanenv --home $RUN --bind $BASE:$BASE --env PYTHONPATH=$CODE $BASE/torcs-env.sif python3"

# --- проверка узла: пользователь известен и apptainer запускает образ (иначе "unknown userid" -> счёт не пойдёт) ---
node_ok() { getent passwd "$(id -u)" >/dev/null 2>&1 && $PY -c "import numpy, sys; print('node ok', sys.version.split()[0])"; }
OK=0
for i in 1 2 3; do node_ok && { OK=1; break; }; echo "NODE_APPTAINER_FAIL attempt $i on $(hostname) uid=$(id -u)"; sleep 20; done
if [ "$OK" != 1 ]; then
  RC=${SLURM_RESTART_COUNT:-0}
  if [ "$RC" -lt 2 ]; then
    echo "NODE_APPTAINER_FAIL: requeue $((RC+1))/2, excluding $(hostname)"
    scontrol requeue "$SLURM_JOB_ID" && { scontrol update JobId="$SLURM_JOB_ID" ExcNodeList="$(hostname)" 2>/dev/null || true; exit 0; }
  fi
  echo "NODE_APPTAINER_FAIL: giving up (exit 75 = temporary node failure, resubmit manually with --exclude=$(hostname))"; exit 75
fi
$PY -c "import time; t=time.time(); from ws_pilot.track.make_line import build_for; b=build_for('corkscrew'); print('table ok pred=%.2f build=%.1fs' % (b['lap_pred'], time.time()-t))" || { echo "line build failed in image"; exit 5; }

DEADLINE=$(( $(date +%s) + (${TRACK_MIN:-70} + 40) * 60 ))
python3 $CODE/hpc/scripts/es_worker.py --exchange "$EX" --slots 10 --code "$CODE" --sif "$BASE/torcs-env.sif" --deadline $((DEADLINE + 600)) > "$RUN/workers-$SLURM_JOB_ID.log" 2>&1 &
WPID=$!
trap 'touch "$EX/STOP"; kill $WPID 2>/dev/null' EXIT

run_track() {
  local t=$1
  $PY -m ws_pilot.learn.line_opt --track "$t" --algo "$ALGO" --backend cluster --exchange "$EX" --run-dir "$RUN/$t" \
      --minutes "${TRACK_MIN:-70}" --max-iters "${ITERS:-6}" --laps "${LAPS:-2}" \
      --robust --ens-m "${ENS_M:-4}" --ens-scale "${ENS_SCALE:-1.0}" ${LO_EXTRA:-} > "$RUN/$t.log" 2>&1
  echo "[$t] exit $? $(tail -n 2 "$RUN/$t.log" | tr '\n' ' ' | cut -c1-200)"
}
export -f run_track; export PY RUN EX ALGO TRACK_MIN ITERS LAPS LO_EXTRA ENS_M ENS_SCALE
printf '%s\n' $TRACKS | xargs -P "${PARALLEL:-10}" -I{} bash -c 'run_track {}'
touch "$EX/STOP"; wait $WPID
bash $CODE/hpc/scripts/portcheck.sh 3001 && echo "порт 3001 свободен"
echo "результаты: $RUN/<трасса>/ (gens.jsonl, log.txt, result_$ALGO.json, final_$ALGO.json); кросс-проверка на ноутбуке обязательна"
