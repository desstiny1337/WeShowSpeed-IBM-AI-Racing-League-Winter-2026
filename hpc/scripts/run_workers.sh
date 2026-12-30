#!/bin/bash
# Хост-сторона (внутри sbatch): запускает N параллельных воркеров (idx 0..N-1 -> порты 3001..3000+N, N<=10), ждёт, проверяет порты.
# usage: run_workers.sh OUTDIR N "track1 track2 ..." LAPS MAXSTEPS     env: MODE=expert|simple (по умолчанию expert)
# Воркер i едет по tracks[i % len]. Результат: OUTDIR/w<i>.json (expert) и w<i>.log. Код выхода 0 если все воркеры ок и порты свободны.
set -u
OUT=$1; N=$2; read -ra TRACKS <<<"$3"; LAPS=$4; MAXSTEPS=$5; MODE=${MODE:-expert}
BASE=$HOME/ws_pilot; SIF=$BASE/torcs-env.sif; CODE=$BASE/code
[ "$N" -ge 1 ] && [ "$N" -le 10 ] || { echo "N должно быть 1..10 (порты 3001-3010)"; exit 2; }
mkdir -p "$OUT"
OPTS="-t 1000000"; [ "$MODE" = simple ] && OPTS=""
PIDS=()
for ((i = 0; i < N; i++)); do
  W=${TMPDIR:-/tmp}/ws-${SLURM_JOB_ID:-x}-$i; rm -rf "$W"; mkdir -p "$W"
  T=${TRACKS[$((i % ${#TRACKS[@]}))]}
  apptainer exec --cleanenv --home "$W" --bind "$CODE:$CODE" --bind "$W:$W" --bind "$OUT:$OUT" "$SIF" \
    env CODE="$CODE" WORK="$W" MODE="$MODE" TRACK="$T" LAPS="$LAPS" OUT="$OUT/w$i.json" TORCS_OPTS="$OPTS" PARAMS="${PARAMS:-}" DRIVER="${DRIVER:-expert}" PER_TRACK="${PER_TRACK:-}" LINE_OPT="${LINE_OPT:-}" \
    bash "$CODE/hpc/scripts/run_episode.sh" "$i" "$MAXSTEPS" >"$OUT/w$i.log" 2>&1 &
  PIDS+=($!)
done
BAD=0
for ((i = 0; i < N; i++)); do
  wait "${PIDS[$i]}"; rc=$?; echo "worker $i rc=$rc $(tail -n 1 "$OUT/w$i.log" | head -c 120)"
  [ "$rc" = 0 ] || BAD=1
  cp "${TMPDIR:-/tmp}/ws-${SLURM_JOB_ID:-x}-$i/torcs.out" "$OUT/w$i.torcs.out" 2>/dev/null
done
sleep 2
for ((i = 0; i < N; i++)); do
  bash "$CODE/hpc/scripts/portcheck.sh" $((3001 + i)) || { echo "HOST: порт $((3001 + i)) ВСЁ ЕЩЁ ЗАНЯТ"; BAD=1; }
done
echo "== свои процессы torcs/Xvfb на узле (только просмотр):"
ps -u "$USER" -o pid,etime,comm 2>/dev/null | grep -E 'torcs|Xvfb' || echo "нет"
exit $BAD
