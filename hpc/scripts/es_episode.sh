#!/bin/bash
# ES-вариант run_episode.sh (копия; единственное отличие: MODE=expert запускает es_client.py с параметрами из ES_TASK).
# Запускается ВНУТРИ образа: apptainer exec ... bash run_episode.sh IDX STEPS
# Делает: конфиг в $WORK -> Xvfb -> torcs -r -> клиент -> надёжная зачистка СВОЕГО дерева процессов -> проверка, что порт свободен.
# Env: CODE (ws_pilot/, runs/env/race_corkscrew.xml, hpc/), WORK (= HOME), MODE=simple|expert, TRACK, LAPS,
#      OUT (json для expert), TORCS_OPTS (напр. "-t 1000000"), DISPLAY_MODE (по умолчанию "results only").
# Коды выхода: клиент; 8 = порт был занят до старта; 9 = порт остался открыт после зачистки.
set -u
IDX=${1:-0}; STEPS=${2:-300}
CODE=${CODE:?}; WORK=${WORK:?}
MODE=${MODE:-simple}; TRACK=${TRACK:-corkscrew}; LAPS=${LAPS:-3}
OUT=${OUT:-$WORK/result.json}; TORCS_OPTS=${TORCS_OPTS:-}; DISPLAY_MODE=${DISPLAY_MODE:-results only}
PORT=$((3001 + IDX)); DNUM=${DNUM:-$((100 + IDX))}     # порт SCR = 3001+idx (подтверждено: idx0->3001, idx1->3002)
export HOME=$WORK PYTHONPATH=$CODE
PC="bash $CODE/hpc/scripts/portcheck.sh"

if ! $PC $PORT; then echo "PORT_BUSY_BEFORE $PORT (чужой процесс?) - не стартуем"; exit 8; fi

RACEDIR=$HOME/.torcs/config/raceman; mkdir -p "$RACEDIR"
# Official scr_server.xml (idx0 = car1-ow1, like the organisers container). The image default in /usr/local/share assigns car1-trb1 to every idx.
OFFICIAL_SCR=/usr/local/torcs/share/games/torcs/drivers/scr_server/scr_server.xml
if [ -f "$OFFICIAL_SCR" ]; then mkdir -p "$HOME/.torcs/drivers/scr_server" && cp "$OFFICIAL_SCR" "$HOME/.torcs/drivers/scr_server/scr_server.xml" && sed -i 's/car1-trb1/car1-ow1/g' "$HOME/.torcs/drivers/scr_server/scr_server.xml" && echo "SCR_XML override from $OFFICIAL_SCR (all idx -> car1-ow1)"; fi
python3 "$CODE/hpc/scripts/make_race_xml.py" --template "$CODE/runs/env/race_corkscrew.xml" --track "$TRACK" \
    --laps "$LAPS" --idx "$IDX" --display "$DISPLAY_MODE" --out "$RACEDIR/practice.xml" || exit 7
grep -n 'name="idx"\|"name" val' "$RACEDIR/practice.xml" | head -5

# ES_BUILD=1 (driver map): таблица линии строится numpy-процессом параллельно старту Xvfb/TORCS (5-7 с), в $WORK, не в каталоге кода
BP=""
if [ "${ES_BUILD:-0}" = 1 ]; then
  OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 python3 "$CODE/hpc/scripts/es_client.py" --build-only --track "$TRACK" \
      --task "$ES_TASK" --line-out "$WORK/line.json" >"$WORK/build.log" 2>&1 & BP=$!
fi

# --- зачистка: только потомки ЭТОГО скрипта (дерево по /proc) + группы, созданные setsid ---
PIDS=""; DONE_CLEAN=0
tree() {   # печатает PID всех потомков $$ (кроме $$)
  local f line pid rest a
  for f in /proc/[0-9]*/stat; do
    read -r line <"$f" 2>/dev/null || continue
    pid=${line%% *}; rest=${line##*) }; read -ra a <<<"$rest"; echo "$pid ${a[1]}"
  done | awk -v r=$$ '{p[$1]=$2} END{ s[r]=1; ch=1; while(ch){ch=0; for(k in p) if(!(k in s) && (p[k] in s)){s[k]=1; ch=1; if(k!=r) print k}} }'
}
killall_own() { local p; for p in $(tree); do kill -"$1" "$p" 2>/dev/null; done; for p in $PIDS; do kill -"$1" -- -"$p" 2>/dev/null; done; }
cleanup() {
  [ "$DONE_CLEAN" = 1 ] && return; DONE_CLEAN=1
  killall_own TERM; sleep 2; killall_own KILL; sleep 0.5
  rm -f /tmp/.X${DNUM}-lock /tmp/.X11-unix/X${DNUM} 2>/dev/null
}
trap cleanup EXIT INT TERM

SS=""; command -v setsid >/dev/null && SS="setsid -w"   # свои сессии -> удобно убивать группой
if command -v Xvfb >/dev/null; then
  $SS Xvfb :$DNUM -screen 0 1024x768x24 -nolisten tcp >"$WORK/xvfb.log" 2>&1 </dev/null & PIDS="$PIDS $!"
  export DISPLAY=:$DNUM; sleep 2
else echo "WARN: Xvfb нет в образе, запуск без DISPLAY"; fi

# shellcheck disable=SC2086
$SS torcs $TORCS_OPTS -r "$RACEDIR/practice.xml" >"$WORK/torcs.out" 2>&1 </dev/null & PIDS="$PIDS $!"
sleep 5
echo "== torcs process alive? $(grep -l torcs /proc/[0-9]*/comm 2>/dev/null | head -1 >/dev/null && echo yes || echo NO)"
echo "== порт $PORT занят torcs? $($PC $PORT && echo НЕТ || echo да)"

cd "$CODE"
if [ "$MODE" = diag ]; then
  python3 "$CODE/hpc/scripts/ws_diag.py" --port "$PORT" --steps "$STEPS" --out "$OUT"
elif [ "$MODE" = expert ]; then
  LF=""
  if [ -n "$BP" ]; then
    if wait "$BP"; then LF="--line-file $WORK/line.json"; else echo "LINE_BUILD_FAIL"; cat "$WORK/build.log"; cleanup; exit 7; fi
  fi
  # shellcheck disable=SC2086
  python3 "$CODE/hpc/scripts/es_client.py" --port "$PORT" --track "$TRACK" --laps "$LAPS" --max-steps "$STEPS" --out "$OUT" --task "$ES_TASK" $LF
else
python3 - "$PORT" "$STEPS" <<'PY'
import sys
from ws_pilot.env.scr_client import SCRClient
port, steps = int(sys.argv[1]), int(sys.argv[2])
c = SCRClient(port=port)
print("connected:", c.connect(), flush=True)
n = 0; dist = 0.0
while n < steps:
    s = c.recv()
    if s is None or "_shutdown" in s or "_restart" in s:
        print("stop:", s); break
    n += 1; dist = s["distRaced"]
    steer = (s["angle"] - s["trackPos"] * 0.3) / 0.785
    v = s["speedX"]
    c.send(accel=0.6 if v < 60 else 0.0, gear=max(1, min(6, int(v // 45) + 1)), steer=max(-1, min(1, steer)))
c.close()
print("steps=%d distRaced=%.1f" % (n, dist))
sys.exit(0 if n >= steps else 3)
PY
fi
RC=$?
echo "client exit=$RC"

cleanup
for i in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20; do $PC $PORT && break; sleep 0.5; done
if $PC $PORT; then echo "PORT_FREE_AFTER $PORT ok"; else echo "PORT_LEAK $PORT (torcs не убит!)"; RC=9; fi
exit $RC
