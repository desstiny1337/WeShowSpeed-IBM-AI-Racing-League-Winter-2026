# Заливает ws_pilot/ и hpc/ на кластер и ставит оптимизацию линии по узлам (ws-line-opt, C12). Только подготовка: не запускался.
# Предварительно (локально): py -3.14 -m ws_pilot.learn.test_line_opt ; py -3.14 -m ws_pilot.learn.test_es ; py -3.14 -m ws_pilot.learn.line_opt_budget
# usage: powershell hpc/scripts/push_line_opt.ps1 [-Tracks "corkscrew aalborg ..."] [-Tag lo_a] [-Algo seg] [-Iters 24] [-TrackMin 40] [-Time 01:50:00] [-Laps 2] [-Parallel 10]
# ВНИМАНИЕ: полный набор 20 трасс ~ 190 (10 итераций) .. 410 (24 итерации) core-h; > 500 core-h - только с явным OK пользователя.
param([string]$Tracks = "corkscrew aalborg alpine-1 alpine-2 brondehach e-track-2 e-track-3 e-track-4 e-track-6 eroad forza g-track-1 g-track-2 g-track-3 ole-road-1 ruudskogen spring street-1 wheel-1 wheel-2",
      [string]$Tag = "lo_a", [string]$Algo = "seg", [int]$Iters = 24, [int]$TrackMin = 40, [string]$Time = "01:50:00", [int]$Laps = 2, [int]$Parallel = 10)
$h = "pahrke883@login01.perun.tuke.sk"
scp -r ws_pilot "${h}:ws_pilot/code/"
scp hpc/scripts/es_client.py hpc/scripts/es_worker.py hpc/scripts/es_episode.sh hpc/scripts/make_race_xml.py hpc/scripts/portcheck.sh "${h}:ws_pilot/code/hpc/scripts/"
scp hpc/sbatch/ws-line-opt.sbatch "${h}:ws_pilot/code/hpc/sbatch/"
ssh $h "cd ~/ws_pilot/code && find ws_pilot -name __pycache__ -prune -exec rm -rf {} + ; sed -i 's/\r$//' hpc/scripts/*.sh hpc/scripts/*.py hpc/sbatch/*.sbatch && TRACKS='$Tracks' LO_TAG=$Tag ALGO=$Algo ITERS=$Iters TRACK_MIN=$TrackMin LAPS=$Laps PARALLEL=$Parallel sbatch --parsable --export=ALL --time=$Time hpc/sbatch/ws-line-opt.sbatch"
# мониторинг:   ssh $h "tail -n 3 ~/ws_pilot/runs/lopt/$Tag/<трасса>/log.txt"
# сводка:       ssh $h "cat ~/ws_pilot/runs/lopt/$Tag/*/final_$Algo.json | grep -E 'accepted|reason'"
# забрать:      scp -r "${h}:ws_pilot/code/ws_pilot/models/line_opt" ws_pilot/models/
# проверка:     DRIVER=map PER_TRACK=1 LAPS=3 sbatch hpc/sbatch/ws-all.sbatch   + LINE_OPT=1 (C12)
