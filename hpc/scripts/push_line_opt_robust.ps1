# Заливает ws_pilot/ и hpc/ на кластер и ставит РОБАСТНУЮ оптимизацию линии по узлам (ws-line-opt-robust, C13). Только подготовка: не запускался.
# Предварительно (локально): py -3.14 -m ws_pilot.learn.test_line_opt ; py -3.14 -m ws_pilot.learn.test_es ; py -3.14 -m ws_pilot.learn.line_opt_budget --robust-m 4 --iters 6 10
# usage: powershell hpc/scripts/push_line_opt_robust.ps1 [-Tracks "wheel-1 ole-road-1 ..."] [-Tag lo_r] [-EnsM 4] [-Iters 6] [-TrackMin 70] [-Time 02:00:00] [-Laps 2] [-Parallel 10]
# ВНИМАНИЕ: 20 трасс: M=3, 5 итераций ~330 core-h (1 задание); M=4, 6 итераций ~510 core-h (2 задания, >500: нужно явное OK); M=4, 10 итераций ~800 core-h (нужно явное OK).
param([string]$Tracks = "corkscrew aalborg alpine-1 alpine-2 brondehach e-track-2 e-track-3 e-track-4 e-track-6 eroad forza g-track-1 g-track-2 g-track-3 ole-road-1 ruudskogen spring street-1 wheel-1 wheel-2",
      [string]$Tag = "lo_r", [int]$EnsM = 4, [double]$EnsScale = 1.0, [int]$Iters = 6, [int]$TrackMin = 70, [string]$Time = "02:00:00", [int]$Laps = 2, [int]$Parallel = 10)
$h = "pahrke883@login01.perun.tuke.sk"
scp -r ws_pilot "${h}:ws_pilot/code/"
scp hpc/scripts/es_client.py hpc/scripts/es_worker.py hpc/scripts/es_episode.sh hpc/scripts/make_race_xml.py hpc/scripts/portcheck.sh "${h}:ws_pilot/code/hpc/scripts/"
scp hpc/sbatch/ws-line-opt-robust.sbatch "${h}:ws_pilot/code/hpc/sbatch/"
ssh $h "cd ~/ws_pilot/code && find ws_pilot -name __pycache__ -prune -exec rm -rf {} + ; sed -i 's/\r$//' hpc/scripts/*.sh hpc/scripts/*.py hpc/sbatch/*.sbatch && TRACKS='$Tracks' LO_TAG=$Tag ALGO=seg ENS_M=$EnsM ENS_SCALE=$EnsScale ITERS=$Iters TRACK_MIN=$TrackMin LAPS=$Laps PARALLEL=$Parallel sbatch --parsable --export=ALL --time=$Time hpc/sbatch/ws-line-opt-robust.sbatch"
# мониторинг:   ssh $h "tail -n 3 ~/ws_pilot/runs/lopt/$Tag/<трасса>/log.txt"
# сводка:       ssh $h "cat ~/ws_pilot/runs/lopt/$Tag/*/final_seg.json | grep -E 'accepted|reason'"
# забрать:      scp -r "${h}:ws_pilot/runs/lopt/$Tag" runs/line_opt_robust/cluster_$Tag   (в models/line_opt НЕ копировать: сначала cross_check на ноутбуке)
# проверка:     DRIVER=map PER_TRACK=1 LAPS=3 sbatch hpc/sbatch/ws-all.sbatch   + LINE_OPT=1 (C12)
