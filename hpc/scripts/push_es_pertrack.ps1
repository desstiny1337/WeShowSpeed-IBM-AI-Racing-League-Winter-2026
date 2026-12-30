# Заливает ws_pilot/ и hpc/ на кластер и ставит ES по трассам (ws-es-pertrack, одна группа трасс на задание). Только подготовка: не запускался.
# Предварительно (локально): py -3.14 -m ws_pilot.learn.test_es
# usage: powershell hpc/scripts/push_es_pertrack.ps1 -Tracks "corkscrew aalborg ..." [-Tag pt_a] [-Gens 12] [-Pop 16] [-WallMin 85] [-Time 01:50:00] [-Laps 3]
param([string]$Tracks = "corkscrew aalborg alpine-2 brondehach e-track-3 e-track-4 g-track-2 ole-road-1 wheel-2 forza", [string]$Tag = "pt_a",
      [int]$Gens = 12, [int]$Pop = 16, [int]$WallMin = 85, [string]$Time = "01:50:00", [int]$Laps = 3)
$h = "pahrke883@login01.perun.tuke.sk"
scp -r ws_pilot "${h}:ws_pilot/code/"
scp hpc/scripts/es_client.py hpc/scripts/es_worker.py hpc/scripts/es_episode.sh hpc/scripts/ws_expert.py hpc/scripts/run_episode.sh hpc/scripts/run_workers.sh "${h}:ws_pilot/code/hpc/scripts/"
scp hpc/sbatch/ws-es-pertrack.sbatch hpc/sbatch/ws-all.sbatch "${h}:ws_pilot/code/hpc/sbatch/"
ssh $h "cd ~/ws_pilot/code && find ws_pilot -name __pycache__ -prune -exec rm -rf {} + ; sed -i 's/\r$//' hpc/scripts/*.sh hpc/scripts/*.py hpc/sbatch/*.sbatch && TRACKS='$Tracks' ES_TAG=$Tag GENS=$Gens POP=$Pop LAPS=$Laps ES_WALL_MIN=$WallMin sbatch --parsable --export=ALL --time=$Time hpc/sbatch/ws-es-pertrack.sbatch"
# мониторинг:   ssh $h "tail -f ~/ws_pilot/runs/es/$Tag/<трасса>/gens.jsonl"
# сводка:       ssh $h "cat ~/ws_pilot/code/ws_pilot/models/es_map_per_track/_summary.json"
# забрать:      scp -r "${h}:ws_pilot/code/ws_pilot/models/es_map_per_track" ws_pilot/models/
# проверка принятых векторов на трассах (3 круга; PER_TRACK=1 -> файл трассы, иначе PARAMS):
#   DRIVER=map PER_TRACK=1 LAPS=3 MAXSTEPS=70000 PARAMS=$HOME/ws_pilot/code/ws_pilot/models/es_map_best.json sbatch --export=ALL hpc/sbatch/ws-all.sbatch
