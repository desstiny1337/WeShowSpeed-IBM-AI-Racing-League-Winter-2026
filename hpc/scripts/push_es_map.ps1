# Заливает ws_pilot/ и hpc/ на кластер и ставит ES-подбор MapDriver (ws-es-map). Только подготовка: не запускался.
# Предварительно (локально, Windows): py -3.14 -m ws_pilot.learn.test_es   и   py -3.14 -m ws_pilot.learn.test_map_local
# usage: powershell hpc/scripts/push_es_map.ps1 [-Tag es_map] [-WallMin 95]
param([string]$Tag = "es_map", [int]$WallMin = 95)
$h = "pahrke883@login01.perun.tuke.sk"
scp -r ws_pilot "${h}:ws_pilot/code/"
scp hpc/scripts/es_client.py hpc/scripts/es_worker.py hpc/scripts/es_episode.sh hpc/scripts/ws_expert.py "${h}:ws_pilot/code/hpc/scripts/"
scp hpc/sbatch/ws-es-map.sbatch hpc/sbatch/ws-es.sbatch "${h}:ws_pilot/code/hpc/sbatch/"
ssh $h "cd ~/ws_pilot/code && find ws_pilot -name __pycache__ -prune -exec rm -rf {} + ; sed -i 's/\r$//' hpc/scripts/*.sh hpc/scripts/*.py hpc/sbatch/*.sbatch && ES_TAG=$Tag ES_WALL_MIN=$WallMin sbatch --parsable --export=ALL hpc/sbatch/ws-es-map.sbatch"
# мониторинг:  ssh $h "tail -f ~/ws_pilot/runs/es/$Tag/gens.jsonl"
# held-out (ОДИН раз, после обучения):  ssh $h "cd ~/ws_pilot/code && ES_TAG=$Tag ES_EXTRA=--heldout sbatch --export=ALL --time=00:10:00 hpc/sbatch/ws-es-map.sbatch"
# проверка лучшего на всех трассах (ws-all, driver map; best.json с map_overrides подхватывается ws_expert.py):
#   DRIVER=map LAPS=3 MAXSTEPS=70000 PARAMS=$HOME/ws_pilot/code/ws_pilot/models/$Tag/best.json sbatch --export=ALL hpc/sbatch/ws-all.sbatch
