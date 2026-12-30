# Заливает изменённые скрипты на кластер и ставит ws-all в очередь (PARAMS = лучший ES на кластере)
$h = "pahrke883@login01.perun.tuke.sk"
scp hpc/scripts/ws_expert.py hpc/scripts/run_episode.sh hpc/scripts/run_workers.sh "${h}:ws_pilot/code/hpc/scripts/"
scp hpc/sbatch/ws-all.sbatch "${h}:ws_pilot/code/hpc/sbatch/"
ssh $h "cd ~/ws_pilot/code && sed -i 's/\r$//' hpc/scripts/*.sh hpc/sbatch/ws-all.sbatch && ls tracks 2>/dev/null; PARAMS=`$HOME/ws_pilot/code/ws_pilot/models/es_full2/best.json sbatch --parsable hpc/sbatch/ws-all.sbatch"
