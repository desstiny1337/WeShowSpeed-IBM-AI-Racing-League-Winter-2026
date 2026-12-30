# Заливает ws_pilot/ и hpc/ на кластер и ставит ws-all с MapDriver (DRIVER=map)
$h = "pahrke883@login01.perun.tuke.sk"
scp -r ws_pilot "${h}:ws_pilot/code/"
scp hpc/scripts/ws_expert.py hpc/scripts/run_episode.sh hpc/scripts/run_workers.sh "${h}:ws_pilot/code/hpc/scripts/"
scp hpc/sbatch/ws-all.sbatch "${h}:ws_pilot/code/hpc/sbatch/"
ssh $h "cd ~/ws_pilot/code && find ws_pilot -name __pycache__ -prune -exec rm -rf {} + ; sed -i 's/\r$//' hpc/scripts/*.sh hpc/sbatch/ws-all.sbatch && DRIVER=map LAPS=3 MAXSTEPS=70000 PARAMS=`$HOME/ws_pilot/code/ws_pilot/models/es_full2/best.json sbatch --parsable --export=ALL hpc/sbatch/ws-all.sbatch"
