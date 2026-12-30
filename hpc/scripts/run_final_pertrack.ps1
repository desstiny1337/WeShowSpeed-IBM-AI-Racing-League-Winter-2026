# Итоговый прогон на кластере: все трассы, 3 круга, MapDriver + вектор по трассе (PER_TRACK=1; нет файла -> общий es_map_best.json).
# usage: powershell hpc/scripts/run_final_pertrack.ps1
$h = "pahrke883@login01.perun.tuke.sk"
ssh $h 'cd ~/ws_pilot/code && DRIVER=map PER_TRACK=1 LAPS=3 MAXSTEPS=75000 PARAMS=$HOME/ws_pilot/code/ws_pilot/models/es_map_best.json sbatch --parsable --export=ALL --time=01:10:00 hpc/sbatch/ws-all.sbatch; squeue -u pahrke883'
