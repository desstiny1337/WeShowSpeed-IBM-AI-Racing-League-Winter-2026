# Хвосты вывода заданий ES. usage: powershell hpc/scripts/es_jobs.ps1
$h = "pahrke883@login01.perun.tuke.sk"
ssh $h 'squeue -u pahrke883; ls -t ~/ws_pilot/runs/*.out | head -4; tail -n 15 ~/ws_pilot/runs/ws-es-pt-204932.out; ls ~/ws_pilot/runs/es/pt_b; ls ~/ws_pilot/code/ws_pilot/models/es_map_per_track/rejected'
