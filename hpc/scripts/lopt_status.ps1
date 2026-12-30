# Статус оптимизации линии (C12): очередь, хвост вывода, последняя строка лога по трассам. usage: powershell hpc/scripts/lopt_status.ps1 [-Tag lo_a]
param([string]$Tag = "lo_a")
$h = "pahrke883@login01.perun.tuke.sk"
ssh $h "squeue -u pahrke883; tail -n 4 ~/ws_pilot/runs/ws-lopt-*.out | cut -c1-220; for f in ~/ws_pilot/runs/lopt/$Tag/*.log; do echo `$(basename `$f) `$(tail -n 1 `$f | cut -c1-150); done"
