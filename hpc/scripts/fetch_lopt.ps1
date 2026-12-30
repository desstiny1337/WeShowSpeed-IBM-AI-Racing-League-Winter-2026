# Забирает принятые поправки line_opt и сводку по трассам. usage: powershell hpc/scripts/fetch_lopt.ps1 [-Tag lo_a]
param([string]$Tag = "lo_a")
$h = "pahrke883@login01.perun.tuke.sk"
scp hpc/scripts/lopt_sum.py "${h}:ws_pilot/lopt_sum.py"
ssh $h "python3 ~/ws_pilot/lopt_sum.py ~/ws_pilot/runs/lopt/$Tag ~/ws_pilot/runs/lopt/$Tag/summary.json"
scp "${h}:ws_pilot/runs/lopt/$Tag/summary.json" runs/lopt_summary_$Tag.json
New-Item -ItemType Directory -Force ws_pilot/models/line_opt | Out-Null
scp "${h}:ws_pilot/code/ws_pilot/models/line_opt/*.json" ws_pilot/models/line_opt/
