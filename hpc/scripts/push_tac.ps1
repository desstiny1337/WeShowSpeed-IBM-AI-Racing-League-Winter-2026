# Uploads ws_pilot/ and weshowspeed.py and submits ws-tac (C22: traffic-tactics search, one node).
# usage: powershell hpc/scripts/push_tac.ps1 [-Minutes 80] [-Tag tac1]     cost: 256 cores x 1h50m ~ 470 core-h
param([string]$Tag = "tac1", [int]$Minutes = 80, [int]$Workers = 128, [string]$File = "weshowspeed.py", [string]$Start = "tactics_tuned.json")
$h = "pahrke883@login01.perun.tuke.sk"
$ssh = "C:\Windows\System32\OpenSSH\ssh.exe"; $scp = "C:\Windows\System32\OpenSSH\scp.exe"
& $scp -r -q ws_pilot "${h}:ws_pilot/code/"
& $scp -q $File "${h}:ws_pilot/code/weshowspeed.py"
& $scp -q runs/env/race_corkscrew.xml "${h}:ws_pilot/code/runs/env/"
& $scp -q hpc/sbatch/ws-tac.sbatch "${h}:ws_pilot/code/hpc/sbatch/"
& $ssh $h "cd ~/ws_pilot/code && find ws_pilot -name __pycache__ -prune -exec rm -rf {} + ; sed -i 's/\r$//' hpc/sbatch/ws-tac.sbatch && mkdir -p ~/ws_pilot/runs runs/env && TAC_TAG=$Tag MINUTES=$Minutes WORKERS=$Workers START_FILE=$Start sbatch --parsable --export=ALL hpc/sbatch/ws-tac.sbatch"
# monitor:  ssh $h "squeue -u pahrke883; tail -n 5 ~/ws_pilot/runs/ws-tac-*.out"
# result:   ssh $h "cat ~/ws_pilot/runs/tac/$Tag/best.json"
