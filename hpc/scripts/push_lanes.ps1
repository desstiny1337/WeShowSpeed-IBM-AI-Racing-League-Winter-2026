# Uploads ws_pilot/ and hpc/ and submits ws-lanes (C21: multi-node line_opt, Corkscrew, lap 1 + flying lap).
# usage: powershell hpc/scripts/push_lap2.ps1 [-Nodes 4] [-Minutes 150] [-Slots 120] [-Tag lap2]
# cost: Nodes * 256 cores * (Minutes + ~30) / 60  core-h  (4 nodes, 150 min -> ~3070 core-h)
param([string]$Tag = "lanes", [int]$Nodes = 4, [int]$Minutes = 150, [int]$Slots = 120, [string]$Variants = "L1 L2 L3 R1 R2 R3")
$h = "pahrke883@login01.perun.tuke.sk"
$ssh = "C:\Windows\System32\OpenSSH\ssh.exe"; $scp = "C:\Windows\System32\OpenSSH\scp.exe"
$hours = [math]::Ceiling(($Minutes + 40) / 60.0 * 6) / 6
$time = "{0:D2}:{1:D2}:00" -f [int][math]::Floor($hours), [int](($hours % 1) * 60)
& $scp -r -q ws_pilot "${h}:ws_pilot/code/"
& $scp -q hpc/scripts/es_client.py hpc/scripts/es_worker.py hpc/scripts/es_episode.sh hpc/scripts/make_race_xml.py hpc/scripts/portcheck.sh hpc/scripts/lap1_preflight.py "${h}:ws_pilot/code/hpc/scripts/"
& $scp -q hpc/sbatch/ws-lanes.sbatch "${h}:ws_pilot/code/hpc/sbatch/"
& $ssh $h "cd ~/ws_pilot/code && find ws_pilot -name __pycache__ -prune -exec rm -rf {} + ; sed -i 's/\r$//' hpc/scripts/*.sh hpc/scripts/*.py hpc/sbatch/*.sbatch && mkdir -p ~/ws_pilot/runs && LANES_TAG=$Tag MINUTES=$Minutes SLOTS=$Slots VARIANTS='$Variants' sbatch --parsable --export=ALL --nodes=$Nodes --time=$time hpc/sbatch/ws-lanes.sbatch"
# monitor:  ssh $h "squeue -u pahrke883; tail -n 5 ~/ws_pilot/runs/ws-lanes-*.out; for f in ~/ws_pilot/runs/lanes/$Tag/*/log.txt; do echo == `$f; tail -n 1 `$f | cut -c1-300; done"
# result:   ssh $h "cat ~/ws_pilot/runs/lanes/$Tag/summary.txt"
