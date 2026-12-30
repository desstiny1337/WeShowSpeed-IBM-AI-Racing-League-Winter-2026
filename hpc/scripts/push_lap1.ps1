# Uploads ws_pilot/ and hpc/ and submits ws-lap1 (line_opt for the Corkscrew standing-start lap).
# usage: powershell hpc/scripts/push_lap1.ps1                 # 1 exclusive node, 96 slots, 6 variants, ~55 min (~270 core-h, limit 320)
#        powershell hpc/scripts/push_lap1.ps1 -Small          # fallback without netns: 24 cores, 10 slots, 3 variants, 2.5 h (<= 66 core-h)
param([string]$Tag = "lap1", [int]$Minutes = 55, [int]$Slots = 96, [string]$Variants = "segA segB segC segD cmaE cmaF", [switch]$Small)
$h = "pahrke883@login01.perun.tuke.sk"
$opt = "--time=01:15:00"; $netns = 1
if ($Small) {
  $netns = 0; $Slots = 10
  if (-not $PSBoundParameters.ContainsKey('Variants')) { $Variants = "segA segB segC" }
  if (-not $PSBoundParameters.ContainsKey('Minutes')) { $Minutes = 140 }
  $opt = "--exclusive=user --cpus-per-task=24 --time=02:45:00"
}
scp -r ws_pilot "${h}:ws_pilot/code/"
scp hpc/scripts/es_client.py hpc/scripts/es_worker.py hpc/scripts/es_episode.sh hpc/scripts/make_race_xml.py hpc/scripts/portcheck.sh hpc/scripts/lap1_preflight.py "${h}:ws_pilot/code/hpc/scripts/"
scp hpc/sbatch/ws-lap1.sbatch "${h}:ws_pilot/code/hpc/sbatch/"
ssh $h "cd ~/ws_pilot/code && find ws_pilot -name __pycache__ -prune -exec rm -rf {} + ; sed -i 's/\r$//' hpc/scripts/*.sh hpc/scripts/*.py hpc/sbatch/*.sbatch && mkdir -p ~/ws_pilot/runs && LAP1_TAG=$Tag MINUTES=$Minutes SLOTS=$Slots NETNS=$netns VARIANTS='$Variants' sbatch --parsable --export=ALL $opt hpc/sbatch/ws-lap1.sbatch"
# monitor:  ssh $h "squeue -u pahrke883; tail -n 8 ~/ws_pilot/runs/ws-lap1-*.out; for f in ~/ws_pilot/runs/lap1/$Tag/*/log.txt; do echo == `$f; tail -n 1 `$f | cut -c1-300; done"
# result:   ssh $h "cat ~/ws_pilot/runs/lap1/$Tag/summary.txt"
# fetch:    mkdir runs\lap1; scp -r "${h}:ws_pilot/runs/lap1/$Tag" runs/lap1/      (exchange/ is empty after a clean end)
