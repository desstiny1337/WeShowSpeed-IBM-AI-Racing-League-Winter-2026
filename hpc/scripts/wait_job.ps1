# Ждёт, пока задание исчезнет из очереди. usage: powershell hpc/scripts/wait_job.ps1 -Job 205120
param([string]$Job = "205120")
$h = "pahrke883@login01.perun.tuke.sk"
while ($true) {
    $q = ssh $h "squeue -h -j $Job" 2>$null
    if (-not $q) { break }
    Start-Sleep -Seconds 60
}
Write-Output "JOB_DONE $Job"
