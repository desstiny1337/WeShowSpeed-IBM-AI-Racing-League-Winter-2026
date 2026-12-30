# Кросс-проверка на ноутбуке поправок, обученных на кластере (lo_r). Ничего не устанавливает в models/line_opt.
# usage: powershell hpc/scripts/xc_all.ps1 [-Tracks "aalborg alpine-1 ..."]
param([string]$Tracks = "aalborg alpine-1 alpine-2 brondehach e-track-2 e-track-3 e-track-4 e-track-6 eroad forza g-track-1 g-track-2 g-track-3 ole-road-1 ruudskogen street-1 wheel-2 corkscrew wheel-1 spring")
$src = "runs/line_opt_robust/cluster_lo_r"
$out = "runs/line_opt_robust/xc_lo_r"
New-Item -ItemType Directory -Force $out | Out-Null
foreach ($t in $Tracks.Split(" ")) {
    Write-Output "=== $t"
    py -3.14 -m ws_pilot.learn.cross_check run --track $t --file "$src/$t/result_seg.json" --out "$out/xc_$t.json" --laps 3 --repeats 2 --workers 6
    py -3.14 -m ws_pilot.learn.cross_check verdict --out "$out/xc_$t.json" | Select-Object -Last 4
}
Write-Output "XC_ALL_DONE"
