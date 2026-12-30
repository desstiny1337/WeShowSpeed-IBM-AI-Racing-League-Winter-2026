# Статус ES по трассам: очередь и число поколений на трассу. usage: powershell hpc/scripts/es_status.ps1
$h = "pahrke883@login01.perun.tuke.sk"
ssh $h 'squeue -u pahrke883; for d in ~/ws_pilot/runs/es/pt_a/*/ ~/ws_pilot/runs/es/pt_b/*/; do echo "$(basename $d) gens=$(grep -c "\"event\": \"gen\"" $d/gens.jsonl 2>/dev/null) $(tail -n 1 $d/gens.jsonl 2>/dev/null | cut -c1-60)"; done; ls ~/ws_pilot/code/ws_pilot/models/es_map_per_track 2>/dev/null'
