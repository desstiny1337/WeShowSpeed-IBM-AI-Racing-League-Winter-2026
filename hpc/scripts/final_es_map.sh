#!/bin/bash
# Held-out (один раз) + прогон лучших параметров es_map по всем трассам. Запускать на логин-узле: bash final_es_map.sh
cd ~/ws_pilot/code || exit 1
sed -i 's/\r$//' hpc/scripts/*.sh
echo "heldout job: $(ES_TAG=es_map ES_EXTRA=--heldout sbatch --parsable --export=ALL --time=00:10:00 hpc/sbatch/ws-es-map.sbatch)"
echo "all job: $(DRIVER=map LAPS=3 MAXSTEPS=70000 PARAMS=$HOME/ws_pilot/code/ws_pilot/models/es_map/best.json sbatch --parsable --export=ALL hpc/sbatch/ws-all.sbatch)"
squeue -u "$USER"
