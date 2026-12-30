#!/bin/bash
# Submit the es_full2 ES run (<= 90 min wall, node 256 cores => <= ~427 core-hours). Re-running with the same tag resumes.
cd ~/ws_pilot/code || exit 1
export ES_TAG=es_full2 ES_CFG=$HOME/ws_pilot/code/ws_pilot/learn/configs/es_full2.json ES_WALL_MIN=90
sbatch --parsable --time=01:40:00 hpc/sbatch/ws-es.sbatch
