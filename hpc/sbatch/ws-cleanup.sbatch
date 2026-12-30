#!/bin/bash
#SBATCH --job-name=ws-cleanup
#SBATCH --partition=cpu_short
#SBATCH --nodes=1
#SBATCH --ntasks=1
#SBATCH --exclusive
#SBATCH --time=00:06:00
#SBATCH --output=/mnt/home/pahrke883/ws_pilot/runs/%x-%j.out
# Тест зачистки: 3 раза подряд по 2 воркера (порты 3001,3002), 150 шагов простого контроллера.
# После каждого раунда проверяем, что порты свободны (ожидаем "PORT_FREE_AFTER" и отсутствие HOST-ошибок).
BASE=$HOME/ws_pilot
for K in 1 2 3; do
  echo "######## ROUND $K"
  MODE=simple bash $BASE/code/hpc/scripts/run_workers.sh $BASE/runs/ws-cleanup-$SLURM_JOB_ID/r$K 2 "corkscrew" 3 150
  echo "ROUND $K exit=$?"
  echo "--- UDP слушатели 3001-3010 (ожидаем пусто):"
  for P in 3001 3002 3003 3004 3005 3006 3007 3008 3009 3010; do bash $BASE/code/hpc/scripts/portcheck.sh $P || echo "занят $P"; done
done
echo "ИТОГ: ищи в логе PORT_LEAK / ЗАНЯТ -- если их нет, зачистка надёжна"
