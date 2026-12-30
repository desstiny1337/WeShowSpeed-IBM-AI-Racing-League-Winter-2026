# PERUN: запуски ws-* (только ~/ws_pilot/, задачи ws-*, без ключей/паролей)
Порт SCR = 3001 + idx драйвера, на узле максимум 10 воркеров (3001-3010), поэтому все задания `--exclusive`.

## 0. Передача кода (PowerShell на Windows; повторять после любых правок)
```powershell
cd C:\RaceYourCode\gym_torcs
ssh pahrke883@login01.perun.tuke.sk "mkdir -p ~/ws_pilot/code/runs/env ~/ws_pilot/runs"
scp -r ws_pilot hpc pahrke883@login01.perun.tuke.sk:ws_pilot/code/
scp runs/env/race_corkscrew.xml pahrke883@login01.perun.tuke.sk:ws_pilot/code/runs/env/
```
На login01 (один раз; убирает возможные CRLF и даёт права):
```bash
cd ~/ws_pilot/code && sed -i 's/\r$//' hpc/scripts/* hpc/sbatch/* && chmod +x hpc/scripts/*.sh
```

## 1. Проверка ключа `-t` (lockstep) -- быстро, это не запуск TORCS
Исходник Linux-main (`src/linux/main.cpp`) ключ `-t <мкс>` поддерживает, но `torcs -h` его не показывает; в сборке 1.3.7 он может отсутствовать.
```bash
cd ~/ws_pilot && apptainer exec torcs-env.sif bash -c 'strings $(which torcs) | grep -iE "UDP Timeout|nodamage|noisy" | head'
```
Нет строки "UDP Timeout" -- ключ не поддержан: сообщить (скрипт всё равно поедет, но с 1-секундным таймаутом сервера; поле `skips` в JSON покажет пропуски).
После запуска проверить `grep "UDP Timeout" ~/ws_pilot/runs/ws-expert-*/w0.torcs.out`.

## 2. Тест зачистки (3 раунда подряд, ~2 мин, 1 узел)
```bash
cd ~/ws_pilot/code && sbatch hpc/sbatch/ws-cleanup.sbatch
```
```bash
squeue -u $USER
```
```bash
grep -E "ROUND|PORT_|ЗАНЯТ|занят|worker|exit" ~/ws_pilot/runs/ws-cleanup-*.out
```
Успех: `PORT_FREE_AFTER` у каждого воркера, нет `PORT_LEAK`/`ЗАНЯТ`/`занят`, `ps` пуст. Прислать этот grep.
Если `display mode "results only"` не взлетит (torcs.out пуст/падает): `DISPLAY_MODE=normal` -- добавить в `env ...` строку в run_workers.sh.

## 3. Эксперт на 4 трассах (только после успеха п.2; ~5-10 мин, 1 узел)
```bash
cd ~/ws_pilot/code && sbatch hpc/sbatch/ws-expert.sbatch
```
```bash
cat ~/ws_pilot/runs/ws-expert-*/summary.txt
```
Прислать summary.txt (круги/урон/вылеты + разница с Windows) и, если статус не `done`, `tail -n 20 ~/ws_pilot/runs/ws-expert-<jobid>/w0.log`.

## 4. Масштабирование 1/4/8/10 (+ 8+8 как "16") -- только после п.3
```bash
cd ~/ws_pilot/code && sbatch hpc/sbatch/ws-scale.sbatch
```
```bash
python3 ~/ws_pilot/code/hpc/scripts/summarize_scale.py ~/ws_pilot/runs/ws-scale-<arrayjobid> | tee ~/ws_pilot/runs/ws-scale-<arrayjobid>/table.txt
```
Прислать таблицу. 16 воркеров на одном узле невозможно (порты 3001-3010) -- это две задачи по 8 на разных узлах.

## Бюджет
Ядра узла: `sinfo -p cpu_short -o "%n %c %m" | head -3`. Core-hours ~ (число ядер узла) x (часы выполнения), --exclusive.
ws-cleanup ~ 2-3 мин, ws-expert ~ 5-10 мин, ws-scale 5 узлов x ~3 мин: при 64 ядрах ~ 3 + 10 + 16 = ~30; при 128 ядрах вдвое больше
(лимит --time = 6/15/8 мин, потолок 5x8 мин x ядра). Если ядер >= 128, сначала запускать только задачи массива 0-2: `sbatch --array=0-2 ...`.
Квота проекта общая: смотреть остаток у пользователя, не превышать ~31 000 core-hours нашей доли.
