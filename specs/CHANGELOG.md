# Журнал изменений

Новые записи сверху. Формат: `дата | NNNN | автор | кратко | статус`.

| Дата       | Спека | Автор  | Кратко                                   | Статус |
|------------|-------|--------|------------------------------------------|--------|
| 2026-11-29 | [0025](0025-readme-driver-overview.md) | Hlib   | README: раздел «Our driver» для жюри — как едет машина, как подбирались параметры (CMA-ES на HPC), результаты версий, известные ограничения; описание форка — под «Original gym_torcs README» | in-progress |
| 2026-11-29 | [0024](0024-racing-line-clean-fitness.md) | Hlib   | Траектория «снаружи — апекс — снаружи»: направление и расстояние до поворота по дальномерам → цель trackPos вместо центра (8 новых параметров, по умолчанию выкл., в поиске CMA-ES 48); `fitness.py`: время в заносе `slip_s` (\|β\| > `--slip-deg`) и штраф `--k-slip` (по умолчанию 0 — оценки прежние) | in-progress |
| 2026-11-28 | [0023](0023-lateral-grip-control.md) | Hlib   | Меньше заносов: угол увода β = atan2(speedY, speedX) → срезка газа/тормоза (как ESC), замедление при «сыром» руле за упором, \|β\| как событие обучения по кругам (6 новых параметров, по умолчанию нейтральны, в поиске CMA-ES 40); разбор `runs/0022_corkscrew.csv` | in-progress |
| 2026-11-28 | [0022](0022-run7b-default-params.md) | Hlib   | `DEFAULT_PARAMS` = run7b (`params/run7b_best.json`): включены скорость поворота по радиусу, пределы по кругам, страж края; 3 круга на 15 трассах −2.7 % времени, урон −66 %; на новых трассах −4.2 %; e-track-1 по-прежнему падает; локально Corkscrew 75.83 / 72.03 / 71.87 с без урона | done |
| 2026-11-28 | [0021](0021-fitness-equal-lap-times.md) | Hlib   | `fitness.py`: круг с тем же временем, что и предыдущий, больше не теряется (конец круга — ещё и по сбросу `curLapTime`); из-за этого run7 (3 круга) получал ложные оценки | in-progress |
| 2026-11-28 | [0020](0020-per-corner-speed.md) | Hlib   | Скорость под поворот: радиус дуги по дальномерам (кривизна Менгера по точкам краёв) → v = √(k·R) вместо одной `v_corner`; обучение по кругам — пределы скорости по `distFromStart` после урона/выезда/заноса (8 новых параметров, по умолчанию нейтральны, в поиске CMA-ES 34) | in-progress |
| 2026-11-27 | [0019](0019-damage-avoidance.md) | Hlib   | Против урона: замедление, зависящее от скорости, страж края трассы, плавный тормоз на высокой скорости (8 новых параметров, по умолчанию нейтральны, добавлены в поиск CMA-ES); колонки `z`, `speedZ` в логе | in-progress |
| 2026-11-27 | [0018](0018-run4-default-params.md) | Hlib   | `DEFAULT_PARAMS` = лучший набор CMA-ES run4 (`params/run4_best.json`, 14 трасс, штраф за урон): скорость как у run3, урон alpine-2 243 → 41, ole-road-1 212 → 112; e-track-1 по-прежнему падает (ошибка `scr_server`); локально Corkscrew 77.11 с | done |
| 2026-11-27 | [0017](0017-gearbox-wheelspin-hunting.md) | Hlib   | Коробка: при пробуксовке на 1-й больше нет «охоты» 1↔2 (застревание на Corkscrew в 0015); отношения передач учатся на ходу; FITNESS run3 650.87 → 651.00; локально Corkscrew 77.05 с | done |
| 2026-11-27 | [0016](0016-sim-crash-detection.md) | Hlib   | `fitness.py`: падение TORCS (segfault на e-track-1) ловится за ~1 с → статус `sim_crash` с градуированным баллом вместо `timeout` 10000; флаги `--k-damage`/`--k-offtrack`; план run4 (15 трасс + 5 отложенных) | in-progress |
| 2026-11-27 | [0015](0015-run3-default-params.md) | Hlib   | `DEFAULT_PARAMS` = лучший набор CMA-ES run3 (`params/run3_best.json`): Corkscrew 76.43 с вместо 106.65; риск — падение TORCS на e-track-1 | in-progress |
| 2026-11-27 | [0014](0014-livery.md) | Hlib   | Ливрея команды в репо: `livery/car1-ow1.rgb` + PNG-превью и инструкция; `*.rgb`/`*.png` binary в `.gitattributes` | in-progress |
| 2026-11-27 | [0013](0013-official-entry-point.md) | Hlib   | `python torcs_jm_par.py` (официальная точка входа) запускает наш драйвер через `snakeoil3_gym.main()`; убрана отладочная заглушка | in-progress |
| 2026-11-27 | [0012](0012-third-party-credits.md) | Hlib   | README: раздел «Third-party code and licenses» (п. 9.3 регламента) — откуда взят чужой код, лицензии, что написано командой | done |
| 2026-11-26 | [0011](0011-same-car-all-ports.md) | Hlib   | В образе порты 3002–3010 были на `car1-trb1`: `hpc/scr_server.xml` (все слоты `car1-ow1`) + bind в sbatch, проверка портов в gen 0 `train_cma.py` (код 3), шире границы поиска | done |
| 2026-11-26 | [0010](0010-cma-es-training.md) | Hlib   | `train_cma.py`: CMA-ES по 18 параметрам, 10 параллельных оценок `fitness.py`, контрольные точки; SLURM-задача и установка numpy/cma для PERUN | done |
| 2026-11-26 | [0009](0009-fitness-evaluator.md) | Hlib   | `fitness.py`: прогон параметров на 8 трассах (`torcs -r`), разбор CSV, один балл `FITNESS`; фикс `-p` в `snakeoil3_gym.py` | done |
| 2026-11-26 | [0008](0008-brake-and-params.md) | Hlib   | Торможение по дальномерам, ABS/TCS, передачи по rpm, выезд/задний ход; `DEFAULT_PARAMS` + `--params file.json` | done |
| 2026-11-16 | [0007](0007-branch-workflow.md) | Hlib   | Личные ветки dev/* и слияние в master через PR | done |
| 2026-11-09 | [0006](0006-telemetry-logger.md) | Hlib   | Логгер телеметрии `--log file.csv` + итоговая сводка; исходный заезд: 234 км/ч, вылет на 426 м без торможения | done |
| 2026-11-09 | [0005](0005-baseline-run-corkscrew.md) | Hlib   | Исходный заезд: без тормоза — вылет в повороте, круг не пройден | done |
| 2026-11-09 | [0004](0004-requirements.md) | Hlib   | requirements.txt (numpy, matplotlib), раздел «Окружение» | done |
| 2026-11-09 | [0003](0003-contributing-guide.md) | Hlib   | CONTRIBUTING.md — правила работы команды | done |
| 2026-11-09 | [0002](0002-corkscrew-race-configs.md) | Hlib   | practice.xml → Corkscrew, новый quickrace.xml для `-T` | done |
| 2026-11-08 | [0001](0001-baseline.md) | Hlib   | Снимок базового состояния проекта | done |
