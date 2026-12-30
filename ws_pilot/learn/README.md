# ws_pilot/learn — ES-оптимизация параметров эксперта

Минимизируем приспособленность: по каждой трассе `mean(время кругов 2..N)/t_ref` + 0.002*damage + 0.3*outs
+ 2*max(0, max|tp|-0.85) (запас до края); незавершённый заезд: 5 + 3*(1-доля кругов). Итог = взвешенное среднее по трассам
(corkscrew вес 2). theta в [0,1] по `BOUNDS`; theta0 = текущие значения Params. t_ref = время θ0 (калибровка при старте).
ES: антитетические пары, centered rank, Adam, шаг sigma адаптируется (доля кандидатов лучше среднего -> цель 0.2).
Устойчивость: на каждом поколении все кандидаты (и среднее) оцениваются с общим случайным сдвигом параметров (jitter=0.01 от диапазона,
меняется по поколениям); elite-проверка каждые `elite_every` пок.: лучший кандидат и среднее пересчитываются номинально + с другим jitter,
сохраняется лучший подтверждённый. Held-out (`--heldout`) считается ОДИН раз, после обучения, в выбор не входит.

## Файлы
`es.py` ядро (ES, optimize, чекпойнт), `fitness.py`, `backends.py` (mock/local/cluster + Evaluator), `es_run.py` CLI,
`test_es.py`, `configs/es_{mock,trial,full}.json`. HPC: `hpc/scripts/es_worker.py`, `es_client.py`, `es_episode.sh` (копия
run_episode.sh с вызовом es_client.py), `hpc/sbatch/ws-es.sbatch`. Выход: `runs/es/<tag>/{gens.jsonl,evals.jsonl,ckpt.json,t_ref.json}`,
`ws_pilot/models/<tag>/{best.json,heldout.json}` (overrides лучшего, метрики, конфиг, git, seed).

## Тест и локально (нужен numpy; на этой машине — Python 3.14)
    python -m ws_pilot.learn.test_es
    python -m ws_pilot.learn.es_run --config ws_pilot/learn/configs/es_mock.json          # мок, без TORCS
    python -m ws_pilot.learn.es_run --config <cfg> --backend local                            # Windows+TORCS, последовательно (медленно)
Возобновление: тот же --config/--run-dir (ckpt.json подхватывается сам). Лучшее -> `ExpertDriver(make_params(**best["overrides"]))`.

## PERUN
Файлы: `ws_pilot/`, `hpc/` (как в README_perun.md §0; scp заново после правок) + `sed -i 's/\r$//' hpc/scripts/* hpc/sbatch/*`.
На узле нужен `python3` с numpy (проверяется в sbatch; иначе `pip install --user numpy`/module).
    cd ~/ws_pilot/code && sbatch hpc/sbatch/ws-es.sbatch                      # пробный: es_trial, 40 мин
    ES_TAG=es1 ES_CFG=$PWD/ws_pilot/learn/configs/es_full.json ES_WALL_MIN=170 sbatch --time=03:00:00 hpc/sbatch/ws-es.sbatch
    tail -f ~/ws_pilot/runs/es/<tag>/gens.jsonl      # продолжение: повторный sbatch с тем же ES_TAG
Схема: в одном задании координатор (es_run, backend cluster) кладёт `exchange/tasks/<id>.json`; 10 слотов es_worker.py
(порт 3001+idx) забирают атомарным rename в `claimed/`, гонят apptainer+es_episode.sh и пишут `results/<id>.json`; инфра-сбои
повторяются 2 раза. Координатор остановится после поколения, которое ещё укладывается до ES_WALL_MIN, чекпойнт — после каждого поколения.
Held-out (один раз, после обучения): `ES_EXTRA=--heldout ES_TAG=<тот же> sbatch hpc/sbatch/ws-es.sbatch` (если поколения закончены, сразу идёт held-out).

## Бюджет (оценка; --exclusive = весь узел, предполагаю 128 ядер — проверить `sinfo -p cpu_short -o "%n %c"`)
Эпизод ~22 с (2 круга) / ~30 с (3 круга) с запуском TORCS, 10 воркеров. Реальное время смотреть в `wall_s` gens.jsonl.
- trial (3 трассы, 2 круга, 8 пар=17 оценок/пок.): 51 эпизод/пок. ≈ 2 мин; 14 пок.+elite+калибровка ≈ 35 мин -> ~75 core-h, потолок 45 мин = 96 core-h.
- full (7 трасс, 3 круга, 10 пар, 25 пок.): 21*7*25 = 3675 эп. * 30 с / 10 = 3.1 ч + elite ≈ 3.4 ч -> ~430 core-h (<500). Типичные 30 пок.×24 особи×7 трасс = 5000 эп. ≈ 560 core-h > 500, поэтому не дефолт.
Метрики: gens.jsonl (mean_fit, cand_best, success, sigma, best_score), evals.jsonl (по трассам: статус, круги, время, damage, outs, max|tp|),
best.json -> nominal_train (best vs default) и heldout.json.

## ES параметров MapDriver (driver "map", C07)
Конфиг `configs/es_map.json` (`"driver": "map"`, `"base_params"` = эксперт es_full2, фиксирован). Ищутся 18 параметров `map_space.TUNE`
(9 офлайн: mu, brake_scale, crest_k, dip_a, surf_pow, margin_open/wall/pit, df; 9 рантайм: v_scale, look_t, t_lead, k_e, k_acc_m, k_brk_m,
brake_dead_m, dev_max, fb_m), границы = `map_driver.BOUNDS`, theta0 = MapParams(). Задача кластеру: `{driver:"map", overrides:<эксперт>,
map_overrides:{...}}`. Таблица (s, e, v) кандидата строится на воркере в образе (`make_line.build_for`, numpy, ~3-4 с) отдельным процессом
`es_client.py --build-only` параллельно старту TORCS (es_episode.sh, ES_BUILD=1) и кладётся в $WORK воркера, не в каталог кода; клиент
читает её через `--line-file`. XML трасс в образе не нужен: трение/pit-зона берутся из `track/data/<трасса>.static.json`
(`python -m ws_pilot.track.surface --all` на Windows). Результат `models/<tag>/best.json`: `overrides` (эксперт) + `map_overrides`;
`evaluate --driver map --params best.json` и `ws_expert.py --driver map --params best.json` пересчитывают таблицу сами.
Тесты: `py -3.14 -m ws_pilot.learn.test_es`; локально с TORCS: `py -3.14 -m ws_pilot.learn.test_map_local --runs 2`.
Запуск: `hpc/scripts/push_es_map.ps1` (scp + sbatch `hpc/sbatch/ws-es-map.sbatch`).

## ES по трассам (C09)
Идея: общий вектор es_map_best.json даёт безопасность, а скорость/первый круг лучше подбирать на каждую трассу отдельно (карта трассы доступна).
`es_pertrack.py`: независимый ES на трассу, старт = es_map_best.json (theta0 из его map_overrides, недостающее = MapParams), sigma 0.03 (<=0.08),
lr 0.02, 8 пар, 12 пок.; `tune: "auto"` = 18 параметров C07 + любые новые ключи `map_driver.BOUNDS` (список `map_space.C07_KEYS` — снимок на C07);
`"all"` = весь BOUNDS. Трассы идут потоками (`parallel` 5) через один обмен -> 10 слотов заняты. Минимум 3 круга.
Фитнес (`fitness.episode_cost_pertrack`, ~1.0 у старта): `(w_lap1*l1/ref1 + w_rest*((1-bf)*mean(l2..N)+bf*best(l2..N))/ref_rest)/(w_lap1+w_rest)`
(w_lap1=2, w_rest=1, bf=0.5; ref = круги базового вектора, калибровка при старте) + `w_spread(3)*(max-min кругов 2..N)/ref_rest` + штрафы C07
(0.005*damage, 1.0*outs, 3*max(0,max|tp|-0.9)); незавершённый заезд 5+3*(1-доля). Evaluator(`fit=...`) включает этот режим.
Защита от переобучения: elite-проверка в es.optimize (лучший+среднее, номинал и jitter-вариант) + финальная `validate`: лучший и старт на (1+repeats)
номинальных прогонах (детерминизм: расхождение кругов <= det_tol_s) и 3 jitter-вариантах параметров. Принят, если все прогоны завершены,
номинальный выигрыш >= max(min_gain 0.003, 2*расхождение повторов), в худшем прогоне не хуже старта, damage <= старт+5, outs <= старт.
Принят -> `ws_pilot/models/es_map_per_track/<трасса>.json` (формат best.json: overrides + map_overrides + validation), иначе `rejected/<трасса>.json` и
остаётся общий вектор; `_summary.json` — сводка. Разные стартовые условия SCR не даёт (старт всегда с решётки) -> замена: jitter-варианты + повторы.
Held-out для режима «по трассе» не существует (трасса = цель); проверку на других трассах не проводим.
Загрузка: `track_params.resolve(track, general=None)` (stdlib): файл трассы, иначе общий es_map_best.json. Используется:
`drive_live --map <трасса>` (авто; `--no-per-track` отключает, `--params` = общий запасной вектор), `evaluate --driver map --per-track [--params general.json]`,
`ws_expert.py --driver map --per-track` (в кластере: `PER_TRACK=1 DRIVER=map PARAMS=<es_map_best.json> sbatch hpc/sbatch/ws-all.sbatch`).
Запуск: `py -3.14 -m ws_pilot.learn.es_pertrack --config ws_pilot/learn/configs/es_pertrack.json --backend mock --tracks corkscrew aalborg`;
кластер: `hpc/scripts/push_es_pertrack.ps1 -Tracks "..." -Tag pt_a [-Gens 12 -Pop 16 -WallMin 60 -Time 01:15:00]` (sbatch `hpc/sbatch/ws-es-pertrack.sbatch`,
env TRACKS/GENS/POP/LAPS/PARALLEL/ES_TAG/ES_WALL_MIN; повторный sbatch с тем же ES_TAG возобновляет). Не запускалось на кластере.
Бюджет: `py -3.14 -m ws_pilot.learn.budget [--tracks ..] [--pairs P --gens G]` (калибровка по runs/es_map_gens.jsonl: 180 с/пок. на 153 эп. = 11.77 слот-с/эп.;
накладные A=10 с/эп. ПРЕДПОЛОЖЕНИЕ, B=0.0106 с на секунду симуляции). 20 трасс, 3 круга:
- дешёвый (pairs 5 = POP 10, 8 пок., elite_every 4): 109 эп./трасса, 2180 эп., 1 задание ~53 мин = ~225 core-h (при A=6: 270).
- полный (pairs 8 = POP 16, 12 пок.): 229 эп./трасса, 4580 эп., 2 задания по ~55 мин (по 10 трасс) = ~471 core-h (при A=6: ~566, т.е. граница 500 -> нужно OK).
Состав эпизодов на трассу: калибровка 1 + база 2 + поколения G*(2P+1) + elite 4*ceil(G/E) + проверка 10.

## Оптимизация линии и скорости по узлам (C12, `line_opt.py`)
Поверх таблицы MapDriver (`build_for(track, mov)`): K узлов (~55 м) с поправками vk (лог-множитель скорости, [-0.30, +0.15]) и dk (сдвиг линии, [-2, 2] м),
периодический Catmull-Rom (локальный: узел влияет на ~4 соседних сегмента). `apply_to_table(tab, params)` меняет ТОЛЬКО поля `e` и `v` (читает `lo/hi`,
запас до границ 0.3 м). Файл `ws_pilot/models/line_opt/<трасса>.json` ({K, length, v[K], d[K], sig = подпись таблицы, meta}); подпись не совпадает ->
предупреждение (контроллер/таблица поменялись -> поправки надо переобучить). Подхватывают: `evaluate --driver map --per-track --line-opt [файл]`,
`drive_live --map <трасса>` (авто; `--no-line-opt` выключает), `ws_expert.py --line-opt` (кластер: `LINE_OPT=1` для ws-all.sbatch), `es_client.py` (ключи задачи `line_opt`, `trace`).
Алгоритмы (`--algo`): `seg` (по отрезкам: на каждой итерации m=6 эпизодов-фаз, каждый возмущает каждый 6-й узел; выигрыш узла = время его окна [g-2, g+4] сегментов
по телеметрии TraceWrap + безопасность в окне; принятые узлы сливаются и подтверждаются эпизодом, адаптивный шаг) и `cma` (sep-CMA-ES, диагональная ковариация, ранги,
элитная проверка на 3 jitter-вариантах). Фитнес `cost_of`: (1.0*круг1 + 0.3*средний круг 2..N)/1.3 + 0.05*damage (+1 при damage>0) + 15*outs + 60*max(0,max|tp|-0.9) +
незавершённый 300+60/круг + малая регуляризация шероховатости; хрупкость: `robust_cost = nom + 0.3*max(0, worst_variant - nom)`.
Локально: `py -3.14 -m ws_pilot.learn.line_opt --track corkscrew --algo seg --backend local --workers 3 --slot-base 1 --minutes 60 --run-dir runs/line_opt/seg_corkscrew [--install]`
(слоты 1.. = порты 3002..; порт 3001 свободен для других; эпизод с skips>1 / drained повторяется — иначе недетерминирован). Тесты: `py -3.14 -m ws_pilot.learn.test_line_opt`.
Кластер (не запускался): `hpc/scripts/push_line_opt.ps1` + `hpc/sbatch/ws-line-opt.sbatch`; стоимость: `py -3.14 -m ws_pilot.learn.line_opt_budget`.

### Робастный режим (C13): поправки, переносимые между окружениями
Нерегулярные поправки C12 (подогнанные под одну детерминированную симуляцию) на другой машине дают вылеты. `perturb.py` задаёт детерминированный (по seed)
ансамбль возмущений эпизода: шум руля/газа, пропуск кадра (`hold_p`), задержка старта, ±0.5% скорости цели, сдвиг/волна линии ±0.05 м (таблица копируется,
`map_driver.py` не менялся; драйвер оборачивается `PerturbWrap`). `evaluate(..., perturb=spec)`, задача `perturb` в `es_client.py`.
`line_opt --robust --ens-m 4`: каждый кандидат считается на M общих для итерации членах (меняются между итерациями), цель = (среднее + λ·худший)/(1+λ),
штрафы за damage/outs/|tp|>0.88 входят через худший; seg принимает узел, только если среднее окна лучше и худший член не хуже (0.08 с), без новой
проблемы ни в одном члене; подтверждение шага — по среднему и худшему (допуск `--worst-tol`). Границы: vk<=0.06, |dk|<=1 м, запас до края 0.5 м.
Проверка: `robust_eval.py` (ансамбль для любого файла), `cross_check.py run/verdict` (ноутбук: штатный evaluate x2, независимый ансамбль scale 1.5, сравнение
с кластерным логом, `--install` только при успехе). Кластер: `hpc/scripts/push_line_opt_robust.ps1` + `hpc/sbatch/ws-line-opt-robust.sbatch` (не запускался).
