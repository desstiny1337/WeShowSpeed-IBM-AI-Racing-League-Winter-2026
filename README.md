# Gym-TORCS

> **WeShowSpeed — IBM AI Racing League, Winter 2026.**
> Как работать над проектом — [CONTRIBUTING.md](CONTRIBUTING.md). История изменений — [specs/CHANGELOG.md](specs/CHANGELOG.md).
> Third-party code and licenses — [see below](#third-party-code-and-licenses).
>
> **How to run our car:** start TORCS (Race → Practice → New Race, driver `scr_server`), then
> `python torcs_jm_par.py` (official entry point, port 3001). It runs our driver `drive_example()`
> from `snakeoil3_gym.py`; `python snakeoil3_gym.py` does the same. Options: `-p PORT`, `--params FILE`, `--log FILE`.
>
> **One-file version for the submission:** [submission/WeShowSpeed.py](submission/WeShowSpeed.py), the same driver with
> its track data inside. A version [without any track data](#prepared-track-data) is next to it.
>
> **Livery for the mass start:** [livery/](livery/README.md) (`car1-ow1.rgb`).

# Our driver (WeShowSpeed)

A rule-based driver whose numeric parameters are tuned by evolution (CMA-ES) on an HPC cluster.
During the race it reads only the standard SCR sensors (19 track range finders, `angle`, `trackPos`, speeds, rpm,
wheel spin, damage, opponents) and uses only the Python standard library. There is no neural network or other
machine learning model in use. All parameters live in `DEFAULT_PARAMS` at the top of
[`snakeoil3_gym.py`](snakeoil3_gym.py); `--params file.json` overrides any subset.
On tracks it recognises it also uses [prepared track data](#prepared-track-data).

## How it drives

| Part | What it does | Spec |
|------|--------------|------|
| Speed target | Free distance ahead from the range finders; target speed from a braking model `v² = v_c² + 2·a·d` with a safety margin | [0008](specs/0008-brake-and-params.md) |
| Speed per corner | The radius of the corner ahead is estimated from the track edge points seen by the range finders (curvature through neighbouring points); the corner speed is `v_c = √(k·R) + offset` instead of one fixed value | [0020](specs/0020-per-corner-speed.md) |
| Learning over laps | During the race the driver remembers where something went wrong (damage, near the edge, large yaw) and sets a speed cap on that stretch for the next laps; clean laps raise the caps again. On Corkscrew laps 2–3 are ~4 s faster than lap 1 | [0020](specs/0020-per-corner-speed.md) |
| Wall guard | Near the track edge and still moving outward: brake and steer back toward the centre | [0019](specs/0019-damage-avoidance.md) |
| Steering | Track angle + position + direction of the longest range finder | [0008](specs/0008-brake-and-params.md) |
| Brakes / throttle | Proportional control with ABS and traction control from wheel spin | [0008](specs/0008-brake-and-params.md) |
| Gears | By rpm, with protection against 1↔2 hunting under wheel spin | [0017](specs/0017-gearbox-wheelspin-hunting.md) |
| Recovery | Off-track return and reverse when stuck | [0008](specs/0008-brake-and-params.md) |
| Planned line | A line and speed plan for the whole lap, from the prepared track data or from the map the driver builds itself on lap 1 | [0027](specs/0027-path-tracking-planned-line.md), [0030](specs/0030-track-map-database.md) |
| Opponents | Keeps its distance to the car ahead, moves aside to overtake, avoids side contact, backs off after a spin | [0041](specs/0041-opponents.md), [0054](specs/0054-fewer-contacts.md) |
| Experimental (off by default) | Slip-angle control, steer-lock slowdown, small network for overtaking, attack plan | [0023](specs/0023-lateral-grip-control.md), [0042](specs/0042-opponent-net.md), [0055](specs/0055-attack-plan.md) |

## Prepared track data

The driver carries data about the tracks that come with TORCS. We describe it here so that everyone can see what it is.

- **[`maps/track_maps.json`](maps/track_maps.json)**: geometry of 38 stock tracks (curvature, width, height along the lap),
  computed from the public TORCS track files by [`tools/build_track_maps.py`](tools/build_track_maps.py).
- **[`maps/track_tune.json`](maps/track_tune.json)**: speed corrections for 19 road tracks, found beforehand by running the
  driver many times in the simulator ([`tools/tune_tracks.py`](tools/tune_tracks.py),
  [0049](specs/0049-known-track-tuning.md), [0050](specs/0050-known-track-tuning-pass-2.md)). Eight of these tracks have
  a second, faster set, used only while no other car is seen on the track, as in qualifying
  ([0059](specs/0059-solo-track-corrections.md)).

The files contain only numbers, no model. The driver is not told which track it is on: on lap 1 it compares the curvature
and width it measures with the stored tracks and uses the data only when one track clearly fits. On an unknown track it
drives by its sensors and builds its own map. The simulator, the car and the track files are not changed.

**Version without track data:** [`submission/WeShowSpeed_no_track_data.py`](submission/WeShowSpeed_no_track_data.py) contains
nothing about any track and learns every track from its sensors ([0052](specs/0052-no-data-fallback.md)). The same mode in the
normal driver: `--params params/no_data.json`. Three laps from a standing start: Corkscrew 209.3 s (193.9 s with the data),
Aalborg 203.8 s (188.1 s).

Both files are built from `snakeoil3_gym.py` by [`tools/build_single_file.py`](tools/build_single_file.py)
([0056](specs/0056-single-file-submission.md), [0057](specs/0057-no-track-data-build.md)); do not edit them by hand.

## How the parameters were tuned

- [`fitness.py`](fitness.py) runs TORCS headless (`torcs -r race.xml`) on a set of tracks and turns the
  telemetry into one score: lap time + penalties for damage, time off track and (optionally) sliding.
  A simulator crash or an unfinished lap is detected and graded by progress.
- [`train_cma.py`](train_cma.py) runs CMA-ES: 20 candidates per generation, 10 simulators in parallel on
  one node (UDP ports 3001–3010), checkpoints and resume.
- Runs on the TUKE PERUN HPC cluster with SLURM and an Apptainer image ([`hpc/`](hpc/README.md)).
- Training on 14–15 road tracks, 3 laps (the qualification format); 5 more tracks kept out of training
  to check that the driver generalises to tracks it has never seen.

| Version | What changed | Result (car1-ow1, no opponents) |
|---------|--------------|----------------------------------|
| hand-tuned (0008) | braking by range finders | Corkscrew 106.7 s |
| run3 (0015) | first CMA-ES run, 8 tracks | Corkscrew 76.4 s |
| run4 (0018) | 14 tracks, damage penalty | same speed, damage on alpine-2 243 → 41 |
| run7b (0022) | per-corner speed + learning over laps, 3-lap training | 15 tracks: −2.7 % time, −66 % damage vs run4; unseen tracks −4.2 % |
| run22b (0040) | planned line, track data | Corkscrew 72.49 / 67.32 / 67.01 s |
| 0054 | corrections for 19 tracks, traction control, opponents | Corkscrew 67.78 / 63.70 / 63.82 s |
| **current (0059)** | faster corrections on 8 tracks when alone | Corkscrew 67.32 / 63.29 / 63.24 s |

Checked in the TORCS window with the one-file version (Windows, 2026-12-27, [0059](specs/0059-solo-track-corrections.md)):

| Run | Time | Damage |
|-----|------|--------|
| Corkscrew, alone, 3 laps | 194.34 s | 0 |
| Aalborg, alone, 3 laps | 189.43 s | 0 |
| Ole-road-1, alone, 3 laps | 291.02 s | 20 |
| Corkscrew, 5 TORCS robots, 5 laps, last on the grid | 336.84 s, finished 1st | 578 |

For reference, the TORCS built-in robot *inferno* on the same car does one Corkscrew lap from a standing
start in 74.43 s.

## Known limitations

- **e-track-1 crashes the simulator.** Not a driver error: infinite recursion in the `scr_server`
  range finder code (`sensors.cpp`) at one car position (~785 m). Built-in robots pass it. We may not
  change the simulator, so this is documented in specs [0016](specs/0016-sim-crash-detection.md) and
  [0018](specs/0018-run4-default-params.md). With the track data the driver passes this place in most runs; the version
  without track data does not finish this track.
- The corner radius estimate assumes noise-free range finders (the TORCS default). With `-noisy`
  sensors use `--params params/run4_best.json`.
- Only road tracks are tuned. Ovals are driven cleanly but below the limit; on dirt tracks the car leaves the track
  now and then, and it does not finish dirt-2.
- Contacts with opponents still happen, mostly side by side in corners and in the pack on lap 1.

Every change has a spec with the motivation, how it was checked and the measured result:
[specs/CHANGELOG.md](specs/CHANGELOG.md).

# Original gym_torcs README

Gym-TORCS is the reinforcement learning (RL) environment in TORCS domain with OpenAI-gym-like interface.
TORCS is the open-rource realistic car racing simulator recently used as RL benchmark task in several AI studies.

Gym-TORCS is the python wrapper of TORCS for RL experiment with the simple interface (similar, but not fully) compatible with OpenAI-gym environments. The current implementaion is for only the single-track race in practie mode. If you want to use multiple tracks or other racing mode (quick race etc.), you may need to modify the environment, "autostart.sh" or the race configuration file using GUI of TORCS.

This code is developed based on vtorcs (https://github.com/giuse/vtorcs)
and python-client for torcs (http://xed.ch/project/snakeoil/index.html).

The detailed explanation of original TORCS for AI research is given by Daniele Loiacono et al. (https://arxiv.org/pdf/1304.1672.pdf)

Because torcs has memory leak bug at race reset.
As an ad-hoc solution, we relaunch and automate the gui setting in torcs.
Any better solution is welcome!

# Requirements
We are assuming you are using Ubuntu 14.04 LTS/16.04 LTS machine and installed
* Python 3
* xautomation (http://linux.die.net/man/7/xautomation)
* OpenAI-Gym (https://github.com/openai/gym)
* numpy
* vtorcs-RL-color (installation of vtorcs-RL-color is explained in vtorcs-RL-color directory)

# Example Code
The example code and agent are written in example_experiment.py and sample_agent.py.

# Initialization of the Race
After the insallation of vtorcs-RL-color, you need to initialize the race setting. You can find the detailed explanation in a document (https://arxiv.org/pdf/1304.1672.pdf), but here I show the simple gui-based setting.

So first you need to run
```
sudo torcs
```
in the terminal, the GUI of TORCS should be launched.
Then, you need to choose the race track by following the GUI (Race --> Practice --> Configure Race) and open TORCS server by selecting Race --> Practice --> New Race. This should result that TORCS keeps a blue screen with several text information.

If you need to treat the vision input in your AI agent, you have to set the small image size in TORCS. To do so, you have to run
```
python snakeoil3_gym.py
```
in the second terminal window after you open the TORCS server (just as written above). Then the race starts, and you can select the driving-window mode by F2 key during the race.

After the selection of the driving-window mode, you need to set the appropriate gui size. This is done by using the display option mode in Options --> Display. You can select the Screen Resolution, and you need to select 64x64 for visual input (our immplementation only support this screen size, other screen size results the unreasonable visual information). Then, you need to shut down TORCS to complete the configuration for the vision treatment.


# Simple How-To

```python
from gym_torcs import TorcsEnv

#### Generate a Torcs environment
# enable vision input, the action is steering only (1 dim continuous action)
env = TorcsEnv(vision=True, throttle=False)

# without vision input, the action is steering and throttle (2 dim continuous action)
# env = TorcsEnv(vision=False, throttle=True)

ob = env.reset(relaunch=True)  # with torcs relaunch (avoid memory leak bug in torcs)
# ob = env.reset()  # without torcs relaunch

# Generate an agent
from sample_agent import Agent
agent = Agent(1)  # steering only
action = agent.act(ob, reward, done, vision=True)

# single step
ob, reward, done, _ = env.step(action)

# shut down torcs
env.end()
```

# 

# Add Noise in Low-dim Sensors

If you want to apply sensor noise in low-dimensional sensors, you should 

```
os.system('torcs -nofuel -nodamage -nolaptime -vision -noisy &')
os.system('torcs -nofuel -nolaptime -noisy &')
```

at 33 & 35th lines in gym_torcs.py

# Great Application
gym-torcs was utilized in DDPG experiment with Keras by Ben Lau. 
This experiment is really great!

https://yanpanlau.github.io/2016/10/11/Torcs-Keras.html

# Acknowledgement
gym_torcs was developed during the spring internship 2016 at Preferred Networks.

# Third-party code and licenses

This repository is a fork of an open-source project and builds on other open-source work.
Everything not written by our team is listed here.

## Code

| Component | Author / source | License | Where it is used |
|-----------|-----------------|---------|------------------|
| gym_torcs | Naoto Yoshida, [ugo-nama-kun/gym_torcs](https://github.com/ugo-nama-kun/gym_torcs) | MIT (see [LICENSE](LICENSE)) | Upstream of this fork: `gym_torcs.py`, `sample_agent.py`, `example_experiment.py`, `autostart.sh` (unchanged) |
| Snake Oil (Python SCR client) | Chris X Edwards, [xed.ch/project/snakeoil](http://xed.ch/project/snakeoil/index.html); Python 3 port from gym_torcs | see the author's page | `Client`, `ServerState`, `DriverAction` in `snakeoil3_gym.py` (also copied into `snakeoil3_jm2.py`, `jmcncarai.py`) |
| vtorcs-RL-color | TORCS team, [giuse/vtorcs](https://github.com/giuse/vtorcs), RL patches from gym_torcs | GPL v2 (see [vtorcs-RL-color/COPYING](vtorcs-RL-color/COPYING)) | `vtorcs-RL-color/` (vendored, not modified by us) |
| SCR server (`scr_server` robot) | Daniele Loiacono et al., Simulated Car Racing championship; package from [ibm-ai-racing/racing-league](https://github.com/ibm-ai-racing/racing-league) | GPL v2 or later | Simulator side; `hpc/scr_server.xml` is its config with all slots set to `car1-ow1` |
| TORCS 1.3.7 | TORCS team, [fmirus/torcs-1.3.7](https://github.com/fmirus/torcs-1.3.7) | GPL v2 or later | Built inside the HPC container image (`hpc/torcs-env.def`), not stored in this repository |
| TORCS track files (geometry) | Track authors named in each track file header (E. Espie, B. Wymann, C. Alexopoulos, C. Guionneau, C. Dimitrakakis and others), TORCS 1.3.7 | GPL v2 or later | `maps/track_maps.json`: centre-line lengths / curvatures / widths derived from the track files by `tools/build_track_maps.py` (authors per track in the file) |

## Python libraries

| Library | License | Used by |
|---------|---------|---------|
| [numpy](https://numpy.org/) | BSD-3-Clause | `train_cma.py`, `sample_agent.py` |
| [matplotlib](https://matplotlib.org/) | Matplotlib License (PSF-based) | analysis / example agent |
| [cma (pycma)](https://github.com/CMA-ES/pycma) | BSD-3-Clause | `train_cma.py` (CMA-ES parameter search) |
| [gym](https://github.com/openai/gym) (optional) | MIT | `gym_torcs.py` only |

The competition driver itself (`snakeoil3_gym.py`) uses only the Python standard library.
Versions are pinned in [requirements.txt](requirements.txt).

## Written by our team (WeShowSpeed)

- Driving logic in `snakeoil3_gym.py`: `drive_example()` (steering, braking by range finders,
  ABS/TCS, gear shifting by rpm, recovery, corner radius estimate, learning over laps, wall guard,
  slip control, planned line, track recognition, racing with opponents), `DEFAULT_PARAMS` / `--params`,
  telemetry logger `--log`.
- `maps/track_tune.json`, `tools/`, the one-file versions in `submission/`.
- `fitness.py` — multi-track evaluation of a parameter set; `train_cma.py` — CMA-ES optimizer;
  tuned parameter sets in `params/`.
- `hpc/` — container definition, SLURM scripts and setup for the HPC cluster.
- Race configs `practice.xml`, `quickrace.xml`; process docs `CONTRIBUTING.md` and `specs/`.

Change history with motivation for each step: [specs/CHANGELOG.md](specs/CHANGELOG.md).
