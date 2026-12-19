#!/usr/bin/env python3
'''Fitness evaluator for one driver parameter set (spec 0009).

Runs snakeoil3_gym.py with --params on a list of tracks against TORCS in
results mode (`torcs -r race.xml`, no graphics), parses the telemetry CSV of
every run and prints one scalar fitness (lower = better):

    python3 fitness.py --params params/default.json
    ...
    FITNESS 1234.567890

Offline mode (no simulator): score existing telemetry CSVs.

    python3 fitness.py --score-csv runs/0008_local_corkscrew.csv --laps 1

Robustness (spec 0038, all off by default): --perturb '{"hold_p":0.001,"hold_n":8}'
runs every track (again, or only that with --no-nominal) under test conditions of the
driver (snakeoil3_gym.PERTURB_KEYS: repeated / delayed actions, sensor noise, ...);
--k-osc adds a penalty for steering weave at speed.

Races with bots (spec 0044): with a --race-template that has drivers other than
scr_server every race gets its own fresh TORCS home (--fresh-home, --home-src),
so bots that learn between races do not make the result depend on earlier races.

Standard library only. Exit code 0 even when a track fails (the failure is in
the score); 2 only for usage errors.
'''

import argparse
import csv
import json
import math
import os
import re
import shlex
import shutil
import signal
import subprocess
import sys
import time
import zlib

HERE= os.path.dirname(os.path.abspath(__file__))

# == Track set ==
# Default tracks ("category/name"), all measured with params/default.json in spec 0008.
DEFAULT_TRACKS= [
    'road/corkscrew',
    'road/aalborg',
    'road/alpine-1',
    'road/e-track-2',
    'road/g-track-1',
    'road/forza',
    'road/wheel-1',
    'road/ruudskogen',
]
# Reference 1-lap times, s (spec 0008, params/default.json, HPC, torcs -r, car1-ow1).
# Used only to shorten the sim time limit with --time-limit-factor.
REFERENCE_LAP_TIME= {
    'corkscrew': 104.6, 'aalborg': 97.3, 'alpine-1': 189.1, 'e-track-2': 161.9,
    'g-track-1': 55.9, 'forza': 120.3, 'wheel-1': 117.0, 'ruudskogen': 91.2,
}

# == Scoring (all in seconds of "equivalent lap time", minimized) ==
K_DAMAGE= 0.01            # s per damage point (1000 damage = 10 s, ~10% of a lap).
K_OFFTRACK= 1.0           # s per second spent with |trackPos| > OFFTRACK_TRACKPOS.
UNFINISHED_PENALTY= 1.0   # unfinished: T + UNFINISHED_PENALTY*(1 - progress)*T (+ penalties).
FAIL_SCORE= 10000.0       # per track: no CSV / driver error / wall timeout / sim did not start.
SIM_CRASH_PENALTY= 1.0    # sim_crash (spec 0016): unfinished score + SIM_CRASH_PENALTY*T, so any crash
                          # is worse than any unfinished/finished run and a later crash beats an earlier one.
OFFTRACK_TRACKPOS= 1.0    # |trackPos| above this counts as off track (same as the logger).
FINISH_PROGRESS_MIN= 0.995 # last-lap fallback: progress needed when the final crossing is not logged.
# Clean driving (spec 0024): slip_s = seconds with body slip angle |beta| = |atan2(speedY, speedX)|
# above SLIP_PENALTY_DEG while speedX > SLIP_MIN_SPEED; score += K_SLIP*slip_s. K_SLIP 0 -> scores unchanged.
K_SLIP= 0.0               # s per second of sliding (--k-slip).
SLIP_PENALTY_DEG= 15.0    # deg, |beta| above this counts as sliding (--slip-deg).
SLIP_MIN_SPEED= 30.0      # km/h, below this speedX beta is not counted (same as the driver).
# Steering oscillation (spec 0038): the logged steer is split into swings between turning points
# (a turning point is confirmed once steer has come back OSC_HYST from it); a swing of at least
# OSC_DSTEER that takes at most OSC_T s with speedX > OSC_MIN_SPEED at both ends is a weave.
# osc_s = total duration of such swings; score += K_OSC*osc_s. K_OSC 0 -> scores unchanged.
K_OSC= 0.0                # s per second of weaving (--k-osc).
OSC_DSTEER= 0.3           # steer units (-1..1), smallest swing counted (--osc-dsteer).
OSC_T= 0.4                # s, longest swing counted (one half period; 0.4 s = 1.25 Hz and faster).
OSC_HYST= 0.05            # steer units, turning point hysteresis (ignores step-to-step jitter).
OSC_MIN_SPEED= 120.0      # km/h, slower swings are not counted (--osc-speed).
# Robustness runs (spec 0038, --perturb): the driver runs again under test conditions (sensor noise,
# delayed action, ...: snakeoil3_gym.PERTURB_KEYS), passed in this environment variable.
PERTURB_ENV= 'SNAKEOIL_PERTURB'
# Races with opponents (spec 0041, information only, not in the score): a rise of damage while the
# nearest car (log column opp_min) is closer than CONTACT_OPP_M is a contact; rises within
# CONTACT_MERGE_M of distRaced of the previous contact belong to it.
CONTACT_OPP_M= 6.0
CONTACT_MERGE_M= 30.0
# Shifted line (spec 0046, information only, not in the score; log columns opp_q, opp_front of specs
# 0041+, 0 without them): the car at the track edge (|trackPos| > QEDGE_TRACKPOS) while the overtaking
# offset of the line is more than Q_MIN_M (one excursion = rows within QEDGE_MERGE_M of distRaced), and
# the offset held while the nearest car ahead is still farther than QFAR_M (but seen by the sensor).
QEDGE_TRACKPOS= 0.95
Q_MIN_M= 0.3
QEDGE_MERGE_M= 60.0
QFAR_M= 40.0
OPP_NONE_M= 199.0         # opponents sensor value from which no car is seen (range 200 m).
# Overtaking attempts (spec 0047, information only, not in the score): an attempt = rows with a target offset
# |opp_qt| > ATT_QT_M (gaps up to ATT_MERGE_S belong to it). Passed = more cars behind us ATT_AFTER_S after its end
# than at its start (log column at_passed, older logs: racePos), held = still so ATT_HOLD_S later.
ATT_QT_M= 0.5
ATT_MERGE_S= 1.0
ATT_AFTER_S= 1.0
ATT_HOLD_S= 3.0
OFF_AFTER_S= 3.0          # s after leaving the track in which the lowest speed is looked for.
# Fresh TORCS home (spec 0044): the `torcs` script uses $HOME/.torcs as its local dir, and the bots
# bt / damned keep per-track learning there (drivers/<bot>/<idx>/race/<track>.karma) that the next
# race reads. With --fresh-home every run gets its own home: these parts of the source .torcs are
# copied (without --home-src: only the config, no bot learning), the results dir never.
FRESH_HOME_PARTS= ['config', os.path.join('drivers', 'human')]
HOME_SKIP= ('results',)

# == Run control ==
STEPS_PER_S= 50           # SCR server: one step = 20 ms of sim time.
DEFAULT_MAX_LAP_TIME= 300.0   # s of sim time per lap before the run is cut (unfinished).
DEFAULT_TIME_LIMIT_FACTOR= 3.0  # per-lap limit = min(max_lap_time, factor*reference); 0 = off.
START_MARGIN_S= 3.0       # s of sim time added to the step limit for the start countdown.
DEFAULT_SIM_START_WAIT= 1.5   # s between starting torcs and starting the driver.
DEFAULT_CONNECT_TIMEOUT= 5.0  # s wall; the driver must connect before this. Must stay below
                              # ~7 s: after that snakeoil3_gym.py runs `pkill torcs` itself.
DEFAULT_WALL_TIMEOUT= 120.0   # s wall per track for the driver process.
KILL_GRACE_S= 3.0         # s to wait after SIGINT/SIGTERM before SIGKILL.
POLL_S= 0.05              # s between driver/simulator status polls.
SIM_EXIT_GRACE_S= 1.0     # s to let the driver exit by itself after the simulator exits; still running
                          # after that (and no ***shutdown*** seen) = sim_crash.
SIM_CRASH_MARKER= 'Segmentation fault'  # printed by the `torcs` shell wrapper when torcs-bin crashes.
MIN_ROWS= 10              # fewer CSV rows than this = no data.
LAP_RESET_DROP_S= 1.0     # curLapTime falling by more than this between rows = lap clock reset (spec 0021).
LAP_RESET_WINDOW= 10      # rows after a reset in which a lastLapTime change belongs to the same lap.
BASE_PORT= 3001           # scr_server driver idx N listens on BASE_PORT + N.
MAX_SCR_IDX= 9            # scr_server supports driver idx 0..9.

CSV_COLUMNS= ['step', 'curLapTime', 'lastLapTime', 'distFromStart', 'distRaced',
              'speedX', 'trackPos', 'damage']
# Read when present; a missing column or an unparsable value gives None (the row is kept).
OPTIONAL_COLUMNS= ['speedY', 'steer', 'gear', 'gear_cmd',
                   'opp_min', 'racePos',  # spec 0041
                   'opp_q', 'opp_front',  # spec 0046
                   'opp_qt', 'at_state', 'at_passed', 'off_mode']  # spec 0047
SHIFT_LOOK= 6             # rows after a commanded gear change searched for the new gear (spec 0038).


# ---------------------------------------------------------------- CSV analysis

def read_telemetry(path):
    '''Read the logger CSV into a list of dicts of floats (CSV_COLUMNS, plus
    OPTIONAL_COLUMNS as float or None). Rows whose CSV_COLUMNS do not parse
    (e.g. a truncated last line) are skipped.
    Returns None if the file is missing or has no header.'''
    try:
        f= open(path, newline='', encoding='utf-8')
    except OSError:
        return None
    rows= []
    with f:
        reader= csv.DictReader(f)
        if not reader.fieldnames or any(c not in reader.fieldnames for c in CSV_COLUMNS):
            return None
        for r in reader:
            try:
                row= {c: float(r[c]) for c in CSV_COLUMNS}
            except (TypeError, ValueError):
                continue
            for c in OPTIONAL_COLUMNS:
                try:
                    row[c]= float(r[c])
                except (KeyError, TypeError, ValueError):
                    row[c]= None
            rows.append(row)
    return rows


def estimate_track_length(rows):
    '''Track length L, m. Exact if the car crossed the start line forward:
    at the crossing distRaced grows by (L - dfs_prev) + dfs_cur, so
    L = dR_cur - dR_prev + dfs_prev - dfs_cur. Otherwise L ~ max(distFromStart)
    (the car starts behind the line, error <= grid offset, ~10-25 m).'''
    for a, b in zip(rows, rows[1:]):
        if a['distFromStart'] - b['distFromStart'] > 100.0 and b['distRaced'] > a['distRaced']:
            L= b['distRaced'] - a['distRaced'] + a['distFromStart'] - b['distFromStart']
            if L > 100.0:
                return L, 'wrap'
    return max(r['distFromStart'] for r in rows), 'max_dfs'


def steer_weaving(rows, dsteer=None, t_max=None, v_min=None):
    '''Spec 0038: (osc_s, osc_n) = total duration (s) and number of the fast large steering
    swings (see OSC_*; dsteer / t_max / v_min override OSC_DSTEER / OSC_T / OSC_MIN_SPEED).
    Rows without a steer value are skipped.'''
    ds= OSC_DSTEER if dsteer is None else dsteer
    tm= OSC_T if t_max is None else t_max
    vm= OSC_MIN_SPEED if v_min is None else v_min
    idx= [i for i, r in enumerate(rows) if r.get('steer') is not None]
    if len(idx) < 3:
        return 0.0, 0
    S= [rows[i]['steer'] for i in idx]
    pts= []                     # turning points (positions in idx)
    d, mn, mx, ext= 0, 0, 0, 0  # d: 0 = no direction yet, +1 rising, -1 falling
    for j in range(1, len(S)):
        s= S[j]
        if d == 0:
            if s < S[mn]:
                mn= j
            if s > S[mx]:
                mx= j
            if S[mx] - S[mn] >= OSC_HYST:
                if mn < mx:
                    pts.append(mn)
                    d, ext= 1, mx
                else:
                    pts.append(mx)
                    d, ext= -1, mn
        elif d > 0:
            if s >= S[ext]:
                ext= j
            elif S[ext] - s >= OSC_HYST:
                pts.append(ext)
                d, ext= -1, j
        else:
            if s <= S[ext]:
                ext= j
            elif s - S[ext] >= OSC_HYST:
                pts.append(ext)
                d, ext= 1, j
    osc_steps, n= 0, 0
    for a, b in zip(pts, pts[1:]):
        ia, ib= idx[a], idx[b]
        if (abs(S[b] - S[a]) >= ds and ib - ia <= tm * STEPS_PER_S
                and rows[ia]['speedX'] > vm and rows[ib]['speedX'] > vm):
            osc_steps+= ib - ia
            n+= 1
    return osc_steps / float(STEPS_PER_S), n


def shift_delays(rows):
    '''Spec 0038: action delay seen at gear shifts. The server applies the answer to the sensors
    of row k during the next step, so a gear commanded at row k shows in row k+1; with a lasting
    extra delay (answers late after a server timeout) in row k+1+d. Returns (shifts, late shifts,
    largest d). Shifts not seen within SHIFT_LOOK rows (spins) are skipped.'''
    n= late= dmax= 0
    for k in range(1, len(rows) - SHIFT_LOOK):
        gc, gp, g= rows[k].get('gear_cmd'), rows[k - 1].get('gear_cmd'), rows[k].get('gear')
        if gc is None or gp is None or g is None or gc == gp or gc == g:
            continue
        for j in range(k + 1, k + 1 + SHIFT_LOOK):
            if rows[j].get('gear') == gc:
                d= j - k - 1
                n+= 1
                if d > 0:
                    late+= 1
                    dmax= max(dmax, d)
                break
    return n, late, dmax


def offset_stats(rows):
    '''Spec 0046: (excursions, seconds) at the track edge with a shifted line and seconds with a
    shifted line while the nearest car ahead is far (QEDGE_*, Q_MIN_M, QFAR_M). 0 without the columns.'''
    n= edge= far= 0
    last= None
    for r in rows:
        q= r.get('opp_q')
        if q is None or abs(q) <= Q_MIN_M:
            continue
        if abs(r['trackPos']) > QEDGE_TRACKPOS:
            edge+= 1
            if last is None or r['distRaced'] - last > QEDGE_MERGE_M:
                n+= 1
            last= r['distRaced']
        front= r.get('opp_front')
        if front is not None and QFAR_M < front < OPP_NONE_M:
            far+= 1
    return n, edge / float(STEPS_PER_S), far / float(STEPS_PER_S)


def attempts(rows):
    '''Spec 0047: overtaking attempts of a run as dicts: i0 / i1 = first / last row with a target offset,
    passed / held = number of cars gained (ATT_*). Also used by tools/overtakes.py.'''
    n= len(rows)
    merge, after, hold= (int(round(x * STEPS_PER_S)) for x in (ATT_MERGE_S, ATT_AFTER_S, ATT_HOLD_S))
    cum= []                     # cars passed up to each row (forward filled)
    by_count= any(r.get('at_passed') is not None for r in rows)
    v= 0.0
    for r in rows:
        x= r.get('at_passed') if by_count else (-r['racePos'] if r.get('racePos') else None)
        v= x if x is not None else v
        cum.append(v)
    out= []
    i= 0
    while i < n:
        if abs(rows[i].get('opp_qt') or 0.0) <= ATT_QT_M:
            i+= 1
            continue
        last= j= i
        while j < n and j - last <= merge:
            if abs(rows[j].get('opp_qt') or 0.0) > ATT_QT_M:
                last= j
            j+= 1
        e= min(n - 1, last + after)
        base= cum[max(0, i - 1)]
        out.append({'i0': i, 'i1': last, 'passed': cum[e] - base, 'held': cum[min(n - 1, e + hold)] - base})
        i= last + 1
    return out


def attempt_stats(rows):
    '''Spec 0047: (attempts, with a pass, with a pass that was held, steps of the failed ones).'''
    A= attempts(rows)
    return (len(A), sum(1 for a in A if a['passed'] > 0), sum(1 for a in A if a['held'] > 0),
            sum(a['i1'] - a['i0'] + 1 for a in A if a['passed'] <= 0))


def off_speed(rows):
    '''Spec 0047: (lowest speed within OFF_AFTER_S after leaving the track, mean speed lost there), km/h; None
    without an excursion faster than SLIP_MIN_SPEED.'''
    w= int(round(OFF_AFTER_S * STEPS_PER_S))
    low, drops= None, []
    end= -1
    for i in range(1, len(rows)):
        if abs(rows[i]['trackPos']) > OFFTRACK_TRACKPOS >= abs(rows[i - 1]['trackPos']) and i > end \
                and rows[i]['speedX'] > SLIP_MIN_SPEED:
            end= min(len(rows) - 1, i + w)
            m= min(r['speedX'] for r in rows[i:end + 1])
            low= m if low is None else min(low, m)
            drops.append(rows[i]['speedX'] - m)
    return low, (sum(drops) / len(drops) if drops else None)


def analyze(rows, laps, server_stopped=False, slip_deg=None):
    '''Metrics of one run from telemetry rows. `laps` = laps of the race,
    `server_stopped` = the driver saw ***shutdown*** (race ended by TORCS),
    `slip_deg` overrides SLIP_PENALTY_DEG when not None.'''
    m= {'rows': len(rows), 'sim_time_s': len(rows) / float(STEPS_PER_S)}
    lap_times= []
    prev_last= None
    prev_cur= None
    reset_row= -LAP_RESET_WINDOW - 1  # row index of the last lap counted by a curLapTime reset
    off_steps, off_events, was_off= 0, 0, False
    contacts, contact_dmg, last_contact= 0, 0.0, None   # spec 0041
    race_pos= [r['racePos'] for r in rows if r.get('racePos')]
    slip_lim= SLIP_PENALTY_DEG if slip_deg is None else slip_deg
    slip_laps= []               # sliding steps per lap (index = laps completed so far)
    for i, r in enumerate(rows):
        vy= r.get('speedY')
        if vy is not None and r['speedX'] > SLIP_MIN_SPEED and \
                abs(math.degrees(math.atan2(vy, r['speedX']))) > slip_lim:
            j= len(lap_times)
            slip_laps.extend([0] * (j + 1 - len(slip_laps)))
            slip_laps[j]+= 1
        last= r['lastLapTime']
        cur= r['curLapTime']
        # A lap is done when lastLapTime changes to a new positive value, or (spec 0021)
        # when the lap clock resets while lastLapTime > 0: two laps can take exactly the
        # same time (deterministic sim + per-lap learning), then lastLapTime does not change.
        changed= prev_last is not None and last != prev_last and last > 0
        reset= prev_cur is not None and prev_cur - cur > LAP_RESET_DROP_S and last > 0
        if changed and i - reset_row <= LAP_RESET_WINDOW:
            lap_times[-1]= last          # lastLapTime arrived just after the reset: same lap.
            reset_row= -LAP_RESET_WINDOW - 1
        elif changed:
            lap_times.append(last)
        elif reset:
            lap_times.append(last)
            reset_row= i
        prev_last= last
        prev_cur= cur
        off= abs(r['trackPos']) > OFFTRACK_TRACKPOS
        if off:
            off_steps+= 1
            if not was_off:
                off_events+= 1
        was_off= off
        om= r.get('opp_min')
        if i > 0 and om is not None and om < CONTACT_OPP_M and r['damage'] > rows[i - 1]['damage']:
            contact_dmg+= r['damage'] - rows[i - 1]['damage']
            if last_contact is None or r['distRaced'] - last_contact > CONTACT_MERGE_M:
                contacts+= 1
            last_contact= r['distRaced']
    L, how= estimate_track_length(rows)
    dfs0= rows[0]['distFromStart']
    # Distance from the grid to the finish: run up to the line, then `laps` full laps.
    behind= L - dfs0 if 0.0 <= L - dfs0 < 0.5 * L else 0.0
    need= behind + laps * L
    dist= rows[-1]['distRaced']
    progress= min(1.0, max(0.0, dist / need)) if need > 0 else 0.0
    estimated_last= False
    if (len(lap_times) == laps - 1 and server_stopped and progress >= FINISH_PROGRESS_MIN):
        # TORCS may end the race (and the SCR stream) in the same step the car crosses
        # the line, so the final lastLapTime is never logged: use the running lap clock.
        lap_times.append(rows[-1]['curLapTime'] + 1.0 / STEPS_PER_S)
        estimated_last= True
    slip_laps.extend([0] * (len(lap_times) - len(slip_laps)))
    osc_s, osc_n= steer_weaving(rows)
    shifts, shifts_late, shift_delay= shift_delays(rows)
    qedge_n, qedge_s, qfar_s= offset_stats(rows)
    att_n, att_pass, att_held, att_fail= attempt_stats(rows)
    off_vmin, off_drop= off_speed(rows)
    m.update({
        'att_n': att_n,             # spec 0047: overtaking attempts, with a pass, held, time of the failed ones
        'att_pass': att_pass,
        'att_held': att_held,
        'att_fail_s': att_fail / float(STEPS_PER_S),
        'off_vmin': off_vmin,       # lowest speed after leaving the track, mean speed lost (None: never off)
        'off_drop': off_drop,
        'qedge_n': qedge_n,         # spec 0046: edge excursions with a shifted line, their time,
        'qedge_s': qedge_s,
        'qfar_s': qfar_s,           # time with a shifted line and the car ahead still far
        'osc_s': osc_s,
        'osc_n': osc_n,
        'shifts': shifts,
        'shifts_late': shifts_late,
        'shift_delay_max': shift_delay,
        'laps_done': min(len(lap_times), laps),
        'lap_times': lap_times[:laps],
        'lap_time_total': sum(lap_times[:laps]),
        'last_lap_estimated': estimated_last,
        'damage': rows[-1]['damage'],
        'offtrack_steps': off_steps,
        'offtrack_s': off_steps / float(STEPS_PER_S),
        'offtrack_events': off_events,
        'slip_s': sum(slip_laps) / float(STEPS_PER_S),
        'slip_s_laps': [s / float(STEPS_PER_S) for s in slip_laps],
        'slip_deg': slip_lim,
        'dist_raced': dist,
        'max_speed': max(r['speedX'] for r in rows),
        'track_length_est': L,
        'track_length_method': how,
        'dist_needed': need,
        'progress': 1.0 if len(lap_times) >= laps else progress,
        'contacts': contacts,           # spec 0041: races with opponents (0 when solo)
        'contact_damage': contact_dmg,
        'race_pos_start': int(race_pos[0]) if race_pos else None,
        'race_pos': int(race_pos[-1]) if race_pos else None,
    })
    return m


def score_run(m, laps, time_limit_s, failure=None, k_damage=None, k_offtrack=None, k_slip=None,
              k_osc=None):
    '''Return (score, status). `m` = analyze() result or None (no data),
    `time_limit_s` = sim time limit of the run (s), `failure` = infra status
    ('timeout', 'driver_error', 'no_connect', 'sim_error', 'sim_crash') or None.
    `k_damage`/`k_offtrack`/`k_slip`/`k_osc` override K_DAMAGE/K_OFFTRACK/K_SLIP/K_OSC when not None.'''
    if failure is not None and not (failure == 'sim_crash' and m is not None):
        return FAIL_SCORE, failure  # sim_crash with data is graded below
    if m is None:
        return FAIL_SCORE, 'no_data'
    kd= K_DAMAGE if k_damage is None else k_damage
    ko= K_OFFTRACK if k_offtrack is None else k_offtrack
    ks= K_SLIP if k_slip is None else k_slip
    penalty= kd * m['damage'] + ko * m['offtrack_s']
    if ks > 0:
        penalty+= ks * m.get('slip_s', 0.0)  # spec 0024; k_slip 0 leaves the score bit-identical
    ko_= K_OSC if k_osc is None else k_osc
    if ko_ > 0:
        penalty+= ko_ * m.get('osc_s', 0.0)  # spec 0038; k_osc 0 leaves the score bit-identical
    base= time_limit_s + UNFINISHED_PENALTY * (1.0 - m['progress']) * time_limit_s
    if failure == 'sim_crash':
        return base + SIM_CRASH_PENALTY * time_limit_s + penalty, 'sim_crash'
    if m['laps_done'] >= laps:
        return m['lap_time_total'] + penalty, 'finished'
    return base + penalty, 'unfinished'


def evaluate_csv(path, laps, time_limit_s, server_stopped=False, failure=None,
                 k_damage=None, k_offtrack=None, k_slip=None, slip_deg=None, k_osc=None):
    '''Read + analyze + score one CSV. Returns a metrics dict with
    'score' and 'status'.'''
    rows= read_telemetry(path)
    m= (analyze(rows, laps, server_stopped, slip_deg)
        if rows is not None and len(rows) >= MIN_ROWS else None)
    score, status= score_run(m, laps, time_limit_s, failure, k_damage, k_offtrack, k_slip, k_osc)
    out= dict(m) if m else {}
    out.update({'score': score, 'status': status, 'time_limit_s': time_limit_s})
    return out


# ---------------------------------------------------------------- race config

def make_race_xml(template_text, category, name, laps, driver_idx):
    '''Return race xml text: track name/category in section Tracks/1, laps,
    scr_server driver idx. Plain text substitution (keeps DOCTYPE as is).'''
    m= re.search(r'<section name="Tracks">.*?</section>', template_text, re.S)
    if not m:
        raise ValueError('race template has no Tracks section')
    block= m.group(0)
    block, n1= re.subn(r'(<attstr name="name" val=")[^"]*(")', r'\g<1>%s\g<2>' % name, block, count=1)
    block, n2= re.subn(r'(<attstr name="category" val=")[^"]*(")', r'\g<1>%s\g<2>' % category, block, count=1)
    if n1 != 1 or n2 != 1:
        raise ValueError('race template: track name/category not found')
    text= template_text[:m.start()] + block + template_text[m.end():]
    text, n3= re.subn(r'(<attnum name="laps" val=")[^"]*(")', r'\g<1>%d\g<2>' % laps, text)
    if n3 < 1:
        raise ValueError('race template: laps not found')
    text= re.sub(r'(<attnum name="(?:focused )?idx" val=")[^"]*(")', r'\g<1>%d\g<2>' % driver_idx, text)
    return text


def parse_track(spec):
    '''"road/corkscrew" -> ("road", "corkscrew"); "corkscrew" -> ("road", "corkscrew").'''
    spec= spec.strip()
    if '/' in spec:
        cat, name= spec.split('/', 1)
    else:
        cat, name= 'road', spec
    if not re.match(r'^[A-Za-z0-9_.-]+$', cat) or not re.match(r'^[A-Za-z0-9_.-]+$', name):
        raise ValueError('bad track %r (expected category/name)' % spec)
    return cat, name


def template_has_bots(template_text):
    '''Spec 0044: True if the race xml lists a driver module other than scr_server (a race with bots).'''
    mods= re.findall(r'<attstr\s+name="module"\s+val="([^"]*)"', template_text)
    return any(m != 'scr_server' for m in mods)


def make_home(home, src_home, whole):
    '''Spec 0044: build a fresh TORCS home in `home` (removed first): <home>/.torcs with a copy of
    <src_home>/.torcs - everything but HOME_SKIP if `whole` (a frozen reference home), else only
    FRESH_HOME_PARTS (missing parts are skipped: the torcs script fills in the defaults).'''
    shutil.rmtree(home, ignore_errors=True)
    dst= os.path.join(home, '.torcs')
    os.makedirs(dst)
    src= os.path.join(src_home, '.torcs')
    if whole:
        parts= [p for p in sorted(os.listdir(src)) if p not in HOME_SKIP] if os.path.isdir(src) else []
    else:
        parts= FRESH_HOME_PARTS
    for p in parts:
        s= os.path.join(src, p)
        d= os.path.join(dst, p)
        if os.path.isdir(s):
            shutil.copytree(s, d, symlinks=True)
        elif os.path.isfile(s):
            os.makedirs(os.path.dirname(d), exist_ok=True)
            shutil.copy2(s, d)


def lap_limit_s(name, max_lap_time, factor):
    ref= REFERENCE_LAP_TIME.get(name)
    if factor > 0 and ref:
        return min(max_lap_time, factor * ref)
    return max_lap_time


# ---------------------------------------------------------------- processes

POSIX= os.name == 'posix'


def popen(cmd, log_path, cwd, env=None):
    kw= {'start_new_session': True} if POSIX else {}
    with open(log_path, 'w') as logf:
        return subprocess.Popen(cmd, stdout=logf, stderr=subprocess.STDOUT,
                                stdin=subprocess.DEVNULL, cwd=cwd, env=env, **kw)


def kill_group(p, sig):
    '''Send `sig` to the process group of `p` (POSIX) or kill `p` (Windows).'''
    if POSIX:
        try:
            os.killpg(p.pid, sig)
        except (ProcessLookupError, PermissionError):
            pass
    else:
        try:
            p.kill()
        except OSError:
            pass


def stop(p, first_sig):
    '''Stop `p` and its group: `first_sig` to the process, then SIGKILL to the group.'''
    if p is None:
        return
    if p.poll() is None:
        try:
            if POSIX:
                p.send_signal(first_sig)
            else:
                p.terminate()
        except OSError:
            pass
        try:
            p.wait(KILL_GRACE_S)
        except subprocess.TimeoutExpired:
            pass
    if POSIX:
        kill_group(p, signal.SIGKILL)  # leftovers (torcs-bin, shell, apptainer children)
    elif p.poll() is None:
        kill_group(p, None)
    try:
        p.wait(KILL_GRACE_S)
    except subprocess.TimeoutExpired:
        pass


def read_text(path):
    try:
        with open(path, encoding='utf-8', errors='replace') as f:
            return f.read()
    except OSError:
        return ''


def run_track(args, cat, name, template_text, workdir, port, perturb=None, suffix=''):
    '''Run one track; returns the per-track result dict. `perturb` (spec 0038) = test
    conditions for the driver (dict, passed in PERTURB_ENV) or None (normal run);
    `suffix` is added to the file names of the run.'''
    tag= '%s_%s%s' % (cat, name, suffix)
    xml_path= os.path.join(workdir, 'race_%s.xml' % tag)
    csv_path= os.path.join(workdir, '%s.csv' % tag)
    sim_log= os.path.join(workdir, '%s.sim.log' % tag)
    drv_log= os.path.join(workdir, '%s.driver.log' % tag)
    with open(xml_path, 'w', encoding='utf-8', newline='\n') as f:
        f.write(make_race_xml(template_text, cat, name, args.laps, port - BASE_PORT))
    if os.path.exists(csv_path):
        os.remove(csv_path)

    limit_s= args.laps * lap_limit_s(name, args.max_lap_time, args.time_limit_factor)
    max_steps= int(math.ceil((limit_s + START_MARGIN_S) * STEPS_PER_S))
    score_limit_s= max_steps / float(STEPS_PER_S)  # unfinished base >= any finished time

    sim_cmd= shlex.split(args.sim) + ['torcs', '-r', xml_path]
    drv_cmd= args.python_cmd + ['-u', args.driver, '--params', args.params,
                                '--log', csv_path, '-m', str(max_steps), '-p', str(port)]
    drv_env= dict(os.environ)   # spec 0038: test conditions only when asked for
    drv_env.pop(PERTURB_ENV, None)
    if perturb is not None:
        drv_env[PERTURB_ENV]= json.dumps(perturb, sort_keys=True)
    sim_env= None               # spec 0044: the simulator's own environment only with a fresh home
    home= None
    t0= time.monotonic()
    sim= drv= None
    failure= None
    connected= False
    try:
        if args.fresh_home_on:
            home= os.path.join(workdir, 'home_%s' % tag)
            try:
                make_home(home, args.home_src or os.path.expanduser('~'), bool(args.home_src))
                sim_env= dict(os.environ)
                sim_env['HOME']= home
            except OSError as why:
                with open(sim_log, 'w') as f:
                    f.write('cannot make a fresh home %s: %s\n' % (home, why))
                failure= 'sim_error'
        if failure is None:
            try:
                sim= popen(sim_cmd, sim_log, workdir, sim_env)
            except OSError as why:
                with open(sim_log, 'a') as f:
                    f.write('cannot start simulator: %s\n' % why)
                failure= 'sim_error'
        if failure is None:
            time.sleep(args.sim_start_wait)
            if sim.poll() is not None:
                failure= 'sim_error'
        if failure is None:
            drv= popen(drv_cmd, drv_log, workdir, drv_env)
            t_drv= time.monotonic()
            t_sim_exit= None
            while drv.poll() is None:
                now= time.monotonic()
                el= now - t_drv
                # Simulator gone while the driver still waits for data (spec 0016): the
                # driver would block in recvfrom until the wall timeout. A normal race end
                # also stops the simulator, so give the driver a short grace to exit itself.
                if t_sim_exit is None and sim.poll() is not None:
                    t_sim_exit= now
                if (t_sim_exit is not None and now - t_sim_exit > SIM_EXIT_GRACE_S
                        and 'Server has stopped the race' not in read_text(drv_log)):
                    # Before the connection it is a start problem (log marker still wins below).
                    failure= 'sim_crash' if connected else 'sim_error'
                    break
                if not connected:
                    connected= 'Client connected' in read_text(drv_log)
                    if not connected and el > args.connect_timeout:
                        failure= 'no_connect'
                        break
                if el > args.wall_timeout:
                    failure= 'timeout'
                    break
                time.sleep(POLL_S)
            if failure is None and drv.returncode != 0:
                failure= 'driver_error'
    finally:
        # SIGINT lets the driver run its `finally` and flush the CSV.
        stop(drv, signal.SIGINT)
        stop(sim, signal.SIGTERM)
        if home is not None:    # spec 0044: the fresh home goes with the run (--keep-logs: without results)
            shutil.rmtree(os.path.join(home, '.torcs', 'results') if args.keep_logs else home,
                          ignore_errors=True)
    wall= time.monotonic() - t0
    sim_exit_code= sim.returncode if sim is not None else None

    if SIM_CRASH_MARKER in read_text(sim_log):
        failure= 'sim_crash'
    server_stopped= 'Server has stopped the race' in read_text(drv_log)
    res= evaluate_csv(csv_path, args.laps, score_limit_s, server_stopped, failure,
                      args.k_damage, args.k_offtrack, args.k_slip, args.slip_deg, args.k_osc)
    res.update({'track': '%s/%s' % (cat, name), 'wall_s': wall, 'max_steps': max_steps,
                'server_stopped': server_stopped, 'sim_exit_code': sim_exit_code})
    if perturb is not None:
        res['perturb']= perturb
    if failure is not None and os.path.exists(csv_path):
        # Keep the partial metrics for diagnostics (score stays FAIL_SCORE unless sim_crash).
        rows= read_telemetry(csv_path)
        if rows and len(rows) >= MIN_ROWS:
            partial= analyze(rows, args.laps, server_stopped, args.slip_deg)
            for k, v in partial.items():
                res.setdefault(k, v)
    if args.keep_logs:
        res['files']= {'xml': xml_path, 'csv': csv_path, 'sim_log': sim_log, 'driver_log': drv_log}
        if home is not None:
            res['files']['home']= home
    else:
        for p in (xml_path, csv_path, sim_log, drv_log):
            try:
                os.remove(p)
            except OSError:
                pass
    return res


# ---------------------------------------------------------------- output

def fmt_line(r):
    pre= ('*' + r['track']) if 'perturb' in r else r['track']  # spec 0038: * = run under --perturb
    if 'laps_done' in r:
        return ('%-22s %-12s laps %d/%d time %7.2f dmg %6.0f off %6.2f s slip %6.2f s prog %.3f vmax %5.1f -> %9.2f  (wall %.1f s) osc %.2f s late shifts %d/%d qedge %d/%.2f s qfar %.2f s att %d/%d vmin off %s'
                % (pre, r['status'], r['laps_done'], r.get('laps', 0), r['lap_time_total'],
                   r['damage'], r['offtrack_s'], r.get('slip_s', 0.0), r['progress'], r['max_speed'],
                   r['score'], r.get('wall_s', 0.0), r.get('osc_s', 0.0), r.get('shifts_late', 0),
                   r.get('shifts', 0), r.get('qedge_n', 0), r.get('qedge_s', 0.0), r.get('qfar_s', 0.0),
                   r.get('att_pass', 0), r.get('att_n', 0),
                   '-' if r.get('off_vmin') is None else '%.0f' % r['off_vmin']))
    return '%-22s %-12s no data -> %9.2f  (wall %.1f s)' % (pre, r['status'], r['score'], r.get('wall_s', 0.0))


def write_json(path, data):
    folder= os.path.dirname(path)
    if folder and not os.path.isdir(folder):
        os.makedirs(folder)
    tmp= path + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        json.dump(data, f, indent=2, sort_keys=True)
        f.write('\n')
    os.replace(tmp, path)


def constants(args=None):
    '''Scoring constants; K_DAMAGE/K_OFFTRACK/K_SLIP/SLIP_PENALTY_DEG are the effective values (CLI overrides).'''
    kd= args.k_damage if args is not None and args.k_damage is not None else K_DAMAGE
    ko= args.k_offtrack if args is not None and args.k_offtrack is not None else K_OFFTRACK
    ks= args.k_slip if args is not None and args.k_slip is not None else K_SLIP
    sd= args.slip_deg if args is not None and args.slip_deg is not None else SLIP_PENALTY_DEG
    kosc= args.k_osc if args is not None and args.k_osc is not None else K_OSC
    return {'K_DAMAGE': kd, 'K_OFFTRACK': ko, 'K_SLIP': ks, 'SLIP_PENALTY_DEG': sd,
            'K_OSC': kosc, 'OSC_DSTEER': OSC_DSTEER, 'OSC_T': OSC_T, 'OSC_HYST': OSC_HYST,
            'OSC_MIN_SPEED': OSC_MIN_SPEED,
            'SLIP_MIN_SPEED': SLIP_MIN_SPEED, 'UNFINISHED_PENALTY': UNFINISHED_PENALTY,
            'FAIL_SCORE': FAIL_SCORE, 'SIM_CRASH_PENALTY': SIM_CRASH_PENALTY,
            'SIM_EXIT_GRACE_S': SIM_EXIT_GRACE_S, 'OFFTRACK_TRACKPOS': OFFTRACK_TRACKPOS,
            'FINISH_PROGRESS_MIN': FINISH_PROGRESS_MIN, 'START_MARGIN_S': START_MARGIN_S}


def load_effective_params(path):
    '''Validate the params file with the driver's own loader; returns the
    effective dict. Raises ValueError on a bad file.'''
    sys.path.insert(0, HERE)
    try:
        import snakeoil3_gym
    finally:
        sys.path.pop(0)
    return snakeoil3_gym.load_params(path)


def check_perturb(spec):
    '''Spec 0038: validate a --perturb object with the driver's own parser (ValueError if bad).'''
    sys.path.insert(0, HERE)
    try:
        import snakeoil3_gym
    finally:
        sys.path.pop(0)
    snakeoil3_gym.Perturb(spec)


# ---------------------------------------------------------------- main

def build_parser():
    ap= argparse.ArgumentParser(
        description='Evaluate one driver parameter set on several tracks; prints FITNESS <value> (lower = better).')
    ap.add_argument('--params', help='driver params JSON (required unless --score-csv)')
    ap.add_argument('--tracks', default=','.join(DEFAULT_TRACKS),
                    help='comma-separated category/name list [%(default)s]')
    ap.add_argument('--laps', type=int, default=1, help='laps per track [%(default)s]')
    ap.add_argument('--sim', default='',
                    help='prefix command for the simulator; runs "<sim> torcs -r <xml>" (shlex split) [torcs on PATH]')
    ap.add_argument('--python', default=None,
                    help='command to run the driver (shlex split) [this interpreter]')
    ap.add_argument('--driver', default=os.path.join(HERE, 'snakeoil3_gym.py'), help='driver script [%(default)s]')
    ap.add_argument('--race-template', default=os.path.join(HERE, 'quickrace.xml'),
                    help='race xml template [%(default)s]')
    ap.add_argument('--workdir', default=None, help='work directory [./fitness_runs/<timestamp>_<pid>]')
    ap.add_argument('--out', default=None, help='result JSON [<workdir>/result.json]')
    ap.add_argument('--port', type=int, default=BASE_PORT,
                    help='scr_server UDP port %d..%d (sets driver idx in the race xml) [%%(default)s]'
                    % (BASE_PORT, BASE_PORT + MAX_SCR_IDX))
    ap.add_argument('--max-lap-time', type=float, default=DEFAULT_MAX_LAP_TIME,
                    help='sim time limit per lap, s [%(default)s]')
    ap.add_argument('--time-limit-factor', type=float, default=DEFAULT_TIME_LIMIT_FACTOR,
                    help='per-lap limit = min(max-lap-time, factor*reference lap) for known tracks; 0 = off [%(default)s]')
    ap.add_argument('--sim-start-wait', type=float, default=DEFAULT_SIM_START_WAIT,
                    help='s between starting torcs and the driver [%(default)s]')
    ap.add_argument('--connect-timeout', type=float, default=DEFAULT_CONNECT_TIMEOUT,
                    help='s wall for the driver to connect [%(default)s]')
    ap.add_argument('--wall-timeout', type=float, default=DEFAULT_WALL_TIMEOUT,
                    help='s wall per track for the driver [%(default)s]')
    ap.add_argument('--k-damage', type=float, default=None,
                    help='score s per damage point [%s]' % K_DAMAGE)
    ap.add_argument('--k-offtrack', type=float, default=None,
                    help='score s per second off track [%s]' % K_OFFTRACK)
    ap.add_argument('--k-slip', type=float, default=None,
                    help='score s per second sliding (|slip angle| > --slip-deg above %g km/h) [%s]'
                    % (SLIP_MIN_SPEED, K_SLIP))
    ap.add_argument('--slip-deg', type=float, default=None,
                    help='body slip angle |atan2(speedY, speedX)|, deg, counted as sliding [%s]' % SLIP_PENALTY_DEG)
    ap.add_argument('--k-osc', type=float, default=None,
                    help='score s per second of steering weave (swings >= --osc-dsteer within %g s above '
                    '--osc-speed) [%s]' % (OSC_T, K_OSC))
    ap.add_argument('--osc-dsteer', type=float, default=None,
                    help='smallest steer swing counted as weave [%s]' % OSC_DSTEER)
    ap.add_argument('--osc-speed', type=float, default=None,
                    help='km/h, weave is counted above this speedX [%s]' % OSC_MIN_SPEED)
    ap.add_argument('--perturb', action='append', metavar='JSON',
                    help='robustness run (repeatable): every track (or --perturb-tracks) is run again with '
                    'these driver test conditions, e.g. \'{"delay":1}\' (keys: snakeoil3_gym.PERTURB_KEYS); '
                    'the seed is made per track from "seed" and the track name')
    ap.add_argument('--perturb-tracks', default=None,
                    help='comma-separated subset of --tracks for the --perturb runs [all]')
    ap.add_argument('--robust-agg', choices=('mean', 'max'), default='mean',
                    help='per-track score from the normal and the --perturb runs [%(default)s]')
    ap.add_argument('--no-nominal', action='store_true',
                    help='with --perturb: skip the normal run of the --perturb tracks (score = --perturb runs)')
    ap.add_argument('--fresh-home', choices=('auto', 'on', 'off'), default='auto',
                    help='spec 0044: run TORCS of every race with its own fresh HOME (<workdir>/home_<track>), so '
                    'bots that learn between races (bt, damned: .torcs/drivers/*/*/race/*.karma) start the same '
                    'every time; auto = on if --race-template has a driver other than scr_server [%(default)s]')
    ap.add_argument('--home-src', default=None,
                    help='spec 0044: with a fresh home, copy all of <DIR>/.torcs but results (a frozen reference '
                    'home, e.g. with trained bots) [only .torcs/config and .torcs/drivers/human of $HOME]')
    ap.add_argument('--keep-logs', action='store_true', help='keep race xml, CSV and logs in workdir')
    ap.add_argument('--score-csv', action='append', metavar='CSV',
                    help='offline: score an existing telemetry CSV (repeatable), no simulator')
    return ap


def main(argv=None):
    ap= build_parser()
    args= ap.parse_args(argv)
    if args.laps < 1:
        ap.error('--laps must be >= 1')
    if args.max_lap_time <= 0:
        ap.error('--max-lap-time must be > 0')
    for opt, val in (('--k-damage', args.k_damage), ('--k-offtrack', args.k_offtrack),
                     ('--k-slip', args.k_slip), ('--k-osc', args.k_osc),
                     ('--osc-dsteer', args.osc_dsteer), ('--osc-speed', args.osc_speed)):
        if val is not None and not (math.isfinite(val) and val >= 0):
            ap.error('%s must be a finite number >= 0' % opt)
    if args.slip_deg is not None and not (0 < args.slip_deg < 90):
        ap.error('--slip-deg must be in (0, 90)')
    global OSC_DSTEER, OSC_MIN_SPEED  # spec 0038: CLI overrides of the weave metric
    if args.osc_dsteer is not None:
        OSC_DSTEER= args.osc_dsteer
    if args.osc_speed is not None:
        OSC_MIN_SPEED= args.osc_speed

    if args.score_csv:
        limit_s= args.laps * args.max_lap_time + START_MARGIN_S
        results= []
        for p in args.score_csv:
            r= evaluate_csv(p, args.laps, limit_s, k_damage=args.k_damage, k_offtrack=args.k_offtrack,
                            k_slip=args.k_slip, slip_deg=args.slip_deg, k_osc=args.k_osc)
            r.update({'track': os.path.basename(p), 'laps': args.laps})
            results.append(r)
            print(fmt_line(r))
        total= sum(r['score'] for r in results)
        print('FITNESS %.6f' % total)
        if args.out:
            write_json(os.path.abspath(args.out), {'mode': 'score-csv', 'laps': args.laps,
                       'constants': constants(args), 'tracks': results, 'fitness': total})
        return 0

    if not args.params:
        ap.error('--params is required')
    if not (BASE_PORT <= args.port <= BASE_PORT + MAX_SCR_IDX):
        ap.error('--port must be in %d..%d' % (BASE_PORT, BASE_PORT + MAX_SCR_IDX))
    try:
        tracks= [parse_track(t) for t in args.tracks.split(',') if t.strip()]
    except ValueError as why:
        ap.error(str(why))
    if not tracks:
        ap.error('--tracks is empty')
    args.params= os.path.abspath(args.params)
    args.driver= os.path.abspath(args.driver)
    try:
        effective= load_effective_params(args.params)
    except ValueError as why:
        ap.error(str(why))
    perturbs= []                # spec 0038
    for text in args.perturb or ():
        try:
            spec= json.loads(text)
            check_perturb(spec)
        except ValueError as why:
            ap.error('--perturb %s: %s' % (text, why))
        perturbs.append(spec)
    ptracks= None
    if args.perturb_tracks:
        try:
            ptracks= set(parse_track(t) for t in args.perturb_tracks.split(',') if t.strip())
        except ValueError as why:
            ap.error(str(why))
        if not ptracks <= set(tracks):
            ap.error('--perturb-tracks must be a subset of --tracks')
    if (args.perturb_tracks or args.no_nominal) and not perturbs:
        ap.error('--perturb-tracks / --no-nominal need --perturb')
    try:
        with open(args.race_template, encoding='utf-8') as f:
            template_text= f.read()
        make_race_xml(template_text, 'road', 'x', args.laps, 0)
    except (OSError, ValueError) as why:
        ap.error('race template %s: %s' % (args.race_template, why))
    # Spec 0044: fresh TORCS home per race (auto: races with bots only; solo runs as before).
    args.fresh_home_on= (args.fresh_home == 'on'
                         or (args.fresh_home == 'auto' and template_has_bots(template_text)))
    if args.home_src:
        args.home_src= os.path.abspath(args.home_src)
        if not os.path.isdir(os.path.join(args.home_src, '.torcs')):
            ap.error('--home-src %s has no .torcs directory' % args.home_src)
    if args.fresh_home_on and args.sim:
        print('warning: --fresh-home with --sim %r: the prefix must keep HOME of the simulator '
              '(apptainer --home overrides it)' % args.sim)
    if not os.path.isfile(args.driver):
        ap.error('driver not found: %s' % args.driver)
    args.python_cmd= shlex.split(args.python) if args.python else [sys.executable]
    workdir= os.path.abspath(args.workdir or os.path.join(
        'fitness_runs', '%s_%d' % (time.strftime('%Y%m%d-%H%M%S'), os.getpid())))
    os.makedirs(workdir, exist_ok=True)
    out= os.path.abspath(args.out or os.path.join(workdir, 'result.json'))
    if args.sim and shutil.which(shlex.split(args.sim)[0]) is None:
        print('warning: %s not found on PATH' % shlex.split(args.sim)[0])

    # SLURM sends SIGTERM on time limit: turn it into an exception so the
    # `finally` blocks kill torcs/driver (they run in their own sessions).
    if POSIX:
        def on_term(signum, frame):
            raise SystemExit(143)
        signal.signal(signal.SIGTERM, on_term)

    t0= time.time()
    results= []
    perturbed= []               # spec 0038: --perturb runs
    track_scores= []            # per-track score (normal run, or aggregated with the --perturb runs)
    for cat, name in tracks:
        scores= []
        robust= bool(perturbs) and (ptracks is None or (cat, name) in ptracks)
        if not (robust and args.no_nominal):
            r= run_track(args, cat, name, template_text, workdir, args.port)
            r['laps']= args.laps
            results.append(r)
            scores.append(r['score'])
            print(fmt_line(r))
            sys.stdout.flush()
        if robust:
            for j, spec in enumerate(perturbs):
                pj= dict(spec)
                # Fixed seed per (spec, track): deterministic, but every track sees other noise.
                pj['seed']= (int(spec.get('seed', 0))*100003
                             + zlib.crc32(('%s/%s' % (cat, name)).encode('utf-8')) % 100003)
                r= run_track(args, cat, name, template_text, workdir, args.port, pj, '_p%d' % j)
                r['laps']= args.laps
                perturbed.append(r)
                scores.append(r['score'])
                print(fmt_line(r))
                sys.stdout.flush()
        if len(scores) == 1:
            track_scores.append(scores[0])
        elif args.robust_agg == 'max':
            track_scores.append(max(scores))
        else:
            track_scores.append(sum(scores) / len(scores))
    total= sum(track_scores)
    data= {
        'params_file': args.params,
        'params': effective,
        'tracks_arg': ['%s/%s' % t for t in tracks],
        'laps': args.laps,
        'port': args.port,
        'sim': args.sim,
        'max_lap_time': args.max_lap_time,
        'time_limit_factor': args.time_limit_factor,
        'constants': constants(args),
        'fresh_home': args.fresh_home_on,   # spec 0044
        'home_src': args.home_src,
        'tracks': results,
        'fitness': total,
        'started': time.strftime('%Y-%m-%dT%H:%M:%S', time.localtime(t0)),
        'wall_s': time.time() - t0,
        'workdir': workdir,
    }
    if perturbs:
        data.update({'perturb': perturbs, 'perturb_tracks': args.perturb_tracks, 'robust_agg': args.robust_agg,
                     'no_nominal': args.no_nominal, 'perturbed': perturbed,
                     'track_scores': dict(zip(['%s/%s' % t for t in tracks], track_scores))})
    write_json(out, data)
    if not args.keep_logs:
        try:
            os.rmdir(workdir)  # only succeeds if empty (result.json written elsewhere)
        except OSError:
            pass
    print('result: %s' % out)
    print('FITNESS %.6f' % total)
    return 0


if __name__ == '__main__':
    sys.exit(main())
