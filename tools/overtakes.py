#!/usr/bin/env python3
'''Overtaking attempts from telemetry logs (spec 0047): one CSV row per attempt - the situation when it
started and how it ended - and rows of the "could attack, waited" kind. Data for a later attack / wait decision.

    python tools/overtakes.py --out attempts.csv [--solo DIR_OR_CSV] [--jobs N] LOG.csv [LOG.csv ...]
    python tools/overtakes.py --table attempts.csv     # success by distance, kind of place, start reason

LOG.csv: --log files of races (globs are expanded). With the at_* columns of spec 0047 all features are there;
older logs (0041+) give what they have. Track and port come from a folder name <any>_<track>_<port>, else from
the log (mapdb_track). --solo: solo log(s) of the same track (file names <category>_<track>.csv as fitness.py
--keep-logs makes them): loss_s = our time over the next LOSS_M m minus the solo time there (fastest lap).

Row kinds: attack (an attempt, fitness.attempts()) and wait (a car within WAIT_DS_M ahead on our line, no attempt;
one row per WAIT_EVERY_S). outcome: pass (held), lost (passed, but not held), gave_up, contact (damage with a car
near), off (off the track during the attempt or within OUT_AFTER_S after it); for wait rows "pass" = a car was
gained within WAIT_EVERY_S + fitness.ATT_HOLD_S. Standard library only.
'''
import argparse
import csv
import glob
import math
import multiprocessing
import os
import sys

HERE= os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import fitness as F

LOSS_M= 400.0       # m after the start of the row in which the time to solo is measured.
OUT_AFTER_S= 2.0    # s after the attempt in which leaving the track / a contact still counts as its result.
WAIT_DS_M= 40.0     # m, a car ahead closer than this that is not attacked gives wait rows,
WAIT_EVERY_S= 3.0   # s, one per this time.
CORNER_KAPPA= 1 / 300.0     # 1/m, planned curvature above this = in a corner.

NUM= ['curLapTime', 'distFromStart', 'distRaced', 'speedX', 'trackPos', 'damage', 'accel', 'brake', 'path_v_plan',
      'path_kappa', 'racePos', 'opp_min', 'opp_front', 'opp_side', 'opp_rear', 'opp_n', 'opp_lead_ds', 'opp_lead_cl',
      'opp_vlim', 'opp_q', 'opp_qt', 'opp_tc', 'opp_rho', 'at_state', 'at_gain', 'at_tpass', 'at_treach', 'at_dbrake',
      'at_dcorner', 'at_vcorner', 'at_n', 'at_rl', 'at_rr', 'at_vo', 'at_pace', 'at_passed', 'lastLapTime']
OUT= ['kind', 'track', 'port', 'file', 'lap', 'step', 'dist_raced', 'dfs', 'state', 'place', 'ds', 'closing', 'tc', 'rho', 'pace',
      'v', 'vo', 'v_plan', 'kappa', 'd_brake', 'd_corner', 'v_corner', 'braking', 'track_pos', 'q', 'side', 'q_target',
      'lead_n', 'room_l', 'room_r', 'cars', 'opp_side', 'opp_rear', 'race_pos', 'sim_gain', 'sim_tpass', 'sim_treach',
      'held_by_limit', 'duration', 'outcome', 'passed', 'held', 'off_s', 'vmin_off', 'damage', 'loss_s']


def load(path):
    rows= []
    with open(path, newline='', encoding='utf-8') as f:
        rd= csv.reader(f)
        head= next(rd, [])
        ix= [(c, head.index(c)) for c in NUM if c in head]
        mt= head.index('mapdb_track') if 'mapdb_track' in head else None
        name= ''
        for r in rd:
            if len(r) != len(head):
                continue
            d= dict.fromkeys(NUM)
            for c, i in ix:
                try:
                    d[c]= float(r[i])
                except ValueError:
                    pass
            if d['distRaced'] is None or d['speedX'] is None or d['trackPos'] is None:
                continue
            if mt is not None and r[mt]:
                name= r[mt]
            rows.append(d)
    return rows, name.split('/')[-1]


def split_laps(rows):
    '''[(first row, last row)] between crossings of the start line.'''
    cut= [0] + [i for i in range(1, len(rows)) if rows[i - 1]['distFromStart'] - rows[i]['distFromStart'] > 100.0]
    return [(a, b - 1) for a, b in zip(cut, cut[1:] + [len(rows)])]


def solo_profile(path):
    '''Time (s) since the line by 10 m of distFromStart on the fastest full lap of a solo log.'''
    rows, _= load(path)
    best= None
    for a, b in split_laps(rows)[1:]:
        if b + 1 >= len(rows) or rows[b]['curLapTime'] < 10.0:
            continue            # not a complete lap
        if best is None or rows[b]['curLapTime'] < rows[best[1]]['curLapTime']:
            best= (a, b)
    if best is None:
        return None
    L= [(r['distFromStart'], r['curLapTime']) for r in rows[best[0]:best[1] + 1]]
    return {'d': [x[0] for x in L], 't': [x[1] for x in L], 'len': L[-1][0], 'lap': L[-1][1]}


def solo_time(S, d):
    n= len(S['d'])
    a, b= 0, n - 1
    while b - a > 1:
        m= (a + b) // 2
        if S['d'][m] <= d:
            a= m
        else:
            b= m
    d0, d1= S['d'][a], S['d'][b]
    return S['t'][a] + (S['t'][b] - S['t'][a])*min(1.0, max(0.0, (d - d0) / max(d1 - d0, 1e-6)))


def loss(rows, i, S):
    '''Our time over the next LOSS_M m minus solo (s) or None.'''
    if S is None:
        return None
    j= i
    n= len(rows)
    while j < n - 1 and rows[j]['distRaced'] < rows[i]['distRaced'] + LOSS_M:
        j+= 1
    if rows[j]['distRaced'] < rows[i]['distRaced'] + LOSS_M - 5.0:
        return None
    a, b= rows[i]['distFromStart'], rows[j]['distFromStart']
    ts= solo_time(S, b) - solo_time(S, a)
    if b < a:
        ts+= S['lap']
    return (j - i) / float(F.STEPS_PER_S) - ts


def place(r):
    '''Kind of place: corner (planned curve), brake (braking point within 60 m), straight.'''
    if r['path_kappa'] is not None and abs(r['path_kappa']) > CORNER_KAPPA:
        return 'corner'
    if r['at_dbrake'] is not None and r['at_dbrake'] < 60.0:
        return 'brake'
    return 'straight'


def row(kind, rows, i, i1, lap, meta, S, passed, held):
    r= rows[i]
    n= len(rows)
    e= min(n - 1, i1 + int(OUT_AFTER_S*F.STEPS_PER_S))
    W= rows[i:e + 1]
    off= [x for x in W if abs(x['trackPos']) > F.OFFTRACK_TRACKPOS]
    dmg= sum(max(0.0, b['damage'] - a['damage']) for a, b in zip(W, W[1:])
             if b['opp_min'] is not None and b['opp_min'] < F.CONTACT_OPP_M)
    out= ('contact' if dmg > 0 else 'off' if len(off)*0.02 >= 0.2 else 'pass' if held > 0 else 'lost' if passed > 0
          else 'gave_up' if kind == 'attack' else 'waited')
    vt= r['opp_vlim']
    ls= loss(rows, i, S)
    qt= r['opp_qt'] or 0.0
    return dict(meta, kind=kind, lap=lap, step=i, dist_raced=r['distRaced'], dfs=r['distFromStart'], state=r['at_state'],
                place=place(r), ds=r['opp_lead_ds'] if r['opp_lead_ds'] is not None else r['opp_front'],
                closing=r['opp_lead_cl'], tc=r['opp_tc'], rho=r['opp_rho'], pace=r['at_pace'], v=r['speedX'], vo=r['at_vo'],
                v_plan=r['path_v_plan'], kappa=r['path_kappa'], d_brake=r['at_dbrake'], d_corner=r['at_dcorner'],
                v_corner=r['at_vcorner'], braking=int((r['brake'] or 0) > 0.05), track_pos=r['trackPos'], q=r['opp_q'],
                side=(0 if abs(qt) < F.ATT_QT_M else int(math.copysign(1, qt))), q_target=qt, lead_n=r['at_n'],
                room_l=r['at_rl'], room_r=r['at_rr'], cars=r['opp_n'], opp_side=r['opp_side'], opp_rear=r['opp_rear'],
                race_pos=r['racePos'], sim_gain=r['at_gain'], sim_tpass=r['at_tpass'], sim_treach=r['at_treach'],
                held_by_limit=int(vt is not None and vt < r['speedX'] + 3.0), duration=(i1 - i)*0.02, outcome=out,
                passed=passed, held=held, off_s=len(off)*0.02, vmin_off=min(x['speedX'] for x in off) if off else None,
                damage=dmg, loss_s=ls)


def one(job):
    path, S= job
    rows, name= load(path)
    if len(rows) < F.MIN_ROWS:
        return []
    d= os.path.basename(os.path.dirname(os.path.abspath(path))).split('_')
    port= d[-1] if len(d) >= 3 and d[-1].isdigit() else ''
    meta= {'track': d[-2] if port else name, 'port': port, 'file': path}
    lap_of= []
    for k, (a, b) in enumerate(split_laps(rows)):
        lap_of.extend([k] * (b - a + 1))    # 0 = before the first crossing of the line
    A= F.attempts(rows)
    out= [row('attack', rows, a['i0'], a['i1'], lap_of[a['i0']], meta, S, a['passed'], a['held']) for a in A]
    busy= bytearray(len(rows))
    for a in A:
        for i in range(a['i0'], min(len(rows), a['i1'] + 51)):
            busy[i]= 1
    cum= [r['at_passed'] if r['at_passed'] is not None else -(r['racePos'] or 0) for r in rows]
    step= int(WAIT_EVERY_S*F.STEPS_PER_S)
    h= int(F.ATT_HOLD_S*F.STEPS_PER_S)
    i= 0
    while i < len(rows):
        r= rows[i]
        front= r['opp_lead_ds'] if r['opp_lead_ds'] is not None else None
        ahead= r['at_state'] in (0.0, -1.0) if r['at_state'] is not None else front is not None
        if busy[i] or not ahead or front is None or not 0.0 < front < WAIT_DS_M or r['speedX'] < 30.0:
            i+= 1
            continue
        e= min(len(rows) - 1, i + step)
        got= cum[e] - cum[i]
        out.append(row('wait', rows, i, e, lap_of[i], meta, S, got, cum[min(len(rows) - 1, e + h)] - cum[i]))
        i+= step
    return out


def table(path):
    with open(path, newline='', encoding='utf-8') as f:
        R= list(csv.DictReader(f))

    def num(x):
        try:
            return float(x)
        except (TypeError, ValueError):
            return None

    def show(title, key, rows):
        g= {}
        for r in rows:
            k= key(r)
            if k is not None:
                g.setdefault(k, []).append(r)
        print('\n%-24s %6s %6s %6s %8s %6s %8s %8s' % (title, 'n', 'pass', 'held', 'contact', 'off', 'loss, s', 'dur, s'))
        for k in sorted(g):
            x= g[k]
            ls= [num(r['loss_s']) for r in x if num(r['loss_s']) is not None]
            print('%-24s %6d %5.0f%% %5.0f%% %7.1f%% %5.1f%% %8s %8.1f' % (
                k, len(x), 100.0*sum(num(r['passed']) > 0 for r in x) / len(x), 100.0*sum(num(r['held']) > 0 for r in x) / len(x),
                100.0*sum(r['outcome'] == 'contact' for r in x) / len(x), 100.0*sum(num(r['off_s']) >= 0.2 for r in x) / len(x),
                '%.2f' % (sum(ls) / len(ls)) if ls else '-', sum(num(r['duration']) for r in x) / len(x)))

    def band(c, edges):
        def f(r):
            v= num(r[c])
            if v is None:
                return None
            for i, e in enumerate(edges):
                if v < e:
                    return '%d: %s < %g' % (i, c, e)
            return '%d: %s >= %g' % (len(edges), c, edges[-1])
        return f

    att= [r for r in R if r['kind'] == 'attack']
    names= {'1': '1 chance', '2': '2 slow car', '3': '3 exploration', '4': '4 rule of 0046'}
    show('kind', lambda r: r['kind'], R)
    show('attacks, start reason', lambda r: names.get('%g' % num(r['state']) if num(r['state']) is not None else '', '(none)'), att)
    for title, rows in (('all', att), ('lap 2+', [r for r in att if int(r['lap']) > 1])):
        print('\n===== attacks, %s' % title)
        show('place', lambda r: r['place'], rows)
        show('distance', band('ds', (8, 12, 20, 30, 50)), rows)
        show('simulated lead, m', band('sim_gain', (-20, -10, -5, -2, 0)), rows)
        show('place, distance', lambda r: '%-9s %s' % (r['place'], band('ds', (12, 25))(r)), rows)


def main():
    ap= argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('logs', nargs='*')
    ap.add_argument('--out')
    ap.add_argument('--solo', help='solo log (.csv) or a folder of <category>_<track>.csv')
    ap.add_argument('--jobs', type=int, default=1)
    ap.add_argument('--table', metavar='ATTEMPTS.csv')
    a= ap.parse_args()
    if a.table:
        return table(a.table)
    paths= sorted(q for p in a.logs for q in (glob.glob(p) or [p]))
    if not paths or not a.out:
        ap.error('give log files and --out, or --table')
    solo= {}

    def solo_of(p):
        if not a.solo:
            return None
        if a.solo.endswith('.csv'):
            key= a.solo
        else:
            t= os.path.basename(os.path.dirname(os.path.abspath(p))).split('_')
            q= glob.glob(os.path.join(a.solo, '*_%s.csv' % t[-2])) if len(t) >= 3 else []
            if not q:
                return None
            key= q[0]
        if key not in solo:
            solo[key]= solo_profile(key)
        return solo[key]

    jobs= [(p, solo_of(p)) for p in paths]
    n= [0, 0]
    with open(a.out, 'w', newline='', encoding='utf-8') as f:
        w= csv.DictWriter(f, OUT)
        w.writeheader()
        pool= multiprocessing.Pool(a.jobs) if a.jobs > 1 else None
        for rows in (pool.imap(one, jobs) if pool else map(one, jobs)):
            for r in rows:
                n[r['kind'] == 'wait']+= 1
                w.writerow({k: ('' if v is None else '%.4g' % v if isinstance(v, float) and k not in ('dist_raced', 'dfs')
                                else '%.1f' % v if isinstance(v, float) else v) for k, v in r.items()})
        if pool:
            pool.close()
    print('%d logs: %d attempts, %d wait rows -> %s' % (len(paths), n[0], n[1], a.out))


if __name__ == '__main__':
    main()
