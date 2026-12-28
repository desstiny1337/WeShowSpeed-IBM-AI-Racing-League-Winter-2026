#!/usr/bin/env python3
"""Prepare per-track corrections of the speed / line plan (spec 0049): maps/track_tune.json.

The plan of a recognised track (snakeoil3_gym.py, map_db 2) uses the same grip model everywhere. This tool
finds, for one track at a time, small corrections of it from many solo races in TORCS and stores them as a few
points along the lap: grip factor f (corner speed), braking factor b, change m of path_margin (m, < 0 = the line
may go closer to the edge). The driver uses them with map_tune > 0.

Search (`search`): the lap is cut into units, one per slow point of the plan (units()); a unit has 5 numbers
(f, b, margin before / at / after the apex). Every generation drives --lam candidates, each under all the CONDS
(normal; the action held for some steps; 3 % more speed asked; 3 % less tyre grip in the simulator).
What a unit does is seen in its own stretch of the lap and the next one, so every unit is ranked by the time, damage,
off-track and sliding there only and has its own small CMA-ES: the number of races does not grow with the number of units.
Score of a stretch = mean of (mean over the conditions, worst condition). After the last generation a unit whose
correction is not better than none (spec 0048) in --check races per condition, or adds damage / off-track, goes back to none.

`check` compares tune files on many conditions, `merge` puts the results of `search` into one file.

Spec 0050 (second pass, from the units of 0049 with --start): --exit adds a 6th number x (grip after the apex / before),
--below sets the entry field 'below' (the plan may then slow the car more than map_below under the reactive target),
--wide lets the line go closer to the edge; the acceptance against --ref only weakens a unit back to its start.

Linux only (network namespaces: every race has its own port 3001), inside the TORCS image:
  python3 tools/tune_tracks.py search --track corkscrew --out DIR [--gens 30 --lam 48 --workers 80 --seed 1]
  python3 tools/tune_tracks.py check --tracks corkscrew,forza --tune none,maps/track_tune.json --out DIR
  python3 tools/tune_tracks.py merge --out maps/track_tune.json DIR/corkscrew.json ...
Standard library only.
"""
import argparse
import bisect
import csv
import json
import math
import os
import random
import re
import shutil
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
CODE = os.path.dirname(HERE)
CAR_XML = '/usr/local/torcs/share/games/torcs/cars/car1-ow1/car1-ow1.xml'

KEYS = ('f', 'b', 'm_in', 'm_apex', 'm_out', 'x')   # x (spec 0050) = grip factor after the apex / before it
SIGMA = (0.07, 0.10, 0.35, 0.35, 0.35, 0.05)        # first standard deviation of a unit's numbers
LOW = [0.60, 0.50, -1.10, -1.10, -1.10, 0.70]       # path_margin 2.29 m - 1.1 = car centre 1.2 m from the edge (half width 1 m)
HIGH = [1.80, 1.60, 1.50, 1.50, 1.50, 1.50]
NONE = (1.0, 1.0, 0.0, 0.0, 0.0, 1.0)
HYST = 6.0                  # km/h, a slow point of the plan is a minimum this much below its neighbours
SPLIT = 160.0               # m, longer slow stretches (within HYST of the minimum) are cut into several units
RAMP = 15.0                 # m, f and b change over +-this around a boundary between units
K_DAMAGE, K_OFF, K_SLIP, K_EDGE = 0.1, 3.0, 1.0, 1.0   # s per damage point / s off track / s sliding / s near the edge
EDGE = 0.96                 # |trackPos| above this is near the edge
SLIP_DEG = 15.0
NEXT = 0.5                  # weight of the time in the next stretch (exit speed; the penalties there count in full)
DT = 0.02                   # s per step where the lap clock does not tell
LOST = 20.0                 # s for a stretch not reached

NOISE = {'noise_angle': 0.001, 'noise_tpos': 0.002, 'noise_speed': 0.2}
HOLD1 = {'hold_p': 0.001, 'hold_n': 8}
CONDS = {                   # name: (driver parameters, driver test conditions of spec 0038, tyre grip of the car)
    'normal': ({}, None, 1.0),
    'hold': ({}, {'hold_p': 0.002, 'hold_n': 8}, 1.0),
    'fast': ({'map_tune_k': 1.03}, HOLD1, 1.0),     # times the map_tune_k in use
    'slow': ({'map_tune_k': 0.97}, HOLD1, 1.0),
    'grip-': ({}, HOLD1, 0.97),
    'grip+': ({}, HOLD1, 1.03),
    'noise': ({}, NOISE, 1.0),
    'steer+': ({}, dict(HOLD1, steer_scale=1.05), 1.0),
    'steer-': ({}, dict(HOLD1, steer_scale=0.95), 1.0),
    'stall': ({}, {'stall_p': 0.0005}, 1.0),
    'delay': ({}, {'delay': 1}, 1.0),
}
SEARCH = ('normal', 'hold', 'fast', 'grip-')


def driver():
    sys.path.insert(0, CODE)
    import snakeoil3_gym as d
    return d


# ---------------------------------------------------------------- units of a track

def units(d, name, hyst=HYST, split=SPLIT):
    """[(s0, apex, s1)] of the track, m along the lap (s1 may run past the line): a stretch from the end of the fast
    part before a slow point of the plan (spec 0048 defaults) to that of the next one."""
    d.mapdb_load()
    P = dict(d.DEFAULT_PARAMS, map_tune=0.0)
    t = d.MAPDB[name]
    plan = d.path_run(d.mapdb_plan_job({'track': name}, t, P, {'f': {}}))
    v, N, bw, L = plan['v'], plan['n'], plan['binw'], t['len']
    i0 = max(range(N), key=lambda i: (v[i], v[(i + 1) % N] < v[i]))
    mins, up, m, top = [], False, i0, i0
    tops = [i0]
    for q in range(1, N + 1):
        i = (i0 + q) % N
        if not up:
            if v[i] < v[m]:
                m = i
            elif v[i] > v[m] + hyst:
                mins.append(m)
                up, top = True, i
        elif v[i] >= v[top]:
            top = i                 # the last bin of the fast part: braking starts here
        elif v[i] < v[top] - hyst:
            tops.append(top)
            up, m = False, i
    out = []

    def bound(k):                   # start of the stretch of minimum k: a little before the braking
        a, p = tops[k], mins[k - 1]
        return a * bw - min(20.0, 0.5 * ((a - p) % N) * bw)
    for k, m in enumerate(mins):
        lo = hi = m
        while (m - lo) * bw < 2000 and v[(lo - 1) % N] < v[m] + hyst:
            lo -= 1
        while (hi - m) * bw < 2000 and v[(hi + 1) % N] < v[m] + hyst:
            hi += 1
        s0 = bound(k)
        s1 = s0 + ((bound((k + 1) % len(mins)) - s0) % (N * bw) or N * bw)
        n = max(1, int(round((hi - lo) * bw / split)))
        e0 = s0 + ((lo * bw - s0) % L)
        cut = [s0] + [e0 + (hi - lo) * bw * j / n for j in range(1, n)] + [s1]
        for j in range(n):
            ap = s0 + ((m * bw - s0) % L) if n == 1 else e0 + (hi - lo) * bw * (j + 0.5) / n
            out.append((cut[j], ap, cut[j + 1]))
    return out, L


def full(x):
    """Unit numbers of a spec 0049 result (5) as 6."""
    return list(x) + list(NONE[len(x):])


def entry(U, L, X, opt=None):
    """Track entry of track_tune.json from the units and their numbers; opt = {'k':, 'below':} or None."""
    pts = {}
    X = [full(x) for x in X]

    def put(s, f, b, m):
        pts[round(s % L, 1)] = (f, b, m)
    n = len(U)
    for i, (s0, ap, s1) in enumerate(U):
        f, b, mi, ma, mo, x = X[i]
        fp, bp, mp = X[i - 1][0] * X[i - 1][5], X[i - 1][1], X[i - 1][4]
        r = min(RAMP, 0.2 * (ap - s0))
        rn = min(RAMP, 0.2 * (U[(i + 1) % n][1] - U[(i + 1) % n][0]), 0.2 * (s1 - ap))
        put(s0 - min(r, 0.2 * (U[i - 1][2] - U[i - 1][1])), fp, bp, 0.5 * (mp + mi))
        put(s0 + r, f, b, mi if ap - s0 < 120 else 0.5 * (mp + mi))
        put(ap - min(60.0, 0.5 * (ap - s0)), f, b, mi)
        put(ap, f, b, ma)
        r1, r2 = min(RAMP, 0.2 * (s1 - ap)), min(60.0, 0.5 * (s1 - ap))
        if x != 1.0:
            put(ap + r1, f * x, b, ma + r1 / r2 * (mo - ma))
        put(ap + r2, f * x, b, mo)
    s = sorted(pts)
    e = {'len': round(L, 3), 's': s, 'f': [round(pts[x][0], 4) for x in s], 'b': [round(pts[x][1], 4) for x in s],
         'm': [round(pts[x][2], 3) for x in s]}
    return dict(e, **(opt or {}))


def sample(U, L, e):
    """Unit numbers for other units U that come close to the entry e."""
    s, n = e['s'], len(e['s'])

    def at(k, x):
        x %= L
        i = bisect.bisect_right(s, x) - 1
        j = (i + 1) % n
        return e[k][i] + ((x - s[i]) % L) / ((s[j] - s[i]) % L or L) * (e[k][j] - e[k][i])
    out = []
    for s0, ap, s1 in U:
        a, o = ap - min(60.0, 0.5 * (ap - s0)), ap + min(60.0, 0.5 * (s1 - ap))
        out.append([at('f', ap), at('b', ap), at('m', a), at('m', ap), at('m', o), at('f', o) / at('f', ap)])
    return out


# ---------------------------------------------------------------- one race

NETNS = ("import fcntl, os, socket, struct, subprocess, sys\n"
         "s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)\n"
         "fcntl.ioctl(s, 0x8914, struct.pack('16sh', b'lo', 65))\n"       # loopback up
         "if sys.argv[1] != '-': subprocess.check_call(['mount', '--bind', sys.argv[1], sys.argv[2]])\n"
         "os.execvp(sys.argv[3], sys.argv[3:])\n")


def race(job):
    """job = (dir, track, tune file or None, condition name, seed, laps, extra parameters). Returns the result dict of
    fitness.py with 'csv' (its telemetry), or None."""
    wd, track, tune, cond, seed, laps, extra = job
    shutil.rmtree(wd, ignore_errors=True)
    os.makedirs(wd)
    par, pert, mu = CONDS[cond]
    P = dict({'map_tune': 1.0 if tune else 0.0}, **(extra or {}))
    if 'map_tune_k' in par:
        P['map_tune_k'] = par['map_tune_k'] * P.get('map_tune_k', driver().DEFAULT_PARAMS['map_tune_k'])
    with open(wd + '/params.json', 'w') as f:
        json.dump(P, f)
    with open(wd + '/drv.py', 'w') as f:
        f.write('import sys\nsys.path.insert(0, %r)\nimport snakeoil3_gym as d\n' % CODE)
        if tune:
            f.write('d.MAPTUNE_FILE = %r\n' % os.path.abspath(tune))
        f.write('d.main()\n')
    car = '-'
    if mu != 1.0:
        car = wd + '/car.xml'
        with open(CAR_XML) as f:
            text = f.read()
        text, n = re.subn(r'(<attnum name="mu" min="0.05" max=")1.8(" val=")1.6"', r'\g<1>3.0\g<2>%g"' % (1.6 * mu), text)
        if n != 4:
            raise ValueError('car1-ow1.xml: %d tyres found' % n)
        with open(car, 'w') as f:
            f.write(text)
    cmd = ['unshare', '-rnm', sys.executable, '-c', NETNS, car, CAR_XML, sys.executable, CODE + '/fitness.py',
           '--params', wd + '/params.json', '--driver', wd + '/drv.py', '--tracks', track, '--laps', str(laps),
           '--k-damage', '0.1', '--k-offtrack', '3', '--k-slip', '1', '--slip-deg', '15', '--keep-logs', '--workdir', wd,
           '--out', wd + '/result.json', '--fresh-home', 'on', '--wall-timeout', '600', '--sim-start-wait', '1.0']
    if pert:
        cmd += ['--no-nominal', '--perturb', json.dumps(dict(pert, seed=seed))]
    with open(wd + '/log.txt', 'w') as f:
        subprocess.run(cmd, stdout=f, stderr=subprocess.STDOUT, cwd=wd)
    try:
        with open(wd + '/result.json') as f:
            r = json.load(f)
        r = (r.get('perturbed') or r['tracks'])[0]
        r['csv'] = r['files']['csv']
        with open(r['files']['sim_log'], errors='replace') as f:
            r['timeouts'] = f.read().count('Timeout for client answer')
        return r
    except (OSError, ValueError, KeyError, IndexError):
        return None


def stretches(path, U, L, laps):
    """Per unit: [time s, damage, off track s, sliding s, near the edge s, stretches driven] over the race."""
    n = len(U)
    b0 = [u[0] % L for u in U]
    order = sorted(range(n), key=lambda i: b0[i])
    bs = [b0[i] for i in order]
    res = [[0.0] * 5 + [0] for _ in range(n)]
    lap, prev, pd, pc = -1, None, 0.0, 0.0
    started = False
    seen = set()
    with open(path, newline='') as f:
        rd = csv.reader(f)
        h = next(rd)
        c = [h.index(k) for k in ('distFromStart', 'damage', 'trackPos', 'speedX', 'speedY', 'curLapTime')]
        for row in rd:
            try:
                s, dmg, tp, vx, vy, clock = (float(row[k]) for k in c)
            except (ValueError, IndexError):
                continue
            dt = clock - pc if 0.0 < clock - pc < 0.1 else DT
            pc = clock
            if prev is not None and prev - s > 0.5 * L:
                lap += 1
                started = True
            prev = s
            if not started or lap >= laps:
                pd = dmg
                continue
            j = bisect.bisect_right(bs, s) - 1
            # part of the step beyond the last boundary goes to the unit before it: exact crossing times
            u = order[j]
            r = res[u]
            frac = 1.0
            if vx > 1.0:
                over = (s - bs[j]) if j >= 0 else s - bs[-1] + L
                st = vx / 3.6 * dt
                if over < st:
                    frac = over / st
                    res[order[(j if j >= 0 else n - 1) - 1]][0] += dt * (1.0 - frac)
            r[0] += dt * frac
            r[1] += max(0.0, dmg - pd)
            r[2] += dt * (abs(tp) > 1.0)
            r[3] += dt * (vx > 30.0 and abs(math.degrees(math.atan2(vy, vx))) > SLIP_DEG)
            r[4] += dt * (abs(tp) > EDGE)
            seen.add((lap, u))
            pd = dmg
    for lp, u in seen:
        res[u][5] += 1
    return res


def costs(S, laps):
    """Cost per unit: its stretch and what it did to the next one (running wide shows after the boundary)."""
    pen = [K_DAMAGE * r[1] + K_OFF * r[2] + K_SLIP * r[3] + K_EDGE * r[4] + LOST * max(0, laps - r[5]) for r in S]
    n = len(S)
    return [S[u][0] + pen[u] + (NEXT * S[(u + 1) % n][0] + pen[(u + 1) % n] if n > 1 else 0.0) for u in range(n)]


# ---------------------------------------------------------------- small CMA-ES per unit

def chol(C):
    n = len(C)
    A = [[0.0] * n for _ in range(n)]
    for i in range(n):
        for j in range(i + 1):
            x = C[i][j] - sum(A[i][k] * A[j][k] for k in range(j))
            A[i][j] = math.sqrt(max(x, 1e-12)) if i == j else x / A[j][j]
    return A


class Unit():
    """Rank-mu CMA-ES (weighted recombination, cumulative step size) of the numbers of one unit, in units of SIGMA."""
    def __init__(self, lam, x0=None):
        self.n = n = len(KEYS)
        self.m = [((x0 or NONE)[i] - NONE[i]) / SIGMA[i] for i in range(n)]
        self.C = [[float(i == j) for j in range(n)] for i in range(n)]
        self.sig = 1.0
        self.exit = False           # search the grip factor after the apex as well
        self.ps = [0.0] * n
        mu = lam // 2
        w = [math.log(mu + 0.5) - math.log(i + 1) for i in range(mu)]
        self.w = [x / sum(w) for x in w]
        self.mueff = 1.0 / sum(x * x for x in self.w)
        self.cs = (self.mueff + 2) / (n + self.mueff + 5)
        self.ds = 1 + self.cs + 2 * max(0.0, math.sqrt((self.mueff - 1) / (n + 1)) - 1)
        self.cmu = min(0.5, 2 * (self.mueff - 2 + 1 / self.mueff) / ((n + 2) ** 2 + self.mueff))
        self.chi = math.sqrt(n) * (1 - 1.0 / (4 * n) + 1.0 / (21 * n * n))

    def real(self, z):
        x = [min(HIGH[i], max(LOW[i], NONE[i] + SIGMA[i] * z[i])) for i in range(self.n)]
        if not self.exit:
            x[5] = 1.0
        return x

    def ask(self, rng):
        A = chol(self.C)
        g = [rng.gauss(0, 1) for _ in range(self.n)]
        y = [sum(A[i][k] * g[k] for k in range(i + 1)) for i in range(self.n)]
        z = [self.m[i] + self.sig * y[i] for i in range(self.n)]
        x = self.real(z)
        return [(x[i] - NONE[i]) / SIGMA[i] for i in range(self.n)]     # as evaluated (clipped)

    def tell(self, zs, costs):
        o = sorted(range(len(zs)), key=lambda i: costs[i])[:len(self.w)]
        n, old = self.n, self.m
        A = chol(self.C)
        self.m = [sum(w * zs[k][i] for w, k in zip(self.w, o)) for i in range(n)]
        dy = [(self.m[i] - old[i]) / self.sig for i in range(n)]
        q = []
        for i in range(n):          # A^-1 dy: whitened step
            q.append((dy[i] - sum(A[i][k] * q[k] for k in range(i))) / A[i][i])
        c = math.sqrt(self.cs * (2 - self.cs) * self.mueff)
        self.ps = [(1 - self.cs) * a + c * b for a, b in zip(self.ps, q)]
        Y = [[(zs[k][i] - old[i]) / self.sig for i in range(n)] for k in o]
        self.C = [[(1 - self.cmu) * self.C[i][j] + self.cmu * sum(w * y[i] * y[j] for w, y in zip(self.w, Y))
                   for j in range(n)] for i in range(n)]
        ln = math.sqrt(sum(x * x for x in self.ps))
        self.sig = min(1.3, max(0.1, self.sig * math.exp(min(0.3, self.cs / self.ds * (ln / self.chi - 1)))))


# ---------------------------------------------------------------- commands

def write(path, data):
    with open(path + '.tmp', 'w') as f:
        json.dump(data, f)
    os.replace(path + '.tmp', path)


def merge_cost(cs):
    return 0.5 * sum(cs) / len(cs) + 0.5 * max(cs)


def evaluate(pool, wd, track, U, L, cands, conds, seeds, laps, tag, opt=None):
    """cands = list of unit numbers, None (spec 0048) or a track entry (dict). Returns per candidate
    {(cond, seed): (race result, stretches or None)}; opt = extra fields of the entries."""
    jobs, idx = [], []
    for k, X in enumerate(cands):
        tf = None
        if X is not None:
            tf = '%s/%s_%d.json' % (wd, tag, k)
            write(tf, {'format': 1, 'tracks': {track: X if isinstance(X, dict) else entry(U, L, X, opt)}})
        for cn in conds:
            for sd in (seeds if CONDS[cn][1] else seeds[:1]):
                idx.append((k, cn, sd))
                jobs.append(('%s/%s_%d_%s_%d' % (wd, tag, k, cn, sd), track, tf, cn, sd, laps, {'map_tune_k': 1.0}))

    def one(j):
        r = race(j)
        s = stretches(r['csv'], U, L, laps) if r is not None and r.get('csv') and os.path.exists(r['csv']) else None
        shutil.rmtree(j[0], ignore_errors=True)
        return r, s
    out = [{} for _ in cands]
    for (k, cn, sd), rs in zip(idx, pool.map(one, jobs)):
        out[k][(cn, sd)] = rs
    for k in range(len(cands)):
        if cands[k] is not None:
            os.remove('%s/%s_%d.json' % (wd, tag, k))
    return out


def unit_costs(ev, nu, laps):
    """Cost per unit of one candidate: merge_cost() over its races."""
    rows = [costs(s, laps) if s is not None else [3 * LOST * laps] * nu for _, s in ev.values()]
    return [merge_cost([row[u] for row in rows]) for u in range(nu)]


def summary(ev):
    R = [r for r, _ in ev.values() if r is not None]
    fin = [r for r in R if r['status'] == 'finished']
    return 'fin %d/%d time %.2f..%.2f mean %.3f dmg %.1f off %.2f slip %.2f timeouts %d' % (
        len(fin), len(ev), min([r['lap_time_total'] for r in fin] or [0]), max([r['lap_time_total'] for r in fin] or [0]),
        sum(r['lap_time_total'] for r in fin) / max(1, len(fin)), sum(r['damage'] for r in R) / max(1, len(R)),
        sum(r['offtrack_s'] for r in R) / max(1, len(R)), sum(r['slip_s'] for r in R) / max(1, len(R)),
        sum(r['timeouts'] for r in R))


def search(a):
    d = driver()
    track = a.track if '/' in a.track else 'road/' + a.track
    U, L = units(d, track, a.hyst, a.split)
    nu = len(U)
    for i in (2, 3, 4):
        LOW[i] = -a.wide
    HIGH[0], opt = a.fmax, ({} if a.below is None else {'below': a.below})
    conds = tuple(a.conds.split(','))
    ref = None
    if a.ref:
        with open(a.ref) as f:
            ref = json.load(f)['tracks'][track]
    wd = os.path.abspath(a.tmp or a.out + '/tmp_' + track.replace('/', '_'))
    os.makedirs(wd, exist_ok=True)
    os.makedirs(a.out, exist_ok=True)
    res = os.path.join(a.out, track.split('/')[1] + '.json')
    rng = random.Random(a.seed)
    log = open(res[:-5] + '.log', 'a', buffering=1)

    def say(x):
        log.write(x + '\n')
        print(x, flush=True)
    x0 = [None] * nu
    if a.start:
        with open(a.start) as f:
            r = json.load(f)
        if [round(u[1]) for u in r['U']] == [round(u[1]) for u in U]:
            x0 = [full(x) for x in r['units']]
        else:
            x0 = sample(U, L, entry(r['U'], L, r['units']))
    elif a.x0:
        x0 = [full([float(v) for v in a.x0.split(',')])] * nu
    es = [Unit(a.lam, x0[u]) for u in range(nu)]
    for e in es:
        e.sig = a.sigma0 or (0.5 if a.start else 1.0)
        e.exit = a.exit
    say('%s: %d units %s' % (track, nu, ' '.join('%.0f/%.0f/%.0f' % u for u in U)))
    pool = ThreadPoolExecutor(a.workers)
    for g in range(a.gens):
        t = time.time()
        Z = [[e.ask(rng) for e in es] for _ in range(a.lam)]
        cands = [[es[u].real(z[u]) for u in range(nu)] for z in Z] + [[e.real(e.m) for e in es]]
        ev = evaluate(pool, wd, track, U, L, cands, conds, [a.seed * 1000 + g], a.laps, 'g', opt)
        C = [unit_costs(x, nu, a.laps) for x in ev]
        for u in range(nu):
            es[u].tell([z[u] for z in Z], [C[k][u] for k in range(a.lam)])
        say('gen %d %.0f s: mean of the search: cost %.3f %s | sig %s' % (g, time.time() - t, sum(C[-1]), summary(ev[-1]),
                                                                       ' '.join('%.2f' % e.sig for e in es)))
        write(res, {'track': track, 'len': L, 'U': U, 'units': [e.real(e.m) for e in es], 'gen': g, 'opt': opt})
    # Acceptance per unit: against --ref or spec 0048 (all units NONE) on fresh seeds and more conditions; again until
    # nothing changes. With --below the plan is obeyed everywhere, so a weak unit asks for less grip and earlier braking;
    # otherwise it goes back towards none.
    X = [e.real(e.m) for e in es]
    conds += tuple(c for c in SEARCH + ('slow', 'grip+', 'steer+', 'steer-') if c not in conds)
    seeds = [900000 + a.seed * 100 + i for i in range(a.check)]
    for it in range(4):
        base, new = evaluate(pool, wd, track, U, L, [ref, X], conds, seeds, a.laps, 'a', opt)
        cb, cn = unit_costs(base, nu, a.laps), unit_costs(new, nu, a.laps)

        def bad(ev, u):             # damage / off track of the unit's stretch, mean over the races
            q = [K_DAMAGE * s[u][1] + K_OFF * s[u][2] + LOST * max(0, a.laps - s[u][5]) for _, s in ev.values() if s]
            return sum(q) / max(1, len(q)) + LOST * sum(s is None for _, s in ev.values())
        say('check %d: %s %s' % (it, 'reference' if ref else 'spec 0048', summary(base)))
        say('         corrected %s' % summary(new))
        if a.below is None:
            drop = [u for u in range(nu) if tuple(X[u]) != NONE and (cn[u] > cb[u] + (0.1 if ref else 0.0)
                                                                      or bad(new, u) > bad(base, u) + 0.05)]
        else:
            drop = [u for u in range(nu) if bad(new, u) > bad(base, u) + a.tol]
        for u in range(nu):
            say('  unit %2d %5.0f m  cost %.3f -> %.3f  bad %.2f -> %.2f  %s%s' % (
                u, U[u][1] % L, cb[u], cn[u], bad(base, u), bad(new, u), ' '.join('%+.3f' % x for x in X[u]),
                '  -> weaker' if u in drop else ''))
        if not drop:
            break
        for u in drop if a.below is not None else ():
            f, b, mi, ma, mo, x = X[u]
            X[u] = [0.96 * f, 0.94 * b] + [min(m + 0.15, max(m, -0.6)) for m in (mi, ma, mo)] + [x]
        for u in drop if a.below is None else ():      # first half way back, then none
            back = x0[u] if ref and x0[u] else NONE
            X[u] = [0.5 * (x + y) for x, y in zip(X[u], back)] if it < 2 else list(back)
    write(res, {'track': track, 'len': L, 'U': U, 'units': X, 'gen': a.gens, 'done': True, 'opt': opt,
                'entry': entry(U, L, X, opt)})
    shutil.rmtree(wd, ignore_errors=True)


def check(a):
    jobs, idx = [], []
    tracks = [t if '/' in t else 'road/' + t for t in a.tracks.split(',')]
    out = os.path.abspath(a.out)
    for t in tracks:
        for k, tf in enumerate(a.tune.split(',')):
            for cn in a.conds.split(','):
                for sd in range(a.seeds if CONDS[cn][1] else 1):
                    idx.append((t, tf, cn, sd))
                    jobs.append(('%s/%s_%d_%s_%d' % (out, t.split('/')[1], k, cn, sd), t, None if tf == 'none' else tf, cn,
                                 a.seed + sd, a.laps, json.loads(a.params)))
    with ThreadPoolExecutor(a.workers) as pool:
        R = list(pool.map(race, jobs))
    with open(out + '/check.json', 'w') as f:
        json.dump([{'track': i[0], 'tune': i[1], 'cond': i[2], 'seed': i[3], 'r': r} for i, r in zip(idx, R)], f)
    print('races %d, failed %d, timeouts %d' % (len(R), sum(r is None for r in R), sum(r['timeouts'] for r in R if r)))


def merge(a):
    T = {}
    for p in a.files:
        with open(p) as f:
            r = json.load(f)
        if any(tuple(full(x)) != NONE for x in r['units']):
            T[r['track']] = entry(r['U'], r['len'], r['units'], r.get('opt'))
    with open(a.out, 'w', newline='\n') as f:
        f.write('{"format": 1,\n "_source": "tools/tune_tracks.py (spec 0049): corrections of the plan of spec 0048 per track; '
                's = m from the start line, f = grip factor, b = braking factor, m = change of path_margin (m)",\n "tracks": {\n')
        f.write(',\n'.join('  %s: %s' % (json.dumps(n), json.dumps(T[n], separators=(',', ':'))) for n in sorted(T)))
        f.write('\n }}\n')
    print('%d tracks -> %s' % (len(T), a.out))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    sp = ap.add_subparsers(dest='cmd', required=True)
    p = sp.add_parser('search')
    p.add_argument('--track', required=True)
    p.add_argument('--out', required=True, help='directory of <track>.json / .log')
    p.add_argument('--tmp', help='work directory of the races (removed at the end)')
    p.add_argument('--start', help='result of an earlier search to go on from')
    p.add_argument('--x0', help='first guess of the 5 numbers of every unit, e.g. 1.15,1,-0.5,-0.5,-0.5 [none]')
    p.add_argument('--gens', type=int, default=30)
    p.add_argument('--lam', type=int, default=48)
    p.add_argument('--laps', type=int, default=3)
    p.add_argument('--check', type=int, default=6, help='races per condition in the acceptance')
    p.add_argument('--workers', type=int, default=80)
    p.add_argument('--seed', type=int, default=1)
    p.add_argument('--ref', help='tune file to compare with in the acceptance [spec 0048 without corrections]')
    p.add_argument('--below', type=float, help="field 'below' of the entry: the plan is obeyed down to this much below "
                   'the reactive target (km/h) [map_below]')
    p.add_argument('--exit', action='store_true', help='search the grip factor after the apex as well')
    p.add_argument('--wide', type=float, default=1.1, help='most the line may go closer to the edge, m')
    p.add_argument('--fmax', type=float, default=1.8, help='largest grip factor')
    p.add_argument('--hyst', type=float, default=HYST, help='km/h, see HYST (smaller: more units)')
    p.add_argument('--split', type=float, default=SPLIT, help='m, see SPLIT (smaller: more units)')
    p.add_argument('--sigma0', type=float, help='first step size [0.5 with --start, else 1]')
    p.add_argument('--conds', default=','.join(SEARCH), help='conditions of the search')
    p.add_argument('--tol', type=float, default=0.1, help='s, damage / off track a unit may add in the acceptance (--below)')
    p = sp.add_parser('check')
    p.add_argument('--tracks', required=True)
    p.add_argument('--tune', default='none,' + os.path.join(CODE, 'maps', 'track_tune.json'))
    p.add_argument('--conds', default=','.join(CONDS))
    p.add_argument('--params', default='{}', help='JSON, extra driver parameters')
    p.add_argument('--out', required=True)
    p.add_argument('--laps', type=int, default=3)
    p.add_argument('--seeds', type=int, default=5)
    p.add_argument('--seed', type=int, default=5000)
    p.add_argument('--workers', type=int, default=80)
    p = sp.add_parser('merge')
    p.add_argument('--out', required=True)
    p.add_argument('files', nargs='+')
    a = ap.parse_args()
    {'search': search, 'check': check, 'merge': merge}[a.cmd](a)


if __name__ == '__main__':
    main()