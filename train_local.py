#!/usr/bin/env python3
'''Spec 0045: CMA-ES tuning of the driver for ONE track on a local TORCS (Windows wtorcs too).

wtorcs on Windows has no headless mode (no -r / -T), so fitness.py cannot start it.
Instead TORCS is started once by hand (Race -> Practice -> New Race, driver scr_server 1,
blue screen on UDP 3001; Practice "display mode" = "results only" makes it run faster than
real time). This script is the SCR client: it drives one candidate, then sends meta=1
(the SCR "restart race" request), reconnects to the restarted race and drives the next one.

The score is the same as fitness.py (analyze() + score_run(), same penalties), computed
from the telemetry kept in memory, so numbers are comparable with Hlib's runs of one track.

  python train_local.py --eval defaults --laps 1               # probe: restart + speed check
  python train_local.py --eval params/run20b_best.json --repeat 2 --log runs/0045-base.csv
  python train_local.py --outdir runs/local1                   # CMA-ES, Ctrl+C is safe
  python train_local.py --outdir runs/local1 --resume          # continue after a stop

Uses the driver (snakeoil3_gym.drive_example) unchanged; needs numpy + cma only for CMA-ES.
'''
import argparse
import json
import math
import os
import pickle
import socket
import sys
import time

HERE= os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import snakeoil3_gym as drv     # noqa: E402  (driver, stdlib only)
import fitness                  # noqa: E402  (scoring: analyze / score_run)
from train_cma import SearchSpace, write_json, write_pickle, log   # noqa: E402

DEFAULT_SPACE= os.path.join(HERE, 'params', 'search_space_corkscrew.json')
INIT_ANGLES= '-45 -19 -12 -7 -4 -2.5 -1.7 -1 -.5 0 .5 1 1.7 2.5 4 7 12 19 45'  # = Client
CONNECT_TIMEOUT_S= 60.0   # s wall to wait for the (re)started race before giving up.
RECV_TIMEOUT_S= 1.0       # s wall per recvfrom.
STALL_TIMEOUT_S= 15.0     # s wall without a sensor packet mid-race -> episode fails.
RESTART_PAUSE_S= 1.0      # s wall between meta=1 and the first reconnect attempt.
NO_PROGRESS_S= 10.0       # s sim: distRaced grew less than NO_PROGRESS_M -> stop (stuck).
NO_PROGRESS_M= 5.0
START_MARGIN_S= fitness.START_MARGIN_S
CHECKPOINT_VERSION= 1


# ---------------------------------------------------------------- one episode

class EpisodeClient:
    '''Minimal stand-in for snakeoil3_gym.Client (that one parses sys.argv and on
    5 failed connects runs `pkill torcs`): what drive_example() needs, plus own
    connect / receive with wall timeouts.'''

    def __init__(self, port, params, host='localhost'):
        self.host, self.port, self.params= host, port, params
        self.S= drv.ServerState()
        self.R= drv.DriverAction()
        self.so= None

    def connect(self, timeout_s):
        self.so= socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.so.settimeout(RECV_TIMEOUT_S)
        t_end= time.time() + timeout_s
        msg= ('SCR(init %s)' % INIT_ANGLES).encode()
        while time.time() < t_end:
            try:
                self.so.sendto(msg, (self.host, self.port))
                data, _= self.so.recvfrom(drv.data_size)
            except (socket.timeout, ConnectionResetError):
                continue        # Windows: ICMP port unreachable -> ConnectionResetError
            if b'***identified***' in data:
                return True
        self.close()
        return False

    def receive(self):
        '''Next sensor packet -> True; ***shutdown*** / ***restart*** -> 'end';
        nothing for STALL_TIMEOUT_S -> 'stall'.'''
        t_end= time.time() + STALL_TIMEOUT_S
        while time.time() < t_end:
            try:
                data, _= self.so.recvfrom(drv.data_size)
            except (socket.timeout, ConnectionResetError):
                continue
            text= data.decode('utf-8', 'replace')
            if '***shutdown***' in text or '***restart***' in text:
                return 'end'
            if '***identified***' in text or not text.strip():
                continue
            self.S.parse_server_str(text)
            return True
        return 'stall'

    def send(self):
        self.so.sendto(repr(self.R).encode(), (self.host, self.port))

    def close(self):
        if self.so is not None:
            self.so.close()
            self.so= None


class LapCounter:
    '''Online copy of the lap rule of fitness.analyze() (lastLapTime change or
    lap clock reset, spec 0021), to stop the episode as soon as `laps` are done.'''

    def __init__(self):
        self.n, self.prev_last, self.prev_cur, self.reset_i, self.i= 0, None, None, -99, 0

    def add(self, last, cur):
        changed= self.prev_last is not None and last != self.prev_last and last > 0
        reset= self.prev_cur is not None and self.prev_cur - cur > fitness.LAP_RESET_DROP_S and last > 0
        if changed and self.i - self.reset_i <= fitness.LAP_RESET_WINDOW:
            self.reset_i= -99
        elif changed:
            self.n+= 1
        elif reset:
            self.n+= 1
            self.reset_i= self.i
        self.prev_last, self.prev_cur= last, cur
        self.i+= 1
        return self.n


def run_episode(params, args, log_path=None):
    '''Drive one race with `params`, restart it, return the fitness metrics dict
    (+ 'wall_s', 'sim_speed', 'drive_ms_max'). Raises ConnectionError if TORCS is
    not reachable (not on the blue screen / closed).'''
    c= EpisodeClient(args.port, params)
    if not c.connect(args.connect_timeout):
        raise ConnectionError('no scr_server on UDP %d (TORCS not on the blue screen?)' % args.port)
    time_limit= args.laps * args.max_lap_time
    max_steps= int((time_limit + START_MARGIN_S) * fitness.STEPS_PER_S)
    logger= drv.TelemetryLogger(log_path) if log_path else None
    laps= LapCounter()
    rows= []
    failure, server_stopped, drive_ms_max= None, False, 0.0
    resync, resyncs= params.get('client_resync', 0) > 0.5, 0
    t0= time.time()
    try:
        for step in range(max_steps):
            got= c.receive()
            if got == 'end':
                server_stopped= True
                break
            if got == 'stall':
                failure= 'timeout'
                break
            S= c.S.d
            t1= time.perf_counter()
            drv.drive_example(c)
            drive_ms_max= max(drive_ms_max, (time.perf_counter() - t1) * 1000.0)
            R= c.R.d
            rows.append({'step': step, 'curLapTime': S['curLapTime'], 'lastLapTime': S['lastLapTime'],
                         'distFromStart': S['distFromStart'], 'distRaced': S['distRaced'],
                         'speedX': S['speedX'], 'trackPos': S['trackPos'], 'damage': S['damage'],
                         'speedY': S.get('speedY'), 'steer': R['steer'], 'gear': S.get('gear'),
                         'gear_cmd': R['gear']})
            if logger is not None:
                ds= c.__dict__.get('_drive_state', {})
                logger.log(S, R, ds.get('diag'), tuple(ds.get('mapdb_diag', ('', '', '', ''))) + (0.0,),
                           ds.get('opp_diag'), ds['contact']['diag'] if 'contact' in ds else '')
            done= laps.add(S['lastLapTime'], S['curLapTime']) >= args.laps
            back= int(NO_PROGRESS_S * fitness.STEPS_PER_S)
            stuck= (step > back + START_MARGIN_S * fitness.STEPS_PER_S
                    and rows[-1]['distRaced'] - rows[-1 - back]['distRaced'] < NO_PROGRESS_M)
            if done or stuck or step == max_steps - 1:
                R['meta']= 1    # SCR: restart the race (next candidate reconnects)
                c.send()
                break
            if resync and drv.server_waiting(c):
                resyncs+= 1     # as main() (spec 0038/0039): the server moved on, this answer is late
                continue
            c.send()
    finally:
        c.close()
        if logger is not None:
            logger.close()
    wall= time.time() - t0
    m= (fitness.analyze(rows, args.laps, server_stopped, args.slip_deg)
        if len(rows) >= fitness.MIN_ROWS else None)
    score, status= fitness.score_run(m, args.laps, time_limit, failure, args.k_damage,
                                     args.k_offtrack, args.k_slip, args.k_osc)
    out= dict(m) if m else {}
    sim_s= len(rows) / float(fitness.STEPS_PER_S)
    out.update({'score': score, 'status': status, 'wall_s': wall, 'drive_ms_max': drive_ms_max,
                'sim_speed': sim_s / wall if wall > 0 else 0.0, 'resyncs': resyncs})
    time.sleep(RESTART_PAUSE_S)
    return out


def fmt(r):
    laps= ' / '.join('%.2f' % t for t in r.get('lap_times', []))
    return ('score %.3f %s | laps %s | damage %d | off %.1f s | slip %.1f s | osc %.1f s | '
            'wall %.0f s (x%.1f real time, drive max %.1f ms, timeouts %d)' % (
                r['score'], r['status'], laps or '-', r.get('damage', 0), r.get('offtrack_s', 0.0),
                r.get('slip_s', 0.0), r.get('osc_s', 0.0), r['wall_s'], r['sim_speed'], r['drive_ms_max'], r.get('resyncs', 0)))


def load_full(path):
    '''"defaults" -> DEFAULT_PARAMS, else a params JSON over DEFAULT_PARAMS.'''
    if path in (None, '', 'defaults'):
        return dict(drv.DEFAULT_PARAMS)
    return drv.load_params(path)


# ---------------------------------------------------------------- modes

def do_eval(args):
    P= load_full(args.eval)
    scores= []
    for i in range(args.repeat):
        log_path= args.log
        if log_path and args.repeat > 1:
            root, ext= os.path.splitext(log_path)
            log_path= '%s-%d%s' % (root, i + 1, ext)
        r= run_episode(P, args, log_path)
        scores.append(r['score'])
        log('eval %d/%d %s: %s' % (i + 1, args.repeat, args.eval, fmt(r)))
    if len(scores) > 1:
        log('mean %.3f, min %.3f, max %.3f' % (sum(scores) / len(scores), min(scores), max(scores)))


def do_cma(args):
    import cma                  # only here: --eval works without numpy/cma
    os.makedirs(args.outdir, exist_ok=True)
    ckpt= os.path.join(args.outdir, 'checkpoint.pkl')
    space= SearchSpace.load(args.space, drv.DEFAULT_PARAMS)
    if args.resume:
        with open(ckpt, 'rb') as f:
            state= pickle.load(f)
        if state.get('version') != CHECKPOINT_VERSION:
            sys.exit('checkpoint version mismatch: %s' % ckpt)
        es, base, best, n_eval= state['es'], state['base'], state['best'], state['n_eval']
        space= SearchSpace(state['space'], drv.DEFAULT_PARAMS)
        log('resumed: generation %d, %d evaluations, best %.3f' % (es.countiter, n_eval, best['score']))
    else:
        if os.path.exists(ckpt):
            sys.exit('%s exists: use --resume or another --outdir' % ckpt)
        base= load_full(args.base)
        oob= space.out_of_bounds(base)
        if oob:
            log('note: base outside the box (clipped for x0): %s' % ', '.join(oob))
        x0= space.normalize(base)
        opts= {'bounds': [0.0, 1.0], 'popsize': args.popsize, 'seed': args.seed, 'verbose': -9}
        es= cma.CMAEvolutionStrategy(x0, args.sigma0, opts)
        n_eval= 0
        log('base %s: evaluating it first (reference score)' % (args.base or 'defaults'))
        r= run_episode(base, args)
        n_eval+= 1
        log('base: %s' % fmt(r))
        best= {'score': r['score'], 'params': base, 'result': r, 'tag': 'base'}
        write_json(os.path.join(args.outdir, 'base_result.json'), r)
        write_json(os.path.join(args.outdir, 'space.json'), space.as_dict())
    gen_csv= os.path.join(args.outdir, 'generations.csv')
    eval_csv= os.path.join(args.outdir, 'evals.csv')
    if not os.path.exists(eval_csv):
        with open(eval_csv, 'w', encoding='utf-8') as f:
            f.write('gen,idx,score,status,lap1,lap2,lap3,damage,offtrack_s,slip_s,wall_s\n')
    if not os.path.exists(gen_csv):
        with open(gen_csv, 'w', encoding='utf-8') as f:
            f.write('gen,evals,gen_best,gen_median,best,sigma,time\n')

    def save():
        write_pickle(ckpt, {'version': CHECKPOINT_VERSION, 'es': es, 'base': base, 'best': best,
                            'n_eval': n_eval, 'space': space.as_dict()})

    t_start= time.time()
    while not es.stop() and es.countiter < args.max_gens:
        if args.max_hours > 0 and time.time() - t_start > args.max_hours * 3600.0:
            log('--max-hours reached')
            break
        X= es.ask()
        F= []
        for i, x in enumerate(X):
            P= space.full_params(base, x)
            try:
                r= run_episode(P, args)
            except ConnectionError as why:
                save()          # generation is redone on --resume (ask() is not replayed)
                log('stopped: %s; checkpoint saved, continue with --resume' % why)
                return
            n_eval+= 1
            F.append(r['score'])
            lt= (r.get('lap_times', []) + ['', '', ''])[:3]
            with open(eval_csv, 'a', encoding='utf-8') as f:
                f.write('%d,%d,%.3f,%s,%s,%s,%s,%d,%.2f,%.2f,%.1f\n' % (
                    es.countiter + 1, i, r['score'], r['status'], *lt, r.get('damage', 0),
                    r.get('offtrack_s', 0.0), r.get('slip_s', 0.0), r['wall_s']))
            log('gen %d cand %d/%d: %s' % (es.countiter + 1, i + 1, len(X), fmt(r)))
            if r['score'] < best['score']:
                best= {'score': r['score'], 'params': P, 'result': r,
                       'tag': 'gen %d cand %d' % (es.countiter + 1, i)}
                write_json(os.path.join(args.outdir, 'best.json'), P)
                write_json(os.path.join(args.outdir, 'best_result.json'), r)
                log('  new best %.3f' % r['score'])
        es.tell(X, F)
        Fs= sorted(F)
        with open(gen_csv, 'a', encoding='utf-8') as f:
            f.write('%d,%d,%.3f,%.3f,%.3f,%.4f,%s\n' % (
                es.countiter, n_eval, Fs[0], Fs[len(Fs) // 2], best['score'], es.sigma,
                time.strftime('%Y-%m-%d %H:%M:%S')))
        save()
        log('generation %d: best of gen %.3f, median %.3f, overall best %.3f (%s), sigma %.4f' % (
            es.countiter, Fs[0], Fs[len(Fs) // 2], best['score'], best['tag'], es.sigma))
    log('done (%s): best %.3f (%s) -> %s' % (
        ', '.join(sorted(es.stop())) or 'limit', best['score'], best['tag'],
        os.path.join(args.outdir, 'best.json')))


# ---------------------------------------------------------------- CLI

def build_parser():
    ap= argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--eval', metavar='PARAMS', help='evaluate a params JSON ("defaults" = DEFAULT_PARAMS) instead of CMA-ES')
    ap.add_argument('--repeat', type=int, default=1, help='--eval: runs of the same params [%(default)s]')
    ap.add_argument('--log', help='--eval: telemetry CSV (as snakeoil3_gym --log; -N suffix with --repeat)')
    ap.add_argument('--outdir', help='CMA-ES: output folder (checkpoint, best.json, CSVs)')
    ap.add_argument('--resume', action='store_true', help='CMA-ES: continue from <outdir>/checkpoint.pkl')
    ap.add_argument('--base', help='CMA-ES: start params JSON (default DEFAULT_PARAMS)')
    ap.add_argument('--space', default=DEFAULT_SPACE, help='search space JSON [%(default)s]')
    ap.add_argument('--popsize', type=int, default=12, help='candidates per generation [%(default)s]')
    ap.add_argument('--sigma0', type=float, default=0.08, help='initial step in [0,1] units [%(default)s]')
    ap.add_argument('--seed', type=int, default=39, help='CMA-ES seed [%(default)s]')
    ap.add_argument('--max-gens', type=int, default=1000, help='CMA-ES generations [%(default)s]')
    ap.add_argument('--max-hours', type=float, default=0.0, help='stop after this many hours (0 = no limit)')
    ap.add_argument('--port', type=int, default=3001, help='scr_server UDP port [%(default)s]')
    ap.add_argument('--laps', type=int, default=3, help='laps per run (qualification: 3) [%(default)s]')
    ap.add_argument('--max-lap-time', type=float, default=120.0, help='s of sim time per lap before the run is cut [%(default)s]')
    ap.add_argument('--connect-timeout', type=float, default=CONNECT_TIMEOUT_S, help='s wall [%(default)s]')
    # Penalties: same as Hlib's evaluations (spec 0033: --k-damage 0.1 --k-offtrack 3 --k-slip 1.0 --slip-deg 15).
    ap.add_argument('--k-damage', type=float, default=0.1)
    ap.add_argument('--k-offtrack', type=float, default=3.0)
    ap.add_argument('--k-slip', type=float, default=1.0)
    ap.add_argument('--slip-deg', type=float, default=15.0)
    ap.add_argument('--k-osc', type=float, default=0.0)
    return ap


def main(argv=None):
    args= build_parser().parse_args(argv)
    if args.laps < 1 or args.repeat < 1 or args.popsize < 2:
        sys.exit('--laps, --repeat must be >= 1, --popsize >= 2')
    drv.mapdb_load()            # spec 0030: before the race, as main() does
    if args.eval:
        do_eval(args)
    elif args.outdir:
        do_cma(args)
    else:
        build_parser().print_help()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        log('interrupted (Ctrl+C); CMA-ES state is saved after every generation')
