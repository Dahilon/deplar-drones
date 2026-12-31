#!/usr/bin/env python3
"""Fly the whole test list in the ArduPilot simulator, a few at a time, and write sim/results/sitl.json for the documentation.

    AP_DIR=~/ardupilot-4.7.3 python3 sim/run_matrix.py [--jobs 3] [--first 1] [--only name,name]

SIMULATOR ONLY: every number is modelled (sim/physics.py + ArduPlane SITL), nothing is flown.
"""
import argparse, json, os, subprocess, sys, time
from concurrent.futures import ThreadPoolExecutor
HERE = os.path.dirname(os.path.abspath(__file__))

# name, what it shows, fly.py arguments
FLIGHTS = [
    ('Hover, calm, 3,500 m', 'calm', 'hover --alt 3500 --secs 30'),
    ('Hover in wind, 2,400 m', '8 m/s, gusts 3', 'gusts --alt 2400 --wind 8 --gust 3 --secs 60'),
    ('Hover in strong wind, 2,400 m', '12 m/s, gusts 4', 'gusts --alt 2400 --wind 12 --gust 4 --secs 60'),
    ('Hover past the limit, 2,400 m', '15 m/s, gusts 5', 'gusts --alt 2400 --wind 15 --gust 5 --secs 60'),
    ('Hover in wind, 3,500 m', '10 m/s, gusts 4', 'gusts --alt 3500 --wind 10 --gust 4 --secs 60'),
    ('Low hover 1 m over the ground', '8 m/s, gusts 4', 'lowhover --alt 2400 --wind 8 --gust 4 --secs 20'),
    ('Fast flight and back to hover', 'calm', 'back --alt 2400'),
    ('Fast flight and back to hover', '10 m/s, gusts 3', 'back --alt 2400 --wind 10 --gust 3'),
    ('Square with four turns', '6 m/s, gusts 2', 'sticks --alt 2400 --wind 6 --gust 2'),
    ('Level at 100 km/h', 'calm', 'level --alt 2400 --kmh 100 --secs 30'),
    ('Top speed, full power', 'calm', 'topspeed --alt 2400'),
    ('Straight climb', 'calm', 'climb --alt 2400'),
    ('Search circle at 110 km/h', 'calm', 'circle --alt 2400 --kmh 110 --secs 60'),
    ('Waypoint mission, auto takeoff and landing', '5 m/s, gusts 2', 'mission --alt 2400 --wind 5 --gust 2'),
    ('Landing lidar stuck (mud) high up', '6 m/s, gusts 3', 'fault --alt 2400 --wind 6 --gust 3 --below 10'),
    ('One motor stops in hover', 'calm', 'deadmotor --alt 2400'),
    ('Battery runs down, comes home by itself', 'calm', 'endure --alt 2400 --kmh 90 --rad 300'),
]


def one(k, name, wind, args):
    cmd = [sys.executable, os.path.join(HERE, 'fly.py')] + args.split() + ['--inst', str(k + o.first), '--quiet', '--speedup', '6']
    t = time.time(); p = subprocess.run(cmd, capture_output=True, text=True, timeout=3600)
    line = next((l for l in reversed(p.stdout.splitlines()) if l.startswith('{')), None)
    r = json.loads(line) if line else dict(ok=False, why='no result: ' + (p.stderr or p.stdout)[-300:])
    print(f'{name} [{wind}]: {"OK" if r.get("ok") else "FAIL"} {r.get("why", "")} ({time.time() - t:.0f} s)', flush=True)
    return dict(name=name, wind=wind, args=args, ok=bool(r.get('ok')), result=summary(r), raw=r)


def summary(r):
    """one plain line for the page."""
    out = []
    if r.get('crash'): out.append('crashed: ' + r['crash'].split(' ', 2)[-1])
    elif r.get('why'): out.append(r['why'])
    if 'motor_max' in r: out.append(f"motors up to {r['motor_max']} % in hover")
    if 'off_m' in r and r.get('flight') in ('hover', 'gusts', 'lowhover', 'fault'): out.append(f"drifted {r['off_m']:.0f} m downwind" if r['off_m'] > 5 else 'held its place')
    if 'low' in r: out.append(f"moved at most {r['low']['drift_m']} m while 1 m up")
    if 'run' in r: out.append(f"{r['run']['kmh']} km/h, {r['run']['watts']} W, climbing {r['run']['up_ms']} m/s")
    if r.get('back'): out.append('back to hover from ' + ', '.join(f"{b['from_kmh']} km/h (rose {b['climb_m']} m)" for b in r['back']))
    if 'touchdown_ms' in r: out.append(f"landed at {r['touchdown_ms']} m/s, {r['off_m']} m from the takeoff point")
    if 'flight_s' in r: out.append(f"{r['flight_s'] // 60} min {r['flight_s'] % 60} s in the air, {r['mah']} mAh used")
    return '; '.join(out)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('--jobs', type=int, default=3); ap.add_argument('--only', default=''); ap.add_argument('--first', type=int, default=1, help='first simulator instance number: raise it if other simulators are running'); o = ap.parse_args()
    todo = [(k, *f) for k, f in enumerate(FLIGHTS) if not o.only or any(x in f[0] for x in o.only.split(','))]
    with ThreadPoolExecutor(o.jobs) as ex: runs = list(ex.map(lambda a: one(*a), todo))
    out = os.path.join(HERE, 'results', 'sitl.json'); old = json.load(open(out)) if os.path.exists(out) and o.only else None
    if old:                                                            # keep the flights that were not run again
        keep = {(r['name'], r['wind']): r for r in old['runs']}; keep.update({(r['name'], r['wind']): r for r in runs}); runs = [keep[(f[0], f[1])] for f in FLIGHTS if (f[0], f[1]) in keep]
    n = sum(r['ok'] for r in runs)
    json.dump(dict(summary=f'{n} of {len(runs)} simulator flights ended well. ArduPlane 4.7.3 in the loop with our own physics (sim/physics.py), '
                           'settings in params/tailsitter.param. Modelled, not flown.', runs=runs), open(out, 'w'), indent=1)
    print(out, f'{n}/{len(runs)} ok')
