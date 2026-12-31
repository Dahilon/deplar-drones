#!/usr/bin/env python3
"""Fly the whole test list in the ArduPilot simulator, a few at a time, and write sim/results/sitl.json for the documentation.

    AP_DIR=~/ardupilot-4.7.3 python3 sim/run_matrix.py [--jobs 3] [--first 1] [--only name,name]

SIMULATOR ONLY: every number is modelled (sim/physics.py + ArduPlane SITL), nothing is flown.
"""
import argparse, json, os, subprocess, sys, time
from concurrent.futures import ThreadPoolExecutor
HERE = os.path.dirname(os.path.abspath(__file__))

# name, pack and wind, fly.py arguments. Both packs, sea level and 3,500 m on a +20 C day.
SL, HOT = '--alt 0', '--alt 3500 --dT 20'
FLIGHTS = [
    ('Hover, calm, sea level', 'Li-ion', f'hover --pack liion {SL} --secs 30'),
    ('Hover, calm, sea level', 'LiPo', f'hover --pack lipo {SL} --secs 30'),
    ('Hover, calm, 3,500 m +20 C', 'Li-ion', f'hover --pack liion {HOT} --secs 30'),
    ('Hover in wind, sea level', 'Li-ion, 6 m/s, gusts 2', f'gusts --pack liion {SL} --wind 6 --gust 2 --secs 60'),
    ('Hover in wind, sea level', 'Li-ion, 8 m/s, gusts 3', f'gusts --pack liion {SL} --wind 8 --gust 3 --secs 60'),
    ('Hover in strong wind, sea level', 'Li-ion, 10 m/s, gusts 4', f'gusts --pack liion {SL} --wind 10 --gust 4 --secs 60'),
    ('Hover in strong wind, sea level', 'LiPo, 12 m/s, gusts 4', f'gusts --pack lipo {SL} --wind 12 --gust 4 --secs 60'),
    ('Hover in wind, 3,500 m +20 C', 'Li-ion, 8 m/s, gusts 3', f'gusts --pack liion {HOT} --wind 8 --gust 3 --secs 60'),
    ('Standing on the ground in wind, then takeoff', 'Li-ion, 8 m/s, gusts 3, nobody holding it', f'hover --pack liion {SL} --wind 8 --gust 3 --secs 10'),
    ('Low hover 1 m over the ground', 'Li-ion, 8 m/s, gusts 4, held until takeoff', f'lowhover --pack liion {SL} --wind 8 --gust 4 --secs 20 --held'),
    ('Fast flight and back to hover', 'Li-ion, calm', f'back --pack liion {SL}'),
    ('Fast flight and back to hover', 'LiPo, 8 m/s, gusts 3, held until takeoff', f'back --pack lipo {SL} --wind 8 --gust 3 --held'),
    ('Fast flight and back to hover, 3,500 m +20 C', 'Li-ion, 8 m/s, gusts 3, held until takeoff', f'back --pack liion {HOT} --wind 8 --gust 3 --held'),
    ('Square with four turns', 'Li-ion, 6 m/s, gusts 2, held until takeoff', f'sticks --pack liion {SL} --wind 6 --gust 2 --held'),
    ('Level at 95 km/h', 'Li-ion, calm', f'level --pack liion {SL} --kmh 95 --secs 60'),
    ('Level at 105 km/h, over the speed limit in the settings', 'Li-ion, calm', f'level --pack liion {SL} --kmh 105 --secs 60'),
    ('Level at 104 km/h', 'LiPo, calm', f'level --pack lipo {SL} --kmh 104 --secs 60'),
    ('Level at 120 km/h, over the speed limit in the settings', 'LiPo, calm', f'level --pack lipo {SL} --kmh 120 --secs 60'),
    ('Level at 130 km/h, over the speed limit in the settings', 'LiPo, calm', f'level --pack lipo {SL} --kmh 130 --secs 60'),
    ('Stick fully forward, held at the speed limit, sea level', 'LiPo, calm', f'topspeed --pack lipo {SL}'),
    ('Stick fully forward, held at the speed limit, sea level', 'Li-ion, calm', f'topspeed --pack liion {SL}'),
    ('Stick fully forward, held at the speed limit, 2,500 m', 'LiPo, calm', 'topspeed --pack lipo --alt 2500'),
    ('Straight climb', 'LiPo, calm', f'climb --pack lipo {SL}'),
    ('Straight climb, 3,500 m +20 C', 'Li-ion, calm', f'climb --pack liion {HOT}'),
    ('Circle at 95 km/h', 'Li-ion, calm', f'circle --pack liion {SL} --kmh 95 --secs 60'),
    ('Waypoint flight, auto takeoff and landing', 'Li-ion, 5 m/s, gusts 2', f'mission --pack liion {SL} --wind 5 --gust 2'),
    ('One motor stops in hover', 'LiPo, calm', f'deadmotor --pack lipo {SL}'),
    ('One motor stops in hover', 'Li-ion, calm', f'deadmotor --pack liion {SL}'),
    ('Long flight at 95 km/h until it comes home', 'Li-ion, calm', f'endure --pack liion {SL} --kmh 95 --rad 400'),
    ('Long flight at 100 km/h until it comes home, over the speed limit in the settings', 'Li-ion, calm', f'endure --pack liion {SL} --kmh 100 --rad 400 --set AIRSPEED_MAX=29'),
    ('Long flight at 104 km/h until it comes home', 'LiPo, calm', f'endure --pack lipo {SL} --kmh 104 --rad 400'),
    ('Long flight at 110 km/h until it comes home, over the speed limit in the settings', 'LiPo, calm', f'endure --pack lipo {SL} --kmh 110 --rad 400 --set AIRSPEED_MAX=32'),
] + [(f'Landing in gusty wind, try {k}', 'Li-ion, 8 m/s, gusts 4', f'gusts --pack liion {SL} --wind 8 --gust 4 --secs 6 --seed {k}') for k in range(1, 7)]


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
    if r.get('crash') and r.get('touchdown_ms', 9) < 1: out.append('landed softly, then the wind blew it over')
    elif r.get('crash') and 'touchdown_ms' not in r and r.get('max_alt', 0) < 1: out.append('the wind blew it over before takeoff')
    elif r.get('crash'): out.append('lost control and crashed' if r.get('flight') != 'deadmotor' else 'fell to the ground')
    elif 'QLOITER' in (r.get('why') or ''): out.append('wobbled too much to go back to hover')
    elif r.get('why'): out.append(r['why'])
    if 'motor_max' in r: out.append(f"motors up to {r['motor_max']} % in hover")
    if 'off_m' in r and r.get('flight') in ('hover', 'gusts', 'lowhover', 'fault'): out.append(f"drifted {r['off_m']:.0f} m downwind" if r['off_m'] > 5 else 'held its place')
    if 'low' in r: out.append(f"moved at most {r['low']['drift_m']} m while 1 m up")
    if 'run' in r: out.append(f"{r['run']['kmh']} km/h, {r['run']['watts']} W, climbing {r['run']['up_ms'] + 0:.1f} m/s".replace('climbing -0.0', 'climbing 0.0').replace(', climbing 0.0 m/s', ''))
    if r.get('run', {}).get('wobble_deg', 0) >= 8 and r.get('flight') != 'climb': out.append(f"wobbled by {r['run']['wobble_deg']} degrees")
    if r.get('back'): out.append('back to hover from ' + ', '.join(f"{b['from_kmh']} km/h (rose {b['climb_m']} m)" for b in r['back']))
    if r.get('touchdown_ms', 9) < 1: out.append(f"landed at {r['touchdown_ms']} m/s, {r['off_m']} m from the takeoff point")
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
                           'settings in params/guardian.param. Modelled, not flown.', runs=runs), open(out, 'w'), indent=1)
    print(out, f'{n}/{len(runs)} ok')
