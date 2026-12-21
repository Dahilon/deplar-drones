#!/usr/bin/env python3
"""Fly the tail-sitter in the simulator and measure what really happened (from the physics, not from the autopilot's opinion).

Run inside the Linux machine:  python3 fly.py <flight> --pack lipo|liion [--alt 2500] [--set NAME=VALUE ...] [--wind N --gust G] [--speedup 8]
--alt = height of the field above sea level in metres. SIMULATOR ONLY: it starts its own simulator and talks only to that.
Features: two batteries, field height, climb, level-speed runs, circling endurance, low battery, dead motor.
"""
import argparse, csv, json, math, os, re, shutil, signal, subprocess, sys, time
from pymavlink import mavutil, mavwp
from propulsion import air
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE); AP = os.path.expanduser(os.environ.get('AP_DIR', '~/ardupilot-4.7.3')); M = mavutil.mavlink
MODES = dict(FBWA=5, CRUISE=7, AUTO=10, RTL=11, LOITER=12, QHOVER=18, QLOITER=19, QLAND=20, QRTL=21); HOME = (-35.363262, 149.165237)


# the only settings that differ between the two batteries.
PACKSET = dict(lipo=['BATT_CAPACITY=4500', 'BATT_LOW_MAH=1350', 'BATT_CRT_MAH=675'], liion=['BATT_CAPACITY=10000', 'BATT_LOW_MAH=2500', 'BATT_CRT_MAH=1200', 'BATT_LOW_VOLT=18.0', 'BATT_CRT_VOLT=17.1', 'Q_M_BAT_VOLT_MIN=17.4'])
# fin model (params/fins.param): LiPo 6S 4500 120C up to 200 A, Li-ion 6S2P P50B up to 120 A
PACKSET_Fins = dict(lipo=['BATT_CAPACITY=4500', 'BATT_LOW_MAH=1350', 'BATT_CRT_MAH=675', 'BATT_LOW_VOLT=21.0', 'BATT_CRT_VOLT=20.4', 'Q_M_BAT_VOLT_MAX=25.2', 'Q_M_BAT_VOLT_MIN=19.8', 'Q_M_BAT_CURR_MAX=200'],
                  liion=['BATT_CAPACITY=10000', 'BATT_LOW_MAH=3000', 'BATT_CRT_MAH=1500', 'BATT_LOW_VOLT=18.0', 'BATT_CRT_VOLT=17.1', 'Q_M_BAT_VOLT_MAX=24.6', 'Q_M_BAT_VOLT_MIN=15.6', 'Q_M_BAT_CURR_MAX=120'])   # VOLT_MIN 15.6 (2.6 V a cell): at 17.4 the autopilot cut the throttle to 20 % landing on a nearly empty pack


# Guardian (params/guardian.param): LiPo 6S 4500 120C held to 160 A, Li-ion 6S2P P50B up to 120 A
PACKSET_G = dict(lipo=['BATT_CAPACITY=4500', 'BATT_LOW_MAH=1350', 'BATT_CRT_MAH=675', 'BATT_LOW_VOLT=21.0', 'BATT_CRT_VOLT=20.4', 'Q_M_BAT_VOLT_MAX=25.2', 'Q_M_BAT_VOLT_MIN=19.8', 'Q_M_BAT_CURR_MAX=160'],
                 liion=['BATT_CAPACITY=10000', 'BATT_LOW_MAH=3000', 'BATT_CRT_MAH=1500', 'BATT_LOW_VOLT=18.0', 'BATT_CRT_VOLT=17.1', 'Q_M_BAT_VOLT_MAX=24.6', 'Q_M_BAT_VOLT_MIN=15.6', 'Q_M_BAT_CURR_MAX=120'])


class Stop(Exception): pass


class Sim:
    def __init__(s, o, name, inst=1):
        s.o, s.inst = o, inst; s.plane = json.load(open(o.plane)); s.dir = os.path.expanduser(f'~/guardian-runs/{name}-{inst}'); shutil.rmtree(s.dir, ignore_errors=True); os.makedirs(s.dir); s.truth = f'{s.dir}/truth.csv'; s.windf = f'{s.dir}/wind.json'; s.wind(0, 0, 0)
        shutil.copytree(f'{HERE}/scripts', f'{s.dir}/scripts'); extra = f'{s.dir}/extra.parm'; open(extra, 'w').write('\n'.join(x.replace('=', ' ') for x in o.set) + '\n')
        s.ph = subprocess.Popen([sys.executable, f'{HERE}/physics.py', '--plane', o.plane, '--log', s.truth, '--wind', s.windf, '--alt', str(o.alt), '--port', str(9002 + 10 * inst), '--seed', str(o.seed), '--pose', str(getattr(o, 'pose_port', 0))], stdout=open(f'{s.dir}/physics.txt', 'w'), stderr=subprocess.STDOUT)
        time.sleep(.4); conv = f'{s.dir}/plane.parm'; open(conv, 'w').write('\n'.join(l.split('#')[0].strip().replace(',', ' ') for l in open(f'{ROOT}/params/{o.params}') if l.split('#')[0].strip()) + '\n')
        s.ap = subprocess.Popen([f'{AP}/build/sitl/bin/arduplane', '--model', 'JSON', '--wipe', f'-I{inst}', '--speedup', str(o.speedup), '--home', f'{HOME[0]},{HOME[1]},{o.alt},0', '--defaults', f'{AP}/Tools/autotest/default_params/quadplane.parm,{conv},{HERE}/sim_only.parm,{extra}'.split(',', 1)[1]], cwd=s.dir, stdout=open(f'{s.dir}/arduplane.txt', 'w'), stderr=subprocess.STDOUT)
        s.m = None
        for _ in range(60):
            try: s.m = mavutil.mavlink_connection(f'tcp:127.0.0.1:{5760 + 10 * inst}', source_system=255, retries=1); break
            except OSError: time.sleep(.25)
        s.st = dict(roll=1500, pitch=1500, thr=1000, yaw=1500); s.t = 0; s.t_rc = s.t_hb = 0; s.alt = s.climb = s.gs = s.hdg = s.asp = s.pit = 0; s.armed = False; s.mode = None; s.texts = []; s.events = []; s.pos = (0, 0); s.seen = []; s.quiet = o.quiet; s.volt = 0
        s.wait('heartbeat', lambda _: s.mode is not None, 30, wall=True); s.m.mav.request_data_stream_send(1, 1, M.MAV_DATA_STREAM_ALL, 10, 1)
    def wind(s, n, e, g, **k): open(s.windf, 'w').write(json.dumps(dict(dict(n=n, e=e, gust=g, near=s.o.near), **k)))
    def say(s, x): 
        if not s.quiet: print(f'[{s.t:6.1f}s] alt {s.alt:5.1f} m  ground {s.gs * 3.6:4.0f} km/h  air {s.asp * 3.6:4.0f} km/h  {x}', flush=True)
    def pump(s):
        w = time.time()
        if w - s.t_hb > .5: s.m.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, 0); s.t_hb = w
        if w - s.t_rc > .03: s.m.mav.rc_channels_override_send(1, 1, s.st['roll'], s.st['pitch'], s.st['thr'], s.st['yaw'], 1000, s.st.get('sprint', 0), s.st.get('kill', 0), 0); s.t_rc = w
        if s.ap.poll() is not None or s.ph.poll() is not None: raise Stop('simulator stopped by itself, see ' + s.dir)
        g = s.m.recv_match(blocking=True, timeout=.02)
        if g is None: return
        k = g.get_type()
        if k == 'GLOBAL_POSITION_INT': s.alt, s.climb, s.gs, s.hdg, s.t = g.relative_alt / 1e3, -g.vz / 100, math.hypot(g.vx, g.vy) / 100, g.hdg / 100, g.time_boot_ms / 1e3; s.pos = (g.lat / 1e7, g.lon / 1e7)
        elif k == 'VFR_HUD': s.asp = g.airspeed
        elif k == 'ATTITUDE': s.pit = math.degrees(g.pitch)
        elif k == 'HEARTBEAT' and g.get_srcComponent() == 1: s.armed = bool(g.base_mode & 128); s.mode = g.custom_mode
        elif k == 'STATUSTEXT':
            s.texts.append(g.text); s.say('autopilot: ' + g.text)
        elif k == 'MISSION_ITEM_REACHED': s.seen.append(g.seq); s.say(f'reached item {g.seq}')
        return g
    def wait(s, what, cond, secs, wall=False):
        t0, w0 = s.t, time.time()
        while True:
            g = s.pump()
            if cond(g): return
            if (time.time() - w0 if wall else s.t - t0) > secs or time.time() - w0 > 400: raise Stop(f'timed out after {secs} s waiting for {what}')
            if s.crashed(): raise Stop('crashed')
    def crashed(s):
        if time.time() - getattr(s, 'tc', 0) < .5: return False
        s.tc = time.time(); return 'CRASH' in open(f'{s.dir}/physics.txt').read()
    def hold(s, secs): t = s.t; s.wait('time', lambda _: s.t - t >= secs, secs + 30)
    def set_mode(s, n):
        s.say('-> ' + n); s.events.append((s.t, n))
        for _ in range(6):
            s.m.mav.command_long_send(1, 1, M.MAV_CMD_DO_SET_MODE, 0, 1, MODES[n], 0, 0, 0, 0, 0)
            t = time.time()
            while time.time() - t < .6:
                s.pump()
                if s.mode == MODES[n]: return
        raise Stop('would not enter ' + n)
    def param(s, n, v): s.m.mav.param_set_send(1, 1, n.encode(), float(v), M.MAV_PARAM_TYPE_REAL32)
    def arm(s):
        t0 = time.time()
        while time.time() - t0 < 90:
            s.m.mav.command_long_send(1, 1, M.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0); t = time.time()
            while time.time() - t < .7:
                s.pump()
                if s.armed: s.start = s.pos; return s.say('ARMED')
        raise Stop('would not arm: ' + ' | '.join(s.texts[-3:]))
    def land(s): s.st['thr'] = 1500; s.set_mode('QLAND'); s.wait('landed', lambda _: not s.armed, 150)
    def upload(s, items):
        s.m.mav.mission_count_send(1, 1, len(items)); t = time.time()
        while time.time() - t < 20:
            g = s.pump()
            if g is None: continue
            if g.get_type() in ('MISSION_REQUEST', 'MISSION_REQUEST_INT'): i = g.seq; c, f, p, la, lo, al = items[i]; s.m.mav.mission_item_int_send(1, 1, i, f, c, 0, 1, *p, int(la * 1e7), int(lo * 1e7), al)
            elif g.get_type() == 'MISSION_ACK':
                if g.type != 0: raise Stop(f'mission refused {g.type}')
                return
        raise Stop('mission upload timed out')
    def close(s):
        for p in (s.ap, s.ph):
            p.terminate()
            try: p.wait(5)
            except subprocess.TimeoutExpired: p.kill()
    def data(s):
        with open(s.truth) as f: return [{k: float(v) for k, v in r.items()} for r in csv.DictReader(f) if None not in r.values() and all(r.values())]


def up(s, alt): s.st['thr'] = 1000; s.set_mode('QLOITER'); s.arm(); s.st['thr'] = 2000; s.wait(f'{alt} m', lambda _: s.alt > alt - 1.5, 60); s.st['thr'] = 1500; s.hold(4)
def go_fast(s, secs=6):
    s.st['thr'] = 1500; s.set_mode('FBWA'); n = len(s.texts); s.st['thr'] = 1750; s.wait('fast flight', lambda _: s.asp > 25 and s.pit < 30, 40); s.set_mode('CRUISE'); s.st['thr'] = s.o.stick; s.hold(secs)
def turn(s):
    h = s.hdg; s.st['roll'] = 1900; s.wait('turn', lambda _: 75 < (s.hdg - h) % 360 < 180, 60); s.st['roll'] = 1500
def to_hover(s):
    """slow down in forward flight first, then stand up."""
    s.say('slowing down'); t = s.t; s.st['thr'] = 1000
    try: s.wait('slow', lambda _: s.asp < s.o.slow, 25)
    except Stop as e:
        if 'timed out' not in str(e): raise
        s.say('did not slow further')
    s.st['thr'] = 1500; s.set_mode('QLOITER'); s.wait('standing still', lambda _: s.gs < 1.0 and abs(s.climb) < .6, 60); s.hold(5)

def hover(s): up(s, 20); s.hold(s.o.secs); s.land()
def sticks(s):
    up(s, 30); go_fast(s)
    for k in range(4): s.hold(6); turn(s); s.say(f'side {k + 1} done')
    s.hold(4); to_hover(s); s.land()
def back(s): up(s, 50); go_fast(s, 16); to_hover(s); s.land()
def phase(s, n): s.events.append((s.t, n)); s.say('## ' + n)
def topspeed(s):
    """level, height held, full power, 30 s. The battery limit stays on. This is a test: normal flying is capped below 160 km/h."""
    up(s, 60); go_fast(s, 8); s.st['thr'] = 2000; s.hold(25); phase(s, 'level'); s.hold(12); phase(s, 'end'); s.st['thr'] = 1500; s.hold(12); to_hover(s); s.land()
def level(s):
    """hold one speed (--kmh is true airspeed) for --secs and measure watts."""
    up(s, 60); k = math.sqrt(air(s.o.alt + 60)[0] / 1.225); v = s.o.kmh / 3.6 * k; go_fast(s, 4); s.param('AIRSPEED_MAX', v + 1); s.param('AIRSPEED_MIN', v - 1); s.hold(25); phase(s, 'level'); s.hold(s.o.secs); phase(s, 'end'); s.param('AIRSPEED_MIN', s.o.amin); s.param('AIRSPEED_MAX', s.o.amax); to_hover(s); s.land()
def climb(s):
    """straight up in hover, as fast as the battery limit allows. The 120 m height fence is switched off for this test only."""
    up(s, 15); s.param('FENCE_ENABLE', 0); s.param('Q_PILOT_SPD_UP', 40); s.param('Q_PILOT_ACCEL_Z', 8); s.st['thr'] = 2000; s.wait('height', lambda _: s.alt > 150, 30); phase(s, 'climb'); s.hold(5); phase(s, 'end'); s.param('Q_PILOT_SPD_UP', 5); s.st['thr'] = 1500; s.hold(4); s.o.secs = 2; s.param('Q_LAND_FINAL_ALT', 5); s.set_mode('QRTL'); s.wait('landed', lambda _: not s.armed, 500)
def circle(s):
    """the search circle: LOITER mode at --high metres."""
    up(s, 60); go_fast(s, 5); k = math.sqrt(air(s.o.alt + 60)[0] / 1.225); s.param('AIRSPEED_CRUISE', s.o.kmh / 3.6 * k); s.set_mode('LOITER'); s.hold(45); phase(s, 'level'); s.hold(s.o.secs); phase(s, 'end'); to_hover(s); s.land()
def deadmotor(s):
    """one motor stops, in hover at 20 m or (with --below 1) in fast flight at 60 m."""
    if s.o.below == 1: up(s, 60); go_fast(s, 12)
    else: up(s, 20); s.hold(3)
    phase(s, 'motor 1 stops'); s.wind(s.o.wind, 0, s.o.gust, dead=[1]); s.wait('landed', lambda _: not s.armed, 40)
def lowbatt(s):
    """nobody touches anything: the battery runs down and the autopilot must bring it home by itself. --used 0.6 starts with a part-used pack."""
    up(s, 60); go_fast(s, 5); s.set_mode('LOITER'); s.wait('home and landed', lambda _: not s.armed, 2400)
def endure(s):
    """full battery, nobody touches anything, until the autopilot itself comes home on low battery. Circle of --rad metres at --kmh true airspeed. --mix: of every minute, 18 s at that second speed."""
    up(s, 60); go_fast(s, 5); k = math.sqrt(air(s.o.alt + 60)[0] / 1.225) / 3.6; s.param('AIRSPEED_CRUISE', s.o.kmh * k); s.param('WP_LOITER_RAD', s.o.rad); s.set_mode('LOITER'); t0 = s.t; fast = False; phase(s, 'level')
    while s.armed and s.mode == 12 and s.t - t0 < 2400:
        s.pump(); f = s.o.mix and (s.t - t0) % 60 > 42
        if f != fast: fast = f; s.param('AIRSPEED_CRUISE', (s.o.mix if f else s.o.kmh) * k)
    phase(s, 'end'); s.wait('home and landed', lambda _: not s.armed, 400)
def mission(s):
    f = os.path.join(ROOT, 'sim/missions', s.o.mission); wp = mavwp.MAVWPLoader(); n = wp.load(f); it = [(w.command, w.frame, (w.param1, w.param2, w.param3, w.param4), w.x, w.y, w.z) for w in (wp.wp(i) for i in range(n))]
    s.hold(8); s.upload(it); s.st['thr'] = 1000; s.set_mode('AUTO'); s.arm(); s.st['thr'] = 1500; s.wait('mission end', lambda _: not s.armed, 420)
def gusts(s):
    up(s, 20); s.wind(s.o.wind, 0, s.o.gust); s.hold(s.o.secs); s.say('landing in the same wind'); s.land()
def lowhover(s):
    """hover with the feet about a metre up for --secs in a side wind with gusts (rev 2: do the big fins of the fin-legs get pushed over?), then land in the same wind."""
    s.st['thr'] = 1000; s.set_mode('QLOITER'); s.arm(); s.st['thr'] = 1700; s.wait('one metre', lambda _: s.alt > 1.0, 30); s.st['thr'] = 1500; s.hold(4); s.wind(s.o.wind, 0, s.o.gust); s.hold(4); phase(s, 'low'); s.hold(s.o.secs); phase(s, 'lowend'); s.land()
def fault(s):
    """the landing lidar sticks at 0.2 m (mud, wet grass) high up, during a landing in gusts: the motors must NOT stop in the air."""
    up(s, 20); s.wind(s.o.wind, 0, s.o.gust, lidar=.2, lidar_below=s.o.below); s.hold(5); s.land()
def bench(s):
    """rehearsal of the touchdown bench test: propellers off, motors blocked by the stop switch (channel 7), a person holds the aircraft."""
    H = lambda h, lean=0, secs=6, **k: (s.wind(0, 0, 0, bench=dict(h=h, lean=lean), **k), s.hold(secs)); out = []; near = dict(near=s.o.near)
    def test(name, want, steps, mode='QLAND', lift=1.8):
        s.st['kill'] = 1000; s.st['thr'] = 1000; H(0, 0, 3, **near); s.set_mode('QLOITER'); s.arm(); s.st['kill'] = 2000; s.st['thr'] = 1500; s.hold(1); H(lift, 0, 7, **near); n = len(s.texts); s.set_mode(mode); t0 = s.t; log = []
        for st in steps:
            k = len(s.texts); st(); log.append((round(s.t - t0, 1), round(s.alt, 2), s.armed, s.texts[k:]))
        msg = [x for x in s.texts[n:] if 'ouchdown' in x or 'isarm' in x.lower() or 'omplete' in x]; got = ('lidar' if any('(lidar)' in x for x in msg) else 'height' if any('(height)' in x for x in msg) else 'none'); out.append(dict(test=name, want=want, got=got, ok=got == want, msg=msg)); print(json.dumps(out[-1]), log, flush=True)
        if s.armed: s.m.mav.command_long_send(1, 1, M.MAV_CMD_COMPONENT_ARM_DISARM, 0, 0, 21196, 0, 0, 0, 0, 0); s.wait('disarm', lambda _: not s.armed, 10)
    if s.o.below == 0:                                                      # part 2: motors allowed to turn, aircraft stands on the ground, nobody lifts it
        s.st['kill'] = 1000; s.st['thr'] = 1000; H(0, 0, 3); s.set_mode('QLOITER'); s.arm(); s.st['thr'] = 1500; s.hold(2); d0 = s.t; s.set_mode('QLAND'); s.wait('motors off', lambda _: not s.armed, 20); s.hold(1)
        return print(json.dumps(dict(test='on the ground, motors turning', secs=round(s.t - 1 - d0, 1), msg=[x for x in s.texts if 'ouchdown' in x or 'omplete' in x])), flush=True)
    if s.o.below == 2:                                                      # satellites lost (gps_lost.lua)
        gps = lambda on: s.param('SIM_GPS1_ENABLE', on)
        def again(): gps(1); H(0, 0, 45, **near)
        test('GPS unplugged, then lowered to the floor', 'lidar', [lambda: (gps(0), H(1.8, 0, 8, **near)), lambda: H(0, 0, 8, **near)], mode='QLOITER'); print(json.dumps(dict(messages=[x for x in s.texts if 'GPS' in x][-3:]))); again()
        return test('GPS unplugged and lidar covered, held at 1.8 m', 'none', [lambda: (gps(0), H(1.8, 0, 18, lidar=.2))], mode='QLOITER')
    nolidar = s.o.set and any('RNGFND1_TYPE=0' in x for x in s.o.set)
    if nolidar: return test('no lidar, lowered to the floor', 'height', [lambda: H(0, 0, 8, **near)])
    test('normal, lowered to the floor', 'lidar', [lambda: H(0, 0, 8, **near)])
    test('lens covered from the start, held at 1.8 m', 'none', [lambda: H(1.8, 0, 8, lidar=.2)])
    test('lens covered on the way down at 1.5 m', 'none', [lambda: H(1.5, 0, 2, **near), lambda: H(1.5, 0, 8, lidar=.2)])
    test('on the floor, leaning 35 deg', 'none', [lambda: H(1.0, 35, 3, **near), lambda: H(0, 35, 8, **near)])
    test('on the floor, not in landing mode', 'none', [lambda: H(0, 0, 8, **near)], mode='QLOITER')
    test('normal again', 'lidar', [lambda: H(0, 0, 8, **near)])
def sprint(s):
    """fin model: the sprint switch (channel 6, fin_sprint.lua) with full power, level, height held. The switch stays up: the script itself
    must end the sprint after 60 s. Then back to normal flight and hover."""
    up(s, 60); go_fast(s, 6); s.st['sprint'] = 2000; s.st['thr'] = 2000; t0 = s.t; s.hold(28); phase(s, 'level'); s.hold(12); phase(s, 'end')
    s.wait('the script ends the sprint', lambda _: any('Sprint off' in x for x in s.texts), 60); s.sprint_s = round(s.t - t0); s.st['thr'] = 1500; s.st['sprint'] = 1000; s.hold(8); to_hover(s); s.land()
FLIGHTS = dict(sprint=sprint, lowhover=lowhover, bench=bench, fault=fault, hover=hover, sticks=sticks, back=back, topspeed=topspeed, level=level, climb=climb, circle=circle, deadmotor=deadmotor, lowbatt=lowbatt, endure=endure, mission=mission, gusts=gusts)


def report(s, name, why):
    d = s.data(); ph = open(f'{s.dir}/physics.txt').read(); r = dict(flight=name, seed=s.o.seed, ok=not why, why=why); td = re.findall(r'TOUCHDOWN t=([\d.]+) at ([-\d.]+) m/s down, sideways ([\d.]+) m/s, ([\d.]+) m', ph); fly = [x for x in d if not x['on_ground']]
    if td: r.update(touchdown_ms=float(td[0][1]), touchdown_side_ms=float(td[0][2]), off_m=float(td[-1][3]), touches=len(td))
    if fly: r.update(max_alt=round(max(-x['d'] for x in fly), 1), max_air_kmh=round(max(x['airspeed'] for x in fly) * 3.6), mah=round(d[-1]['mah']), flight_s=round(fly[-1]['t'] - fly[0]['t']))
    # each return to hover: from the moment it starts standing up (nose passes 35 deg going up at speed) look back 3 s for the starting height
    i = 0; B = []
    while i < len(d):
        x = d[i]
        if x['tilt'] > 35 and x['airspeed'] > 14 and not x['on_ground'] and i > 200 and max(y['tilt'] for y in d[max(0, i - 100):i - 20]) < 35 and min(y['tilt'] for y in d[max(0, i - 200):i]) < 25:
            j = max(0, i - 150); st = min(d[j:i], key=lambda y: y['tilt']); k = d.index(st); w = d[k:k + 50 * 14]; a0 = -st['d']; B.append(dict(from_kmh=round(st['airspeed'] * 3.6), climb_m=round(max(-y['d'] for y in w) - a0, 1), drop_m=round(a0 - min(-y['d'] for y in w[:50 * 14]), 1), peak_tilt=round(max(y['tilt'] for y in w)), far_m=round(math.hypot(w[-1]['n'] - st['n'], w[-1]['e'] - st['e'])))); i += 700
        i += 1
    r['back'] = B; hov = [x for x in fly if x['tilt'] > 55 and x['airspeed'] < 14 and x['d'] < -10]
    if hov: r.update(hover_w=round(sum(x['watts'] for x in hov) / len(hov)), hover_lean_max=round(max(90 - x['tilt'] for x in hov)), motor_max=round(max(max(x[f'm{i}'] for i in (1, 2, 3, 4)) for x in hov)))
    cr = [x for x in fly if x['tilt'] < 20 and x['airspeed'] > 26]
    if cr: r.update(cruise_alt=[round(min(-x['d'] for x in cr)), round(max(-x['d'] for x in cr))], cruise_w=round(sum(x['watts'] for x in cr) / len(cr)), cruise_kmh=round(sum(x['airspeed'] for x in cr) / len(cr) * 3.6), min_motor=round(min(min(x[f'm{i}'] for i in (1, 2, 3, 4)) for x in cr)))
    p = {n: t_ for t_, n in s.events if n in ('level', 'climb', 'end')}; off = getattr(s, 'boot', 0); q = {n: t_ for t_, n in s.events if n in ('low', 'lowend')}
    if 'lowend' in q:
        w = [x for x in d if q['low'] <= x['t'] + off <= q['lowend']]; R_ = s.plane['motor_r'] + .0
        if w: n0, e0 = w[0]['n'], w[0]['e']; r['low'] = dict(lean_max=round(max(90 - x['tilt'] for x in w), 1), drift_m=round(max(math.hypot(x['n'] - n0, x['e'] - e0) for x in w), 2), speed_max=round(max(math.hypot(x['vn'], x['ve']) for x in w), 2), lowest_foot_m=round(min(-x['d'] - s.plane['cg'] * math.sin(math.radians(x['tilt'])) - R_ * math.cos(math.radians(x['tilt'])) for x in w), 2), touched=any(x['on_ground'] for x in w), motor_max=round(max(x[f'm{i}'] for x in w for i in (1, 2, 3, 4))))
    if 'end' in p:
        a_, b_ = (p.get('level') or p['climb']), p['end']; w = [x for x in d if a_ <= x['t'] + off <= b_]
        if w: m_ = lambda k: sum(x[k] for x in w) / len(w); r['run'] = dict(kmh=round(m_('airspeed') * 3.6, 1), up_ms=round(-m_('vd'), 1), watts=round(m_('watts')), amps=round(sum(x['watts'] / x['volts'] for x in w) / len(w), 1), alpha=round(m_('alpha'), 1), alt=[round(min(-x['d'] for x in w)), round(max(-x['d'] for x in w))], motor=round(sum(x['m1'] + x['m2'] + x['m3'] + x['m4'] for x in w) / len(w) / 4))
    if getattr(s, 'sprint_s', None): r['sprint_s'] = s.sprint_s
    if 'CRASH' in ph: r['crash'] = re.findall('CRASH.*', ph)[0]; r['ok'] = False
    elif not why:
        if not td: r.update(ok=False, why='no touchdown seen')
        elif r['touchdown_ms'] > 1: r.update(ok=False, why='landed too hard')
        elif r['off_m'] > 5 and name == 'mission': r.update(ok=False, why='landed too far away')
    return r


if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('flight', choices=FLIGHTS); ap.add_argument('--set', nargs='*', default=[]); ap.add_argument('--wind', type=float, default=0); ap.add_argument('--gust', type=float, default=0); ap.add_argument('--speedup', type=float, default=8); ap.add_argument('--secs', type=float, default=15)
    ap.add_argument('--plane', default=''); ap.add_argument('--seed', type=int, default=1); ap.add_argument('--inst', type=int, default=1); ap.add_argument('--quiet', action='store_true'); ap.add_argument('--slow', type=float, default=28); ap.add_argument('--near', default='low', choices=['low', 'far'], help='what the lidar says closer than 0.2 m'); ap.add_argument('--below', type=float, default=99); ap.add_argument('--stick', type=int, default=1500); ap.add_argument('--mission', default='box.waypoints'); ap.add_argument('--pack', default='liion', choices=['lipo', 'liion']); ap.add_argument('--alt', type=float, default=0); ap.add_argument('--kmh', type=float, default=120); ap.add_argument('--used', type=float, default=0, help='share of the battery already used at takeoff'); ap.add_argument('--high', type=float, default=100); ap.add_argument('--rad', type=float, default=220); ap.add_argument('--mix', type=float, default=0)
    ap.add_argument('--params', default='guardian.param'); ap.add_argument('--amin', type=float, default=25); ap.add_argument('--amax', type=float, default=55); ap.add_argument('--dT', type=float, default=0, help='degrees warmer than the standard atmosphere (fin model model only)'); o = ap.parse_args(); why = ''
    fins = o.params.startswith('fins'); gd = o.params.startswith('guardian')
    if gd and not o.plane: o.plane = f'{HERE}/results/guardian_plane_{o.pack}.json'
    if fins and not o.plane: o.plane = f'{HERE}/results/fin_plane_{o.pack}.json'
    if not o.plane: o.plane = f'{HERE}/tailsitter.json'
    if o.used or o.dT: d_ = json.load(open(o.plane)); d_['start_used'] = o.used; d_['isa_dT'] = o.dT; o.plane = f'/tmp/guardian_{o.inst}.json'; json.dump(d_, open(o.plane, 'w'))
    o.set = (PACKSET_G if gd else PACKSET_Fins if fins else PACKSET)[o.pack] + o.set
    s = Sim(o, o.flight, o.inst)
    try:
        if o.flight != 'gusts' and (o.wind or o.gust): s.wind(o.wind, 0, o.gust)
        if o.flight == 'bench': s.wind(0, 0, 0, bench=dict(h=0), near=o.near)
        elif o.near != 'low': s.wind(o.wind, 0, o.gust, near=o.near)
        FLIGHTS[o.flight](s)
    except Stop as e: why = str(e); s.say('STOPPED: ' + why)
    finally: s.close()
    print(json.dumps(report(s, o.flight, why))); sys.exit(0 if not why else 1)
