#!/usr/bin/env python3
"""Guardian sizing: which motor, propeller and battery. Uses rough weights, not the CAD. EVERYTHING HERE IS CALCULATED (ESTIMATE), nothing is measured.

    python3 sim/sizing.py        -> sim/results/sizing.json and a printed table

Compares every motor + propeller in propulsion.py (maker bench tables at 6S, plus scaled estimates) on Guardian's airframe:
molded composite shell, pusher propellers under the pods, fins between the wings. Goal: camera only,
long inspection flights, top speed held to about 200 km/h.
"""
import json, os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import propulsion as PR
from guardian_model import Aircraft, G

PACKS = {k: dict(v, name=k) for k, v in {
    # the Li-ion weighs the same as the LiPo and holds 1.6 x the energy, but it gives at most 60 A
    'Li-ion 6S1P Molicel P50B 5 Ah': dict(kg=.440, wh=5 * 21.6, full=24.6, mid=21.6, r=.096, amps=60, use=.85),
    'LiPo 6S 3000 mAh 75C': dict(kg=.450, wh=3.0 * 22.2, full=25.0, mid=22.6, r=.022, amps=110, use=.80),
}.items()}
# airframe without motors, props and battery, grams (ESTIMATE until CAD): molded glass/carbon skins, foam-core wings and fins
BASE = dict(shell=230, wings=110, fins=30, pods=45, bulkheads_spars=90, feet=10, esc_4in1=28, flight_controller=12, radio_rx=6,
            camera_video_link=40, gps=12, airspeed=8, lidar=5, remote_id=5, lights=6, wiring=80, fasteners=25)
AVIONICS_W = 14
GEOM = dict(body_r=.055, nose_z=.500, tail_z=.024, wing_le=.275, chord=.110, motor_r=.190, pod_r=.024, prop_z=.117,
            fins=dict(root_r=.042, root_c=.079, tip_c=.044, root_le=.111, tip_le=.052, tip_r=.092))
BATT_Z = .285                                       # pack centre height, standing (ESTIMATE until CAD)


def plane(combo, pack, cda=.0060, cg=None, I=(.035, .045, .045)):
    d = PR.Drive(combo); g = sum(BASE.values()) + 4 * (d.m['g'] + d.m['prop_g']); kg = (g + pack['kg'] * 1000) / 1000
    if cg is None:     # rough heights of the mass groups
        parts = [(BASE['shell'] + BASE['bulkheads_spars'], .27), (BASE['wings'] + BASE['pods'], .23), (BASE['fins'] + BASE['feet'], .06),
                 (4 * (d.m['g'] + d.m['prop_g']), .14), (sum(BASE[k] for k in ('esc_4in1', 'flight_controller', 'radio_rx', 'gps', 'airspeed', 'remote_id', 'lights', 'wiring', 'fasteners')), .22),
                 (BASE['camera_video_link'], .44), (BASE['lidar'], .03), (pack['kg'] * 1000, BATT_Z)]
        cg = sum(m * z for m, z in parts) / sum(m for m, _ in parts)
    q = GEOM; ch = q['chord']; span = q['motor_r']
    p = dict(combo=combo, prop_end=1.2, kg=kg, cg=cg, I=list(I), motor_r=span, pod_r=q['pod_r'], body_r=q['body_r'], root_c=ch, tip_c=ch, root_le=q['wing_le'], tip_le=q['wing_le'],
             prop_z=q['prop_z'], nose_z=q['nose_z'], tail_z=q['tail_z'], foot_r=q['fins']['tip_r'], tail_lift=4.39, tail_cp=.05, nose_lift=1.12, wash=.35,
             cda0=cda + 4 * ch * (span - q['pod_r'] - q['body_r']) * .012, avionics_w=AVIONICS_W, fins=q['fins'], guardian=True)
    return Aircraft(p), kg, p


def set_air(ac, h, dT=0):
    rho, a = PR.air(h, dT); ac.rho = rho; ac.prop.rho = rho; ac.prop.a = a; ac.h = h; return rho, a


def max_thrust(ac, pack, v, rho, a):
    d = ac.prop.d; V = pack['full']; o = d.at_volts(V, v, rho, a)
    for _ in range(12): V = (pack['mid'] + pack['full']) / 2 - 4 * max(o['I'], 0) * pack['r']; o = d.at_volts(V, v, rho, a)
    if 4 * o['I'] <= pack['amps']: return 4 * o['T'], 4 * o['I'], 'propeller'
    Vp = pack['mid'] - pack['amps'] * pack['r']; lo, hi = 3, Vp
    for _ in range(40):
        m = (lo + hi) / 2; o = d.at_volts(m, v, rho, a)
        if 4 * o['I'] * m / .95 < pack['amps'] * Vp: lo = m
        else: hi = m
    return 4 * o['T'], 4 * o['I'], 'battery'


def study(combo, pack, h=0, dT=0, **kw):
    ac, kg, p = plane(combo, pack, **kw); rho, a = set_air(ac, h, dT); E = pack['wh'] * pack['use']
    hov = ac.prop.d.hover_w(kg * G * 1.05 / 4, rho); hov = None if hov is None else 4 * hov + AVIONICS_W
    T0, _, lim0 = max_thrust(ac, pack, 0, rho, a)
    rows, top = [], None
    for k in range(60, 330, 5):
        v = k / 3.6; t = ac.trim(v)
        if not t or not t['ok']: continue
        Tm, Im, lim = max_thrust(ac, pack, v, rho, a)
        if Tm < t['T']: continue
        top = dict(kmh=k, amps=round(Im), limit=lim, deg=t['deg']); rows.append(dict(kmh=k, W=round(t['W']), deg=t['deg']))
    if not rows or not hov: return dict(combo=combo, pack=pack['name'], kg=round(kg, 3), fail=True)
    left = E - hov * 60 / 3600 - kg * G * 120 / .5 / 3600
    at = lambda k: next((dict(r, min=round(left / r['W'] * 60 + 1, 1), km=round(left / r['W'] * k, 1)) for r in rows if r['kmh'] == k), None)
    be = min(rows, key=lambda r: r['W']); br = max(rows, key=lambda r: r['kmh'] / r['W'])
    return dict(combo=combo, pack=pack['name'], h=h, dT=dT, kg=round(kg, 3), cg_mm=round(p['cg'] * 1000, 1), neutral_mm=round(ac.neutral() * 1000, 1), tw=round(T0 / (kg * G), 2), tw_limit=lim0,
                hover_W=round(hov), hover_min=round(E / hov * 60, 1), top=top, wingborne_kmh=rows[0]['kmh'], best_endurance=dict(be, min=round(left / be['W'] * 60 + 1, 1)),
                best_range=dict(br, km=round(left / br['W'] * br['kmh'], 1)), at_100=at(100), at_120=at(120), at_150=at(150))


if __name__ == '__main__':
    out = []
    for combo in PR.MOTORS:
        for pk in PACKS.values():
            try: r = study(combo, pk)
            except Exception as e: r = dict(combo=combo, pack=pk['name'], fail=str(e))
            out.append(r)
            if r.get('fail'): print(f"{combo[:44]:44s} {pk['name'][:12]:12s} FAIL {r.get('fail')}"); continue
            print(f"{combo[:44]:44s} {pk['name'][:12]:12s} {r['kg']:.2f} kg tw {r['tw']:.2f} hover {r['hover_W']} W {r['hover_min']} min | top {r['top']['kmh']} ({r['top']['limit']}) | 100: {r['at_100'] and r['at_100']['min']} min | best E {r['best_endurance']['kmh']} {r['best_endurance']['min']} min | range {r['best_range']['km']} km | cg {r['cg_mm']} np {r['neutral_mm']}")
    json.dump(out, open(os.path.join(HERE, 'results', 'sizing.json'), 'w'), indent=1)
