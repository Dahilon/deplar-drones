#!/usr/bin/env python3
"""Try wing size, wing height and skirt size against the targets. CALCULATED. Mass and balance are moved by hand here
(wing mass grows with its area; a lower wing takes the battery, spars, pods and motors down with it, as in the CAD);
the winner is then rebuilt in Fusion and checked again from the real model.
    python3 sim/optimise.py  -> sim/results/optimise.json"""
import json, os, sys, itertools
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import study as S
P0 = dict(S.P); m0, c0 = S.cad['mass_kg'], S.cad['cg_mm'][2]
WING_G = 48.0                     # one printed wing at 120 mm chord (Fusion, v3)
MOVING_G = 1724.0                 # what goes down with the wing: battery, sleds, spars, rings, wings, pods, motors, props
rows = []
for chord, dle, skirt in itertools.product((120, 140, 160), (0, -10, -20), (160, 180)):
    p = dict(P0); p['WingChord'] = chord; p['WingLE_Z'] = P0['WingLE_Z'] + dle; p['SkirtBaseD'] = skirt
    p['PodTopZ'] = p['WingLE_Z']; p['PropZ'] = P0['PropZ'] + dle                                  # the pods always reach the ground: it stands on them
    dm_w = 4 * WING_G * (chord - P0['WingChord']) / 120; dm_s = 25 * (skirt - P0['SkirtBaseD']) / 20     # changes from the model that was built
    m = m0 * 1000 + dm_w + dm_s
    c = (m0 * 1000 * c0 + MOVING_G * dle + dm_w * (p['WingLE_Z'] - chord / 2) + dm_s * 40) / m
    S.P.clear(); S.P.update(p)
    over = dict(kg=m / 1000, cg=c / 1000, cda0=0.0104 + 0.0006 * (skirt - P0['SkirtBaseD']) / 20)
    r = S.performance(over, h=2400); r3 = S.performance(over, h=3500, dT=20)
    light = S.performance(dict(over, kg=(m - 250) / 1000, cg=(m * c - 250 * (P0['BayZ0'] + P0['BayH'] / 2)) / (m - 250) / 1000), h=2400)
    v, _, _ = S.tip_over_wind(m / 1000, 0.967)
    rows.append(dict(chord=chord, le=p['WingLE_Z'], skirt=skirt, kg=round(m / 1000, 3), margin=r['margin_mm'], margin_no_payload=light['margin_mm'],
                     hover_min_3500hot=r3['hover_min'], tw_3500hot=r3['tw'], wingborne_kmh=r['wingborne_from_kmh'], top=r['top_kmh'],
                     min_100=r['at_100']['min'] if r['at_100'] else None, best_range_km=r['best_range']['km'], tip_ms=round(v, 1)))
    print(rows[-1])
S.P.clear(); S.P.update(P0)
json.dump(rows, open(os.path.join(HERE, 'results', 'optimise.json'), 'w'), indent=1)
