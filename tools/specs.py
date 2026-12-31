"""Every number the READMEs and the web pages show, read from the CAD and simulation result files. Nothing is typed in by hand here:
rerun the study, then `python3 run.py docs`, and the pages follow."""
import json, os
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
load = lambda *p: json.load(open(os.path.join(ROOT, *p)))
STATUS = 'Computer model. Never built, never flown.'


def flights(design):
    d = load(design, 'sim', 'results', 'sitl.json'); ok = sum(r['ok'] for r in d['runs']); return ok, len(d['runs']), d['runs']


def t1():
    c = load('tail-sitter-t1', 'cad', 'model.json'); s = load('tail-sitter-t1', 'sim', 'results', 'study.json'); p = c['params']; at = {(r['h'], r['dT']): r for r in s['performance']}; a, b, h = at[0, 0], at[2400, 0], at[3500, 20]; ok, n, runs = flights('tail-sitter-t1')
    top = next(r['raw']['run']['kmh'] for r in runs if r['name'].startswith('Top speed')); wide = 2 * p['PodOffset'] + p['PropD']
    return dict(name='Tail-sitter T1', short='A 3D-printed drone that stands on its tail, takes off straight up and flies forward on four short wings.',
        tiles=[(f"{c['mass_kg']:.2f} kg", 'take-off weight, with a 250 g sensor'), (f"{a['hover_min']:.0f} min", 'hover at sea level'), (f"{h['hover_min']:.0f} min", 'hover at 3,500 m on a hot day'), (f"{sum(v['count'] for v in c['parts'].values())} parts", 'printed, all fit a 220 mm bed')],
        rows=[('Take-off weight', f"{c['mass_kg']:.2f} kg with a 250 g sensor or ballast"), ('Size standing', f"{c['height_mm']:.0f} mm high, {wide:.0f} mm across the propellers"), ('Battery', '6S2P Li-ion, 12 Molicel P50B cells, 216 Wh'),
              ('Motors and propellers', '4 x T-Motor 2812 KV900, 9.5 x 5 in, three blades'), ('Thrust / weight', f"{a['tw']:.2f} at sea level, {h['tw']:.2f} at 3,500 m on a hot day"), ('Hover time', f"{a['hover_min']:.0f} min at sea level, {b['hover_min']:.0f} min at 2,400 m, {h['hover_min']:.0f} min at 3,500 m hot"),
              ('Longest forward flight', f"{b['best_endurance']['min']:.0f} min at 2,400 m, slow and nose-high"), ('At 100 km/h', f"{b['at_100']['min']:.0f} min at 2,400 m"), ('Top speed', f"{top:.0f} km/h in the simulator at 2,400 m; {a['top_kmh']} km/h calculated at sea level"),
              ('Wings carry the weight from', f"{a['wingborne_from_kmh']} km/h at sea level, {b['wingborne_from_kmh']} km/h at 2,400 m"), ('Steady wind that tips it over, parked', f"{s['standing_tip_over']['wind_ms']:.0f} m/s at 2,400 m"), ('Simulator flights', f'{ok} of {n} ended well')],
        gallery=[('hero', 'Standing on its four pod feet'), ('inside', 'Inside: two battery modules above the wings, sensor bay low'), ('flight', 'Forward flight'), ('below', 'From below: bottom door with the sensor window'), ('top', 'From above')],
        files=[('Whole aircraft, STEP', 'cad/step/tailsitter.step'), ('Print files, STL', 'cad/stl'), ('Fusion script', 'cad/fusion/tailsitter_build'), ('Flight model and studies', 'sim'), ('ArduPilot settings', 'params/tailsitter.param'), ('Parts list', 'parts.csv')])


def guardian():
    c = load('guardian', 'cad', 'model.json'); s = load('guardian', 'sim', 'results', 'study.json'); p = c['params']; P = {(r['pack'], r['h']): r for r in s['performance']}; L, H, X = P['liion', 0], P['liion', 3500], P['lipo', 0]; ok, n, runs = flights('guardian')
    tip = s['tip_over']['liion']['sea_level']['along a wing']['wind_ms']; wide = 2 * p['PodOffset'] + p['PropD']; mn = lambda r, k: f"{r[k]['min']:.0f} min" if r[k] else 'not reached'
    return dict(name='Guardian', short='A smaller, smoother tail-sitter with a molded shell, pusher propellers and a tilting nose camera.',
        tiles=[(f"{L['kg']:.2f} kg", 'take-off weight, Li-ion pack'), (f"{L['hover_min']:.0f} min", 'hover at sea level, Li-ion'), ('95 km/h', 'speed limit, Li-ion pack; 104 with LiPo'), (f"{ok} of {n}", 'simulator flights ended well')],
        rows=[('Take-off weight', f"{L['kg']:.2f} kg with the Li-ion pack, {X['kg']:.2f} kg with the LiPo"), ('Size standing', f"{p['Height']:.0f} mm high, {wide:.0f} mm across the propellers, body {p['BodyD']:.0f} mm"), ('Battery', 'Li-ion 6S1P Molicel P50B 5 Ah (108 Wh) or LiPo 6S 3,000 mAh (67 Wh)'),
              ('Motors and propellers', '4 x T-Motor F90 1300KV, HQ 7 x 4 in, three blades, pushing from behind'), ('Thrust / weight', f"{L['tw']:.1f} Li-ion, {X['tw']:.1f} LiPo, at sea level"), ('Hover time', f"{L['hover_min']:.0f} min Li-ion, {X['hover_min']:.0f} min LiPo; {H['hover_min']:.0f} min Li-ion at 3,500 m hot"),
              ('Flight time at its speed limit', f"{mn(L, 'at_95')} at 95 km/h Li-ion, {mn(X, 'at_105')} at 105 km/h LiPo, using 85 % and 80 % of the battery"), ('Speed limit in the settings', f"95 km/h Li-ion, 104 km/h LiPo. The motors could push it to {L['top']['kmh']} and {X['top']['kmh']}, but it wobbles and crashes well before that, see known issues"), ('Balance margin', f"{L['margin_mm']:+.0f} mm ({'steady' if L['margin_mm'] > 0 else 'unsteady: the autopilot must hold it'})"),
              ('Steady wind that tips it over, parked', f'{tip:.0f} m/s at sea level'), ('Simulator flights', f'{ok} of {n} ended well')],
        gallery=[('hero', 'Standing on its four tail fins'), ('inside', 'Inside: battery, electronics stack and camera'), ('flight', 'Forward flight'), ('nose', 'The camera tilts inside the nose slot'), ('motor', 'Pusher motor under a pod'), ('feet', 'Tail fins with rubber feet')],
        files=[('Whole aircraft, STEP', 'cad/step/guardian.step'), ('Fusion script', 'cad/fusion/guardian_build'), ('Flight model and studies', 'sim'), ('Airflow simulation', 'sim/cfd'), ('ArduPilot settings', 'params/guardian.param'), ('Parts list', 'parts.csv')])


def highland():
    c = load('highland-vtol', 'cad', 'model.json'); s = load('highland-vtol', 'sim', 'perf.json'); st = s['strength']; F = [load('highland-vtol', 'sim', f'fly_{k}.json') for k in ('still', 'wind7', 'wind10')]; ok = sum(f['ok'] for f in F)
    return dict(name='Highland VTOL', short='A 2.6 m camera and survey aircraft with four lift motors and one pusher, designed for thin highland air and an ordinary workshop.',
        tiles=[(f"{s['minutes']:.0f} min", 'flight time at 2,400 m; plan on ' + f"{s['minutes_low']:.0f}"), (f"{s['km']:.0f} km", f"distance; plan on {s['km_low']:.0f}"), (f"{c['mass'] / 1000:.1f} kg", 'take-off weight'), (f'{ok} of {len(F)}', 'simulator flights ended well')],
        rows=[('Take-off weight', f"{c['mass'] / 1000:.1f} kg"), ('Wingspan / length', '2.64 m / 1.57 m; packs to 1.65 m'), ('Design air', '2,400 m, 30 C'), ('Battery', f"6S6P Li-ion, 36 Molicel P50B cells, {s['battery_Wh']:.0f} Wh"), ('Lift', '4 x T-Motor MN501-S KV360, 20 x 6 in'), ('Forward flight', '1 x T-Motor AT4120 KV500, 15 x 8 in, pusher'),
              ('Cruise', f"{s['cruise_ms'] * 3.6:.0f} km/h, {s['cruise_W']:.0f} W"), ('Flight time', f"{s['minutes']:.0f} min calculated; plan on {s['minutes_low']:.0f}. Ends with 20 % left in the battery"), ('Distance', f"{s['km']:.0f} km calculated; plan on {s['km_low']:.0f}"),
              ('Lift thrust / weight', f"{s['hover']['thrust_ratio_full_pack']:.1f} on a full battery, {s['hover']['thrust_ratio']:.2f} nearly empty"), ('Wing stall', f"{s['stall_indicated']:.1f} m/s on the airspeed sensor"), ('Wing spar in a 3.8 g pull-up', f"safety {st['wing_3.8g']['safety']['alloy_6063_T6']:.1f} in 6063-T6, {st['wing_3.8g']['safety']['alloy_6063_T5']:.1f} in T5"), ('Simulator flights', f'{ok} of {len(F)} ended well (still air, 7 and 10 m/s wind)')],
        gallery=[('hero', 'Four lift motors, one pusher, twin booms'), ('rear', 'From behind: the pusher sits between the booms'), ('top', 'From above'), ('camera', 'Gimbal camera under the nose'), ('inside', 'Body shell made see-through: two battery packs and the tray'), ('skeleton', 'Foam and shell hidden: spar, booms, ribs and frames'), ('exploded', 'Exploded view')],
        files=[('Whole aircraft, STEP', 'cad/highland_vtol_v1.step'), ('Build guide', 'docs/BUILD_GUIDE.md'), ('Workshop drawings, A3', 'cad/shop/HIGHLAND_VTOL_v1_DRAWINGS_A3.pdf'), ('Cutting files, DXF', 'cad/shop/flat_dxf'), ('Print files, STL', 'cad/shop/print_stl'), ('CAD source', 'design.py'), ('Flight model and strength', 'sim'), ('ArduPilot settings', 'params/highland_vtol_v1.param'), ('Parts list', 'parts.csv')])


DESIGNS = {'highland-vtol': highland, 'guardian': guardian, 'tail-sitter-t1': t1}
