#!/usr/bin/env python3
"""Guardian design study from the Fusion model. EVERYTHING HERE IS CALCULATED (MODELLED), nothing is measured.

    python3 sim/study.py          -> sim/results/study.json, sim/results/guardian_plane_liion.json / _lipo.json, printed tables
    python3 sim/study.py --fit    -> the two body lift numbers that match a new airflow simulation

Mass, balance point and inertia come from the CAD (cad/model.json, written by the Fusion script). Drag comes from the airflow simulation
(sim/results/cfd.json, sim/cfd/cfd.py) when it exists, plus an allowance for what that simulation leaves out; until then a
build-up estimate is used. Flight model: guardian_model.py (wings and body, fins between the wings, pusher
propellers). Motor and propeller: maker bench table in propulsion.py.
"""
import json, math, os, sys
from math import pi, sqrt, sin, cos, radians, log
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import propulsion as PR
from guardian_model import Aircraft, G
from sizing import PACKS, AVIONICS_W, max_thrust, set_air

ROOT = os.path.dirname(HERE); OUT = os.path.join(HERE, 'results'); os.makedirs(OUT, exist_ok=True)
cad = json.load(open(os.path.join(ROOT, 'cad', 'model.json'))); P = cad['params']; MT = cad['mass_table']
COMBO = 'T-Motor F90 1300KV + HQ 7040-3'
PK = dict(liion=PACKS['Li-ion 6S1P Molicel P50B 5 Ah'], lipo=PACKS['LiPo 6S 3000 mAh 75C']); PACK_MAH = dict(liion=5000.0, lipo=3000.0)
R = P['BodyD'] / 2000; CH = P['WingChord'] / 1000; PO = P['PodOffset'] / 1000
_le = lambda r: P['FinRootLE'] + (P['FinTipLE'] - P['FinRootLE']) * (r - 26) / (P['FinTipR'] - 26)       # fin outline, mm (as drawn in the CAD)
_te = lambda r: P['FinRootTE'] + (P['FinTipTE'] - P['FinRootTE']) * (r - 26) / (P['FinTipR'] - 26)
FR = 42.0                                                                   # mm, radius of the narrow tail where the fins leave it (body outline at mid fin root, 80 mm up)
FIN = dict(root_r=FR / 1000, root_c=(_le(FR) - _te(FR)) / 1000, tip_c=(P['FinTipLE'] - P['FinTipTE']) / 1000, root_le=_le(FR) / 1000, tip_le=P['FinTipLE'] / 1000, tip_r=P['FinTipR'] / 1000)
FOOT_R = (P['FinTipR'] - 6.5) / 1000                                         # middle of the foot's contact patch
WING_SKIN = 4 * CH * (PO - P['PodD'] / 2000 - R) * .012                      # the model adds wing skin drag per panel; kept inside cda0 for bookkeeping

# ---------------------------------------------------------------------------- drag
# What the airflow simulation does not contain (ESTIMATE, m2 of drag area): open camera slot, pitot + 2 antennas, vents and the
# hatch gap, screw heads, paint roughness. Stopped propellers are not counted: in flight they turn and make the thrust.
EXTRA = dict(camera_slot=.00025, pitot_and_antennas=.00030, vents_gaps_screws=.00020, roughness_5pct=None)
CFD = json.load(open(os.path.join(OUT, 'cfd.json'))) if os.path.exists(os.path.join(OUT, 'cfd.json')) else {}


def drag_area():
    """drag area at zero angle (m2) and how it changes with speed. From the airflow simulation if it has run."""
    pts = sorted((v['kmh'], v['all']['cda']) for v in CFD.values() if v['deg'] == 0 and v['h'] == 0)
    extra = sum(v for v in EXTRA.values() if v)
    if len(pts) >= 2:
        (k0, c0), (k1, c1) = pts[0], pts[-1]; rex = log(c1 / c0) / log(k1 / k0); ref = c0 * (120 / k0) ** rex
        return dict(source='airflow simulation', cfd=dict(pts), at_120=ref * 1.05 + extra, rex=rex, extra=extra + ref * .05)
    if len(pts) == 1: return dict(source='airflow simulation (one speed)', cfd=dict(pts), at_120=pts[0][1] * 1.05 + extra, rex=-.12, extra=extra + pts[0][1] * .05)
    # build-up (Hoerner / Raymer, turbulent skin friction at 120 km/h): body, 4 pods, 4 wings, 4 fins + feet, motors in the pods' wake, junctions
    LB = (P['Height'] - P['TailZ']) / 1000; V = 33.3; nu = 1.46e-5; cf = lambda L: .455 / math.log10(V * L / nu) ** 2.58
    body = cf(LB) * (cad['surface_m2']['Fuselage'] + cad['surface_m2']['NoseCone'] + cad['surface_m2']['HatchCover']) / 2 * (1 + 1.5 / (LB / (2 * R)) ** 1.5 + 7 / (LB / (2 * R)) ** 3) + .029 * pi * (P['TailR'] / 1000) ** 2 * .6
    pods = cf(.22) * cad['surface_m2']['Pod'] * 1.25 + 4 * .25 * pi * .022 ** 2 * .5             # blunt motor end, half hidden by the motor
    wings = cf(CH) * cad['surface_m2']['Wing'] * (1 + 2 * P['WingT'] + 60 * P['WingT'] ** 4)
    fins = cf(.11) * cad['surface_m2']['Fin'] * 1.1 + 4 * P['FinT'] / 1000 * .11 * .12 + 4 * .010 * .024 * .5   # plate edges, feet
    junction = 8 * .8 * (P['WingT'] * CH) ** 2 * .05 + .0004
    c = body + pods + wings + fins + junction
    return dict(source='build-up estimate (no airflow simulation yet)', parts=dict(body=body, pods=pods, wings=wings, fins=fins, junctions=junction), at_120=c * 1.05 + extra, rex=-.12, extra=extra + c * .05)


DRAG = drag_area()


def plane_json(pack, cda_scale=1.0, prop_end=1.2):
    """Guardian in the flight model's terms (metres, heights from the ground standing on its feet)."""
    c = cad['packs'][pack]; kg = c['mass_kg']; cg = c['cg_mm'][2] / 1000; I = c['inertia_kgm2_about_cg']; pk = PK[pack]
    return dict(guardian=True, pack=pack, combo=COMBO, prop_end=prop_end, kg=round(kg, 4), cg=round(cg, 4), I=[I[2], I[0], I[1]],
                motor_r=PO, pod_r=P['PodD'] / 2000, body_r=R, root_c=CH, tip_c=CH, root_le=P['WingLE_Z'] / 1000, tip_le=P['WingLE_Z'] / 1000,
                prop_z=P['PropZ'] / 1000, nose_z=P['Height'] / 1000, tail_z=P['TailZ'] / 1000, foot_r=FOOT_R,
                tail_lift=TAIL_LIFT, tail_cp=.05, nose_lift=NOSE_LIFT, wash=.35,
                cda0=DRAG['at_120'] * cda_scale, cda_skin=DRAG['at_120'] * cda_scale, cda_fixed=0.0, cda_exp=DRAG['rex'],
                avionics_w=AVIONICS_W, fins=dict(FIN, tip_r=FIN['tip_r']), batt_mah=PACK_MAH[pack],
                batt=dict(full=pk['full'], mid=pk['mid'], low=19.2 if pack == 'liion' else 21.0, r=pk['r'], amps=pk['amps']), rotor_j=3.0e-5)


# body lift at the nose and at the narrow tail, chosen by `study.py --fit` so that lift and pitching moment change with angle as they do in the airflow simulation
NOSE_LIFT, TAIL_LIFT = 1.12, 4.39


def cfd_check():
    """the flight model against the airflow simulation at the same speed and angle (propellers off in both)."""
    rows = []; zero = {v['kmh']: v['all'] for v in CFD.values() if v['deg'] == 0}      # a symmetric shape has no lift at zero angle; what the simulation shows there is its own error, so compare the change from it
    for k, v in sorted(CFD.items()):
        ac = Aircraft(plane_json('liion')); set_air(ac, 0); V = v['kmh'] / 3.6; a = radians(v['deg'])
        keep = ac.wash; ac.wash = 0
        X, Y, Z, L, M, N = ac.air(V * cos(a), 0, V * sin(a), 0, 0, 0, [0] * 4)
        ac.wash = keep
        q = .5 * v['rho'] * V * V; lift = -Z * cos(a) + X * sin(a); drag = -X * cos(a) - Z * sin(a)
        rows.append(dict(case=k, kmh=v['kmh'], deg=v['deg'], cfd_drag_N=round(v['all']['drag_N'], 2), model_drag_N=round(drag, 2), cfd_lift_N=round(v['all']['lift_N'], 2), model_lift_N=round(lift, 2),
                         cfd_cda=round(v['all']['cda'], 5), cfd_parts_cda={p: round(v[p]['cda'], 5) for p in ('body', 'wings', 'pods', 'fins')},
                         cfd_pitch_Nm=round(v['all']['my_Nm'], 3), model_pitch_Nm=round(M, 3),
                         cfd_lift_change_N=round(v['all']['lift_N'] - zero[v['kmh']]['lift_N'], 2), cfd_pitch_change_Nm=round(v['all']['my_Nm'] - zero[v['kmh']]['my_Nm'], 3),
                         cfd_neutral_mm=round((-v['cg_x'] + v['all']['my_Nm'] / v['all']['normal_N']) * 1000) if abs(v['all']['normal_N']) > 1 else None))
    return rows


def fit():
    """least squares for the two body lift numbers: lift and pitching moment at the angled cases, moments weighed as a 40 mm shift of the lift."""
    global NOSE_LIFT, TAIL_LIFT
    def miss(a, b):
        global NOSE_LIFT, TAIL_LIFT
        NOSE_LIFT, TAIL_LIFT = a, b
        return [x for r in cfd_check() if r['deg'] for x in ((r['model_lift_N'] - r['cfd_lift_change_N']) / r['cfd_lift_change_N'], (r['model_pitch_Nm'] - r['cfd_pitch_change_Nm']) / (.04 * r['cfd_lift_change_N']))]
    a, b = NOSE_LIFT, TAIL_LIFT
    for _ in range(8):
        r0, ra, rb = miss(a, b), miss(a + .1, b), miss(a, b + .1); ja = [(x - y) / .1 for x, y in zip(ra, r0)]; jb = [(x - y) / .1 for x, y in zip(rb, r0)]
        A, B, C = sum(x * x for x in ja), sum(x * y for x, y in zip(ja, jb)), sum(x * x for x in jb); u, v = -sum(x * y for x, y in zip(ja, r0)), -sum(x * y for x, y in zip(jb, r0)); D = A * C - B * B
        a, b = a + (C * u - B * v) / D, b + (A * v - B * u) / D
    print(f'NOSE_LIFT, TAIL_LIFT = {a:.2f}, {b:.2f}   leftover misfit', [round(x, 3) for x in miss(a, b)])


def performance(pack, h=0, dT=0, cold=False, **kw):
    """1 min of hover (takeoff + landing), a climb to 120 m, then level flight on the rest. cold: -5 C pack (ESTIMATE: resistance x 2, capacity x 0.85 LiPo / 0.90 Li-ion)."""
    pk = dict(PK[pack])
    if cold: pk.update(r=pk['r'] * 2, wh=pk['wh'] * (.85 if pack == 'lipo' else .90))
    p = plane_json(pack, **kw); p['isa_dT'] = dT; ac = Aircraft(p); rho, a = set_air(ac, h, dT); kg = ac.m; E = pk['wh'] * pk['use']
    hov = ac.prop.d.hover_w(kg * G * 1.05 / 4, rho); hov = None if hov is None else 4 * hov + AVIONICS_W
    T0, I0, lim0 = max_thrust(ac, pk, 0, rho, a)
    rows, top = [], None
    for k in range(40, 300, 5):
        v = k / 3.6; t = ac.trim(v)
        if not t or not t['ok']: continue
        Tm, Im, lim = max_thrust(ac, pk, v, rho, a)
        if Tm < t['T']: continue
        top = dict(kmh=k, amps=round(Im), limit=lim, deg=t['deg']); rows.append(dict(kmh=k, W=round(t['W']), deg=t['deg']))
    left = E - hov * 60 / 3600 - kg * G * 120 / .5 / 3600
    mins = lambda r: round(left / r['W'] * 60 + 1, 1)
    be = min(rows, key=lambda r: r['W']); br = max(rows, key=lambda r: r['kmh'] / r['W']); npt = ac.neutral()
    out = dict(pack=pack, h=h, dT=dT, cold=cold, kg=round(kg, 3), cg_mm=round(ac.cg * 1000, 1), neutral_mm=round(npt * 1000, 1), margin_mm=round((ac.cg - npt) * 1000, 1),
               tw=round(T0 / (kg * G), 2), tw_limit=lim0, hover_W=round(hov), hover_min=round(E / hov * 60, 1), top=top,
               wingborne_kmh=next((r['kmh'] for r in rows if r['deg'] <= 12), None), best_endurance=dict(kmh=be['kmh'], W=be['W'], min=mins(be)),
               best_range=dict(kmh=br['kmh'], W=br['W'], km=round(left / br['W'] * br['kmh'], 1)))
    for k in (80, 95, 100, 105, 120, 150, 180):
        r = next((r for r in rows if r['kmh'] == k), None); out[f'at_{k}'] = dict(W=r['W'], deg=r['deg'], min=mins(r), km=round(left / r['W'] * k, 1)) if r else None
    out['curve'] = rows
    return out


# ---------------------------------------------------------------------------- standing in wind
def side_parts(wind_deg):
    """(area x drag coefficient m2, height m) of everything a side wind meets, aircraft standing, propellers stopped.
    wind_deg in the CAD's angles: wings at 45, 135..., fins at 0, 90..."""
    s = lambda a: abs(sin(radians(a)))
    wing_a = CH * (PO - P['PodD'] / 2000 - R); fin_a = .5 * (FIN['root_c'] + FIN['tip_c']) * (FIN['tip_r'] - FIN['root_r'])
    pw = sum(s(wind_deg - a) for a in (45, 135, 225, 315)); pf = sum(s(wind_deg - a) for a in (0, 90, 180, 270))
    pod = P['PodD'] / 1000 * (P['PodConeZ'] - P['PodBotZ']) / 1000 + .6 * P['PodD'] / 1000 * (P['PodTipZ'] - P['PodConeZ']) / 1000
    return [(2 * R * (P['NoseJointZ'] - P['BoatZ']) / 1000 * .9, (P['NoseJointZ'] + P['BoatZ']) / 2000, 'body cylinder'),
            (1.7 * R * (P['BoatZ'] - P['TailZ']) / 1000 * .8, (P['BoatZ'] + P['TailZ']) / 2000, 'boat tail'),
            (2 * R * (P['Height'] - P['NoseJointZ']) / 1000 * .785 * .6, (P['NoseJointZ'] + 65) / 1000, 'egg nose'),
            (wing_a * pw * 1.17, (P['WingLE_Z'] - P['WingChord'] / 2) / 1000, 'wings'),
            (fin_a * pf * 1.17, (FIN['root_le'] + P['FinTipTE'] / 1000) / 2 * .8, 'fins'),
            (4 * pod * .8, (P['PodBotZ'] + P['PodTipZ']) / 2000, 'pods'),
            (4 * P['MotorD'] / 1000 * P['MotorH'] / 1000, (P['PodBotZ'] - P['MotorH'] / 2) / 1000, 'motors'),
            (4 * .0015, P['PropZ'] / 1000, 'stopped propellers')]


def tip_over(pack, rho, slope_deg=0):
    """steady wind that lifts the upwind feet. Four feet on a square: worst when the wind blows along a wing
    (the tipping edge between two feet is closest: foot radius x cos 45)."""
    c = cad['packs'][pack]; kg = c['mass_kg']; zc = c['cg_mm'][2] / 1000; out = {}
    for wd, edge, name in ((45, FOOT_R * cos(radians(45)), 'along a wing'), (0, FOOT_R, 'along a fin')):
        parts = side_parts(wd); cda = sum(p[0] for p in parts); zcp = sum(p[0] * p[1] for p in parts) / cda
        arm = edge * cos(radians(slope_deg)) - zc * sin(radians(slope_deg)); F = kg * G * arm / zcp
        out[name] = dict(wind_ms=round(sqrt(2 * F / (rho * cda)), 1), edge_mm=round(edge * 1000), cda_m2=round(cda, 4), cp_mm=round(zcp * 1000))
    return out


def hover_wind(pack, h=0, dT=0, wind_dirs=(0, 45)):
    """steady wind it can hold position in while hovering. Stops at 35 deg lean or when less than 1.3 x the needed thrust is left."""
    pk = PK[pack]; out = {}
    for wd in wind_dirs:
        res = []
        for V in [x * 0.5 for x in range(0, 41)]:
            p = plane_json(pack); p['isa_dT'] = dT; ac = Aircraft(p); rho, a = set_air(ac, h, dT); Tmax, _, _ = max_thrust(ac, pk, 0, rho, a)
            ok = None; cy, cz = sin(radians(wd)), cos(radians(wd)); mg = ac.m * G
            for i in range(0, 700):
                th = radians(i / 10); u, sv = V * sin(th), -V * cos(th)
                X, Y, Z, Lm, M, N = ac.air(u, sv * cy, sv * cz, 0, 0, 0, [mg / 4] * 4); Fs = Y * cy + Z * cz
                if Fs <= mg * sin(th) + 1e-9:
                    T = (mg - Fs * sin(th)) / cos(th) - X; ok = dict(V=V, lean=round(i / 10, 1), thrust_left=round(Tmax / T, 2), moment_Nm=round(M, 2)); break
            if not ok or ok['lean'] > 35 or ok['thrust_left'] < 1.3: break
            res.append(ok)
        out[f'{wd} deg to a wing'] = dict(max_wind_ms=res[-1]['V'] if res else 0, at_limit=res[-1] if res else None)
    return out


def gust_authority(pack, h=0, dT=0):
    """tilting moment the motors can make in hover against the moment a side gust puts on the aircraft."""
    pk = PK[pack]; p = plane_json(pack); p['isa_dT'] = dT; ac = Aircraft(p); rho, a = set_air(ac, h, dT); Tmax, _, _ = max_thrust(ac, pk, 0, rho, a)
    Th = ac.m * G / 4; d = min(Tmax / 4 - Th, Th) * 0.8; avail = 2 * ac.arm * 2 * d; rows = []
    for V in (5, 8, 10, 12, 15):
        X, Y, Z, L, M, N = ac.air(0, 0, -V, 0, 0, 0, [Th] * 4)
        rows.append(dict(gust=V, moment_Nm=round(abs(M), 2), available_Nm=round(avail, 2), ratio=round(avail / max(abs(M), 1e-6), 1)))
    return rows


def motor_out(pack, h=0, dT=0):
    """one motor stopped in hover: a four-motor aircraft cannot hold level. What is left: the opposite motor idles, the other two
    carry the weight, and it comes down spinning. Thrust the two can make against the weight."""
    pk = PK[pack]; p = plane_json(pack); ac = Aircraft(p); rho, a = set_air(ac, h, dT); Tmax, _, _ = max_thrust(ac, pk, 0, rho, a)
    return dict(two_motor_thrust_over_weight=round(Tmax / 2 / (ac.m * G), 2), note='with two opposite motors it can still carry its weight if this is above 1, but it cannot stop the spin: the simulator flight shows what happens')


# ---------------------------------------------------------------------------- strength, vibration, heat
def drop(h=1.0, E=8e6):
    """flat drop from h metres onto hard ground on all four fin feet (ESTIMATE, linear spring model). The TPU boots are the springs."""
    fh = P['FinTipTE'] / 1000; A = .024 * (P['FinT'] + 5) / 1000; k = 4 * E * A / fh; kg = cad['packs']['liion']['mass_kg']; Ek = kg * G * h
    x = sqrt(2 * Ek / k); F = E * A / fh * x; arm = FOOT_R - .035; t_skin = .0005; c = FIN['root_c']
    Zs = 2 * t_skin * c ** 2 / 6; stress = F * arm / Zs                      # fin bending in its own plane, carried by the two glass skins
    bond = 2 * FIN['root_c'] * P['FinT'] / 1000 * 5e6                         # glued root: two faces, root length x fin thickness, 5 MPa
    return dict(drop_m=h, foot_mm=round(fh * 1000), E_MPa=E / 1e6, energy_J=round(Ek, 1), foot_squash_mm=round(x * 1000, 1), foot_squash_ok=x <= .55 * fh, peak_g=round(k * x / (kg * G)),
                fin_leg_N=round(F), fin_skin_stress_MPa=round(stress / 1e6), fin_skin_safety=round(200e6 / stress, 1), root_bond_N=round(bond), root_bond_safety=round(bond / F, 1))


def vibration():
    od, idd = P['SparOD'] / 1000, P['SparID'] / 1000; Isp = pi / 64 * (od ** 4 - idd ** 4); L = (P['PodOffset'] - P['SocketR0']) / 1000
    m_tip = sum(MT[n]['grams'] for n in ('Pod', 'Motor', 'Prop', 'MotorMount')) / 4000 + .3 * MT['Wing']['grams'] / 4000
    k_spar = 3 * 110e9 * Isp / L ** 3; th = P['WingT'] * CH; I_skin = 2 * CH * .6 * .0004 * (th / 2) ** 2; k_both = 3 * (110e9 * Isp + 20e9 * I_skin) / L ** 3
    f = lambda k: sqrt(k / m_tip) / 2 / pi
    ac = Aircraft(plane_json('liion')); d = ac.prop.d; lo, hi = 3, 25.0
    for _ in range(40):
        m = (lo + hi) / 2; o = d.at_volts(m, 0, 1.225, 340.3)
        if o['T'] < ac.m * G / 4: lo = m
        else: hi = m
    rpm_h = o['rpm']; rpm_f = d.at_volts(23.0, 0, 1.225, 340.3)['rpm']
    return dict(arm_mode_Hz_spar_only=round(f(k_spar)), arm_mode_Hz_with_skin=round(f(k_both)), tip_mass_g=round(m_tip * 1000), motor_Hz_hover_to_full=[round(rpm_h / 60), round(rpm_f / 60)],
                blade_pass_Hz=[round(3 * rpm_h / 60), round(3 * rpm_f / 60)], tip_speed_full_ms=round(pi * d.D * rpm_f / 60), note='wing bending modes sit well below the motor and blade frequencies')


def heat():
    skin40 = 40 + .95 * 1000 / 28
    return dict(black_skin_C_at_40C_in_sun=round(skin40), note='a room-temperature epoxy softens at 55 to 80 C: a black molded skin needs a post-cured resin good to 100 C or more, or a lighter colour')


if __name__ == '__main__':
    if '--fit' in sys.argv: fit(); sys.exit()
    O = dict(drag=DRAG, cfd_check=cfd_check(), mass=dict(liion_g=round(cad['packs']['liion']['mass_kg'] * 1000), lipo_g=round(cad['packs']['lipo']['mass_kg'] * 1000), table=MT))
    O['performance'] = [performance(pk, h, dT) for pk in ('liion', 'lipo') for h, dT in ((0, 0), (2500, 0), (3500, 20))]
    O['cold_hot'] = [performance(pk, 0, dT, cold=dT < 0) for pk in ('liion', 'lipo') for dT in (-20, 25)]
    O['sensitivity_top_speed'] = {f'drag x{c} prop_end {pe}': {pk: (performance(pk, cda_scale=c, prop_end=pe)['top'] or {}).get('kmh') for pk in ('liion', 'lipo')} for c in (.85, 1.0, 1.2) for pe in (1.1, 1.2, 1.3)}
    rho0 = PR.air(0)[0]; rho35 = PR.air(3500, 20)[0]
    O['tip_over'] = {pk: dict(sea_level=tip_over(pk, rho0), at_3500_hot=tip_over(pk, rho35), sea_level_10deg_slope=tip_over(pk, rho0, 10)) for pk in ('liion', 'lipo')}
    O['hover_wind'] = {f'{pk} {h} m +{dT}': hover_wind(pk, h, dT) for pk in ('liion', 'lipo') for h, dT in ((0, 0), (3500, 20))}
    O['gust_authority'] = {f'{pk} {h} m +{dT}': gust_authority(pk, h, dT) for pk in ('liion', 'lipo') for h, dT in ((0, 0), (3500, 20))}
    O['motor_out'] = {pk: motor_out(pk) for pk in ('liion', 'lipo')}
    O['drop'] = [drop(1.0), drop(0.5), drop(1.0, 4e6)]; O['vibration'] = vibration(); O['heat'] = heat()
    json.dump(O, open(os.path.join(OUT, 'study.json'), 'w'), indent=1)
    for pk in ('liion', 'lipo'): json.dump(plane_json(pk), open(os.path.join(OUT, f'guardian_plane_{pk}.json'), 'w'), indent=1)
    print('drag', {k: v for k, v in DRAG.items()})
    for r in O['cfd_check']: print('cfd', r)
    for r in O['performance'] + O['cold_hot']:
        print(f"{r['pack']:5s} {r['h']:5d} m {15 - r['h'] * .0065 + r['dT']:+5.1f} C cold={r['cold']!s:5s} kg {r['kg']} cg {r['cg_mm']} np {r['neutral_mm']} margin {r['margin_mm']} tw {r['tw']} ({r['tw_limit']}) "
              f"hover {r['hover_W']} W {r['hover_min']} min | top {r['top']} | wingborne {r['wingborne_kmh']} | best E {r['best_endurance']} | 100 {r['at_100']} | 120 {r['at_120']} | 150 {r['at_150']} | best range {r['best_range']}")
    print('top speed sensitivity', O['sensitivity_top_speed'])
    for k in ('tip_over', 'hover_wind', 'gust_authority', 'motor_out'):
        for a, b in O[k].items(): print(k, a, b)
    for d in O['drop']: print('drop', d)
    print(O['vibration']); print(O['heat'])
