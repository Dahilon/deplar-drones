#!/usr/bin/env python3
"""Design study for the printable tail-sitter. EVERYTHING HERE IS CALCULATED, nothing is measured.

    python3 sim/study.py [../cad/model.json]      -> sim/results/study.json and printed tables

Flight model: model.py, propulsion.py. Mass, balance point and inertia come from the Fusion model (cad/model.json, written by
tools/export.py). Motor + propeller: the maker's 6S table (propulsion.py). The aircraft flies "X" style: in cruise the
four wings sit at 45 degrees to the horizon, which is how model.py lays out the fins.
"""
import json, math, os, sys, copy
from math import pi, sqrt, sin, cos, atan2, radians, degrees
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import propulsion as PR
from model import Aircraft, G

CAD = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, '..', 'cad', 'model.json')
OUT = os.path.join(HERE, 'results'); os.makedirs(OUT, exist_ok=True)
cad = json.load(open(CAD)); P = cad['params']

PACK = dict(full=24.6, mid=21.6, low=19.2, r=0.048, amps=80)     # 6S2P Molicel P50B
WH, USE = 216.0, 0.85                                             # 10 Ah x 21.6 V, land with 15 % left
AVIONICS_W = 15                                                   # flight controller, GPS, radios, camera, video (no AI computer)


def foot_r():
    """what it stands on: the pod tips when they reach the ground (v4 on), else the skirt rim. Metres."""
    pod_tip = P['PodBottomZ'] - P['PodConeL']
    return P['PodOffset'] / 1000 if pod_tip <= 1 else P['SkirtBaseD'] / 2000


def plane_json(over=None):
    """Our aircraft in model.py's terms (metres, heights from the ground)."""
    o = dict(over or {})
    kg = o.pop('kg', cad['mass_kg']); cg = o.pop('cg', cad['cg_mm'][2] / 1000)
    Iz, Ix, Iy = cad['inertia_kgm2_about_cg'][2], cad['inertia_kgm2_about_cg'][0], cad['inertia_kgm2_about_cg'][1]
    p = dict(pack='liion', combo=PR.PICK, prop_end=1.2, kg=kg, cg=cg, I=[Iz, Ix, Iy],
             motor_r=P['PodOffset'] / 1000, pod_r=P['PodD'] / 2000, body_r=P['BodyD'] / 2000,
             root_c=P['WingChord'] / 1000, tip_c=P['WingChord'] / 1000, root_le=P['WingLE_Z'] / 1000, tip_le=P['WingLE_Z'] / 1000,
             prop_z=P['PropZ'] / 1000, nose_z=P['Height'] / 1000, tail_z=0.0, foot_r=foot_r(),
             tail_lift=-2 * ((P['SkirtBaseD'] / P['BodyD']) ** 2 - 1), tail_cp=P['SkirtH'] / 2000,   # flared skirt lifts WITH the nose (Barrowman): stabilising
             cda0=0.0104, suction=0.495, nose_lift=3.126, avionics_w=AVIONICS_W, batt_mah=10000.0, batt=dict(PACK), rotor_j=6.5e-5)
    p.update(o); return p


def set_air(ac, h, dT=0):
    rho, a = PR.air(h, dT); ac.rho = rho; ac.prop.rho = rho; ac.prop.a = a; return rho


def hover(ac, rho):
    d = ac.prop.d; w = d.hover_w(ac.m * G * 1.05 / 4, rho)
    return None if w is None else 4 * w + AVIONICS_W


def max_thrust(ac, rho, v=0):
    """four motors at the pack's 80 A limit (or the propeller's own limit), at airspeed v."""
    d = ac.prop.d; a = ac.prop.a; I = PACK['amps']; V = PACK['mid'] - I * PACK['r']
    o = d.at_volts(PACK['mid'], v, rho, a)
    if 4 * o['I'] <= I:
        for _ in range(10): o = d.at_volts(PACK['mid'] - 4 * o['I'] * PACK['r'], v, rho, a)
        return 4 * o['T'], 4 * o['I']
    lo, hi = 3, PACK['mid']
    for _ in range(40):
        mid = (lo + hi) / 2; o = d.at_volts(mid, v, rho, a)
        if 4 * o['I'] * mid < I * V: lo = mid
        else: hi = mid
    return 4 * o['T'], 4 * o['I']


def cruise(ac):
    rows = []
    for v in range(14, 70):
        t = ac.trim(v)
        if t and t['ok']: rows.append(dict(kmh=round(v * 3.6), deg=t['deg'], W=round(t['W']), T=t['T']))
    return rows


def top_speed(ac, rho):
    best = None
    for v in range(14, 90):
        t = ac.trim(v)
        if not t or not t['ok']: continue
        Tmax, _ = max_thrust(ac, rho, v)
        if Tmax >= t['T'] * 1.0: best = round(v * 3.6)
    return best


def climb(ac, rho):
    Tmax, _ = max_thrust(ac, rho, 0); best = 0
    for i in range(0, 80):
        v = i / 2; T, _ = max_thrust(ac, rho, v); D = 0.5 * rho * v * v * (pi * ac.R ** 2 * 0.6 + 4 * 0.04 * 0.012 * 0)   # nose-first, wings edge-on
        if T >= ac.m * G + D: best = v
    return best


def performance(over=None, h=2400, dT=0):
    ac = Aircraft(plane_json(over)); rho = set_air(ac, h, dT)
    H = hover(ac, rho); Tmax, _ = max_thrust(ac, rho)
    top = top_speed(ac, rho)
    rows = [r for r in cruise(ac) if top and r['kmh'] <= top]; E = WH * USE
    endu = min(rows, key=lambda r: r['W']) if rows else None
    rng = max(rows, key=lambda r: r['kmh'] / r['W']) if rows else None
    at = lambda k: min(rows, key=lambda r: abs(r['kmh'] - k)) if rows else None
    c100 = at(100)
    wingborne = [r for r in rows if r['deg'] <= 12]
    return dict(h=h, dT=dT, rho=round(rho, 3), kg=round(ac.m, 3),
                tw=round(Tmax / (ac.m * G), 2), hover_W=round(H) if H else None, hover_min=round(E / H * 60, 1) if H else None,
                best_endurance=dict(kmh=endu['kmh'], W=endu['W'], min=round(E / endu['W'] * 60, 1), deg=endu['deg']) if endu else None,
                best_range=dict(kmh=rng['kmh'], W=rng['W'], km=round(E / rng['W'] * rng['kmh'], 1)) if rng else None,
                at_100=dict(W=c100['W'], min=round(E / c100['W'] * 60, 1), deg=c100['deg']) if c100 else None,
                wingborne_from_kmh=wingborne[0]['kmh'] if wingborne else None,
                top_kmh=top, climb_ms=climb(ac, rho), neutral_mm=round(ac.neutral() * 1000, 1),
                margin_mm=round((ac.cg - ac.neutral()) * 1000, 1), cg_mm=round(ac.cg * 1000, 1))


def with_payload(g, over=None):
    """payload cartridge changed from the 250 g in the CAD model to g grams, at the bay's middle."""
    zp = (P['BayZ0'] + P['BayH'] / 2) / 1000; m0, c0 = cad['mass_kg'], cad['cg_mm'][2] / 1000
    m = m0 + (g - 250) / 1000; c = (m0 * c0 + (g - 250) / 1000 * zp) / m
    o = dict(over or {}); o.update(kg=m, cg=c); return o


# ---------------------------------------------------------------------------- wind
def side_areas():
    """area x drag coefficient seen by a side wind, and its height (m), with the aircraft standing or hovering nose up."""
    L, R = P['Height'] / 1000, P['BodyD'] / 2000
    parts = [(2 * R * (P['NoseStartZ'] - P['SkirtH']) / 1000 * 0.9, (P['SkirtH'] + P['NoseStartZ']) / 2000),       # cylinder
             (2 * R * (P['Height'] - P['NoseStartZ']) / 1000 * 0.6 * 0.7, (P['NoseStartZ'] + 60) / 1000),           # ogive
             ((P['SkirtBaseD'] + P['BodyD']) / 2000 * P['SkirtH'] / 1000 * 0.9, P['SkirtH'] / 2600),                  # skirt
             (2 * P['WingChord'] / 1000 * (P['PodOffset'] - P['BodyD'] / 2 - P['PodD'] / 2) / 1000 * 1.17, (P['WingLE_Z'] - P['WingChord'] / 2) / 1000),  # two wings face-on
             (4 * P['PodD'] / 1000 * (P['PodTopZ'] - P['PodBottomZ'] + P['PodConeL'] / 2) / 1000 * 0.8, (P['PodTopZ'] + P['PodBottomZ']) / 2000)]
    cda = sum(a for a, _ in parts); zcp = sum(a * z for a, z in parts) / cda
    return cda, zcp


def tip_over_wind(kg, rho):
    """steady side wind that tips the aircraft over its skirt edge while standing (props stopped)."""
    cda, zcp = side_areas(); r = foot_r()
    F = kg * G * r / zcp; return sqrt(2 * F / (rho * cda)), cda, zcp


def hover_wind(over=None, h=2400, dT=0, wind_dirs=(0, 45)):
    """steady wind it can hold position in while hovering. Lean found by force balance in model.py's air model."""
    out = {}
    for wd in wind_dirs:
        res = []
        for V in [x * 0.5 for x in range(0, 41)]:
            ac = Aircraft(plane_json(over)); rho = set_air(ac, h, dT); Tmax, _ = max_thrust(ac, rho)
            ok = None
            cy, cz = sin(radians(wd)), cos(radians(wd)); mg = ac.m * G
            for i in range(0, 700):
                th = radians(i / 10)                                   # nose leans into the wind by th
                u, sv = V * sin(th), -V * cos(th)                      # aircraft velocity through the air, body axes
                X, Y, Z, Lm, M, N = ac.air(u, sv * cy, sv * cz, 0, 0, 0, [mg / 4] * 4)
                Fs = Y * cy + Z * cz                                   # side force, + = downwind
                if Fs <= mg * sin(th) + 1e-9:
                    T = (mg - Fs * sin(th)) / cos(th) - X
                    ok = dict(V=V, lean=round(i / 10, 1), T_over_W=round(T / mg, 2), thrust_left=round(Tmax / T, 2), moment_Nm=round(M, 2)); break
            if not ok or ok['lean'] > 35 or ok['thrust_left'] < 1.3: break
            res.append(ok)
        out[f'wind at {wd} deg to a wing'] = res
    return out


def control_authority(over=None, h=2400, dT=0):
    """pitch/roll moment the motors can make in hover against the gust moment on the aircraft (model.py air moments)."""
    ac = Aircraft(plane_json(over)); rho = set_air(ac, h, dT); Tmax, _ = max_thrust(ac, rho)
    Th = ac.m * G / 4; d = min(Tmax / 4 - Th, Th) * 0.8                       # keep 20 % for height control
    avail = 2 * ac.arm * 2 * d                                                  # X layout: two motors up, two down, arm = r / sqrt 2
    rows = []
    for V in (3, 5, 8, 10, 12, 15):
        X, Y, Z, L, M, N = ac.air(0, 0, -V, 0, 0, 0, [Th] * 4)
        rows.append(dict(gust=V, moment_Nm=round(abs(M), 2), available_Nm=round(avail, 2), ratio=round(avail / max(abs(M), 1e-6), 1)))
    return rows


# ---------------------------------------------------------------------------- strength, heat
def structure():
    E_cf, s_cf = 110e9, 600e6                                                   # rolled carbon tube, conservative
    od, idd = P['SparOD'] / 1000, P['SparID'] / 1000
    I = pi / 64 * (od ** 4 - idd ** 4); c = od / 2
    L = (P['PodOffset'] - P['BodyD'] / 2) / 1000
    Tmax = 2.994 * G                                                            # one motor at full throttle, sea level
    # in-plane (thrust is along the chord): the printed wing is 120 mm deep, the spar alone is the worst case
    s_thrust_spar_only = Tmax * L * c / I
    # out-of-plane: motor torque reaction (0.51 N m at full throttle) + 3 g side load of the pod and motor on landing
    m_tip = (77.4 + 10.7 + 36) / 1000
    M_side = 0.51 + 3 * G * m_tip * L
    E_asa = 2.0e9; t_skin = 0.9e-3; ch = P['WingChord'] / 1000; h = 0.10 * ch * 0.75
    I_skin = 2 * ch * 0.6 * t_skin * (h / 2) ** 2
    EI = E_cf * I + E_asa * I_skin
    s_side = M_side * c / I * (E_cf * I / EI)
    k = 3 * EI / L ** 3; f = sqrt(k / m_tip) / (2 * pi)
    return dict(spar_stress_full_thrust_MPa=round(s_thrust_spar_only / 1e6), spar_strength_MPa=s_cf / 1e6,
                spar_safety_full_thrust=round(s_cf / s_thrust_spar_only, 1),
                side_load_3g_stress_MPa=round(s_side / 1e6), side_safety=round(s_cf / s_side, 1),
                wing_bending_freq_Hz=round(f), motor_hover_Hz=round(9000 / 60), note='spar alone carries thrust here; the printed wing adds a lot in-plane')


def heat():
    """black printed skin in full sun, light wind: surface temperature = air + absorbed sun / (convection + radiation)."""
    rows = []
    for colour, alpha in (('black', 0.95), ('grey', 0.7), ('white', 0.3)):
        dT = alpha * 1000 / 28
        rows.append(dict(colour=colour, skin_C_at_40C_air=round(40 + dT)))
    mats = dict(PETG_CF=70, PETG=72, ASA=94, ASA_CF=100, PA12_CF=150)
    return dict(skin=rows, softens_C=mats)


if __name__ == '__main__':
    R = {}
    R['performance'] = [performance(h=h, dT=dT) for h, dT in ((0, 0), (2400, 0), (2400, 15), (3500, 0), (3500, 20))]
    R['payload'] = [dict(payload_g=g, **performance(with_payload(g), h=2400)) for g in (0, 250, 500)]
    rho = PR.air(2400)[0]
    v, cda, zcp = tip_over_wind(cad['mass_kg'], rho)
    R['standing_tip_over'] = dict(wind_ms=round(v, 1), side_CdA=round(cda, 4), cp_height_mm=round(zcp * 1000), note='props off, on open ground at 2,400 m; inside the cradle it is sheltered')
    R['hover_wind_2400'] = hover_wind(h=2400)
    R['hover_wind_3500_hot'] = hover_wind(h=3500, dT=20)
    R['gust_authority_3500_hot'] = control_authority(h=3500, dT=20)
    R['structure'] = structure(); R['heat'] = heat()
    json.dump(R, open(os.path.join(OUT, 'study.json'), 'w'), indent=1)
    for r in R['performance']: print(r)
    for r in R['payload']: print('payload', r['payload_g'], 'g -> margin', r['margin_mm'], 'mm, hover', r['hover_min'], 'min, kg', r['kg'])
    print('tip over', R['standing_tip_over'])
    for k, v in R['hover_wind_2400'].items(): print('hover wind 2400', k, v[-1] if v else None)
    for k, v in R['hover_wind_3500_hot'].items(): print('hover wind 3500 hot', k, v[-1] if v else None)
    print(R['gust_authority_3500_hot']); print(R['structure']); print(R['heat'])
