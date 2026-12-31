"""Tail-sitter flight physics. Used by the sizing script AND by the simulator, so both agree. ALL MODELLED, nothing measured.
Air density follows height; motor and propeller come from the maker's 6S bench table
(propulsion.py), two battery packs with their own sag, drag area fed from the CFD or the build-up.

Axes (aircraft): x = out of the nose, y = right wing side, z = out of the belly ("front" while it hovers).
Earth axes: north, east, down. Plain Python floats so one step is quick.
"""
import json, math, os, sys
from math import atan2, cos, exp, hypot, pi, radians, sin, sqrt
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE); G = 9.80665
from propulsion import Drive, PICK, air as atmosphere


class Prop:
    """the maker's table turned into thrust and torque at any airspeed, density and voltage. end = airspeed ratio / pitch ratio where thrust ends."""
    def __init__(s, name=PICK, end=1.20):
        d = s.d = Drive(name, end); s.D = d.D; s.kv = d.kv; s.i0 = d.i0; s.r = d.r; s.kt = d.kt; s.A = pi * s.D**2 / 4; s.rho, s.a = atmosphere(0)
        # watts out of the battery compared with volts x amps at the motor: fitted to EVERY row of the maker's table (part throttle costs more)
        s.lossy = []
        for a, th, _ in d.m['t']: o = d.for_thrust(th / 1000 * G, 0, 1.184, 346.); s.lossy.append((o['volts'], max(1.0, a * d.m['vt'] / (o['volts'] * o['I']))))
    def loss(s, vm):
        t = s.lossy
        if vm <= t[0][0]: return t[0][1]
        for (a, x), (b, y) in zip(t, t[1:]):
            if vm <= b: return x + (y - x) * (vm - a) / (b - a)
        return 1.0
    def loads(s, n, va):
        """thrust N, shaft torque Nm, at n rev/s and axial airspeed va."""
        n = max(n, 1); v = max(va, 0); T, Q, _ = s.d.loads(n, v, s.rho, s.a); x = v / (n * s.D) / s.d.j0
        if x > 1: T = -s.rho * n * n * s.D**4 * s.d.ct0 * 1.4 * (x - 1)                          # flown faster than its pitch it drags
        return T, Q
    def solve(s, volts, va):
        """steady speed for a motor voltage -> n, thrust, amps."""
        lo, hi = 1, 900
        for _ in range(40):
            n = (lo + hi) / 2; I = (volts - n * 60 / s.kv) / s.r - s.i0
            if I * s.kt > s.loads(n, va)[1]: lo = n
            else: hi = n
        return n, s.loads(n, va)[0], max(0, (volts - n * 60 / s.kv) / s.r)
    def for_thrust(s, T, va):
        lo, hi = 0, 26
        for _ in range(34):
            v = (lo + hi) / 2
            if s.solve(v, va)[1] < T: lo = v
            else: hi = v
        n, t, I = s.solve(v, va); return v, I


def fin_geometry(a):
    """a: root_c tip_c root_le tip_le motor_r pod_r body_r, all metres, heights from the ground. One panel."""
    b = a['motor_r'] - a['pod_r'] - a['body_r']; cr, ct = a['root_c'], a['tip_c']; S = (cr + ct) / 2 * b; mac = 2 / 3 * (cr * cr + cr * ct + ct * ct) / (cr + ct); f = (cr + 2 * ct) / (3 * (cr + ct))
    le = a['root_le'] - (a['root_le'] - a['tip_le']) * f; sweep = atan2((a['root_le'] - a['root_c'] / 2) - (a['tip_le'] - a['tip_c'] / 2), b)
    k = 1 + a['body_r'] / (a['motor_r'] - a['pod_r']); AR = (2 * b)**2 / (2 * S)
    cla = 2 * pi * AR / (2 + sqrt(4 + (AR / cos(sweep))**2 * 1.0))
    return dict(b=b, S=S, mac=mac, qc=le - .25 * mac, r=a['body_r'] + b * f, AR=AR, cla=cla, kbw=k * k, sweep=sweep, mid=le - .5 * mac)


class Aircraft:
    """p: geometry + mass. Heights in metres above the ground with the aircraft standing on its feet."""
    def __init__(s, p):
        s.p = p; s.prop = Prop(p.get('combo', PICK), p.get('prop_end', 1.20)); s.alt(p.get('home_alt', 0)); s.m = p['kg']; s.cg = p['cg']; s.I = p['I']; s.f = fin_geometry(p); s.R = p['body_r']; s.cda0 = p['cda0']
        e = p['motor_r'] * sqrt(.5); s.arm = e
        # copter X order: 1 front right, 2 back left, 3 front left, 4 back right. front = belly (+z), right = +y
        s.mot = [(e, e, -1), (-e, -e, -1), (-e, e, 1), (e, -e, 1)]                      # y, z, reaction torque sign about x
        s.cant = radians(p.get('cant', 0)); s.xm = p['prop_z'] - s.cg
        s.x4 = s.f['qc'] - s.cg; s.x5 = s.f['mid'] - s.cg
        s.panels = [(cos(a), sin(a)) for a in (pi / 4, 3 * pi / 4, 5 * pi / 4, 7 * pi / 4)]
        L = p['nose_z'] - p['tail_z']; s.L = L; s.Ab = pi * s.R**2; s.Sside = 2 * s.R * L * .86; s.xb = (p['nose_z'] + p['tail_z']) / 2 - s.cg
        s.xn, s.xt = p['nose_z'] - .085 - s.cg, p['tail_z'] + p.get('tail_cp', .075) - s.cg
        s.tail_lift = p.get('tail_lift', 1.0)          # plain tail cone = 1 (pulls against the nose). A flared skirt = -2((Rs/R)^2 - 1) (Barrowman: pushes with the nose, behind the CG, so it steadies)
        s.feet = [(-s.cg, p['foot_r'] * cos(a), p['foot_r'] * sin(a)) for a in (pi / 4, 3 * pi / 4, 5 * pi / 4, 7 * pi / 4)]
        s.suction = p.get('suction', .55); s.nose_lift = p.get('nose_lift', 1.9); s.skin, s.fixed, s.rex = p.get('cda_skin'), p.get('cda_fixed', 0), p.get('cda_exp', 0); s.stall = radians(p.get('stall', 16)); s.wash = p.get('wash', .75); s.misalign = [radians(x) for x in p.get('misalign', (0, 0, 0, 0))]

    def alt(s, h):
        """put the aircraft at h metres above sea level."""
        s.rho, s.prop.a = atmosphere(h); s.prop.rho = s.rho; s.h = h

    def fin_cn(s, al):
        """force coefficient square to the fin, all angles: thin-fin lift, fading into flat-plate after the stall."""
        sg = 1 if al >= 0 else -1; a = abs(al); a = pi - a if a > pi / 2 else a
        lin = s.f['cla'] * s.f['kbw'] * sin(a) * cos(a); flat = 1.25 * sin(a); w = 1 / (1 + exp((a - s.stall) / radians(1.6)))
        return sg * (lin * w + flat * (1 - w))

    def air(s, u, v, w, p, q, r, T):
        """air forces and moments about the CG. u v w = velocity of the aircraft through the air, p q r turn rates, T = list of four thrusts."""
        X = Y = Z = L = M = N = 0.0; V = sqrt(u * u + v * v + w * w); S = s.f['S']; rf = s.f['r']
        for i, (cy, cz) in enumerate(s.panels):
            py, pz = rf * cy, rf * cz; Ti = T[(0, 3, 1, 2)[i]] if len(T) == 4 else 0             # pod at this fin's tip
            A = s.prop.A; vi = -max(u, 0) / 2 + sqrt(max(u, 0)**2 / 4 + max(Ti, 0) / (2 * s.rho * A)); ux = u + s.wash * 1.8 * vi + q * pz - r * py
            x = s.x4; vy, vz = v + r * x - p * pz, w + p * py - q * x
            # unit vector square to the fin: (0, -cz, cy)
            vn = -vy * cz + vz * cy; al = atan2(vn, ux) + s.misalign[i] if abs(ux) + abs(vn) > 1e-6 else 0
            qd = .5 * s.rho * (ux * ux + vn * vn); cn = s.fin_cn(al); Fn = -qd * S * cn
            at = min(1, abs(al) / s.stall / 2); xf = s.x4 + (s.x5 - s.x4) * at                                   # lift centre walks back toward mid-chord after the stall
            Fy, Fz = -Fn * cz, Fn * cy; Y += Fy; Z += Fz; L += py * Fz - pz * Fy; M += -xf * Fz; N += xf * Fy
            X -= qd * S * (.012 + .0)                                                                           # skin drag of the two faces
            X += .5 * Fn * -vn / max(V, 1) * 0 + (abs(Fn) * sin(min(abs(al), s.stall)) * s.suction if abs(al) < s.stall and ux > 0 else 0)  # part of the leading-edge suction (the rest is induced drag)
        # body: lift of nose and tail, plus side-on drag
        vt = hypot(v, w)
        if vt > 1e-6:
            qn = .5 * s.rho * abs(u) * (1 if u > 0 else -1)
            for x, k in ((s.xn, s.nose_lift), (s.xt, -s.tail_lift)):
                vy, vz = v + r * x, w - q * x; fy, fz = -qn * s.Ab * k * vy, -qn * s.Ab * k * vz; Y += fy; Z += fz; M += -x * fz; N += x * fy
        for x, a in ((s.xb + .2 * s.L, .3), (s.xb, .4), (s.xb - .2 * s.L, .3)):
            vy, vz = v + r * x, w - q * x; c = hypot(vy, vz); k = -.5 * s.rho * s.Sside * a * (1.1 if c * 2 * s.R < 4.4 else .75) * c; fy, fz = k * vy, k * vz; Y += fy; Z += fz; M += -x * fz; N += x * fy
        # four pods side-on, and propellers pushed sideways
        Td = sum(max(0, t) for t in T)
        for x, k in ((s.xm - .10, .5 * s.rho * 4 * .040 * .19 * .7 * vt), (s.xm, s.rho * abs(u) * .5 * 4 * s.prop.A * .12 + .015 * Td)):
            vy, vz = v + r * x, w - q * x; fy, fz = -k * vy, -k * vz; Y += fy; Z += fz; M += -x * fz; N += x * fy
        cd = s.fixed + s.skin * (max(s.rho * abs(u), 12) / 40.83)**s.rex if s.skin else s.cda0                          # CFD: skin drag falls a little with speed (40.83 = 120 km/h at sea level)
        X -= .5 * s.rho * (cd - 4 * S * .012) * u * abs(u) if u > 0 else .5 * s.rho * .02 * u * abs(u)
        L -= .0004 * p * (1 + V)
        return X, Y, Z, L, M, N

    def thrust(s, n, u):
        """forces and moments from the four motors at n rev/s."""
        X = L = M = N = Y = Z = 0; Ts = []
        for (y, z, sg), ni in zip(s.mot, n):
            T, Q = s.prop.loads(ni, u); Ts.append(T); t = T * sin(s.cant) * sg; R = s.p['motor_r']; fy, fz = -z / R * t, y / R * t; tx = T * cos(s.cant)
            X += tx; Y += fy; Z += fz; L += sg * Q + R * t; M += z * tx - s.xm * fz; N += -y * tx + s.xm * fy
        return X, Y, Z, L, M, N, Ts

    def trim(s, v):
        """level flight at v m/s -> nose angle deg, total thrust, front/back split, watts. None if it cannot."""
        best = None
        for i in range(1, 800):
            a = radians(i / 10); u, w = v * cos(a), v * sin(a); Tt = s.m * G * .3
            for _ in range(6):
                X, _, Z, _, M, _ = s.air(u, 0, w, 0, 0, 0, [Tt / 4] * 4); Tt = max(0, -(X * cos(a) + Z * sin(a)) / cos(a))          # along the flight path
            up = -(Z * cos(a) - X * sin(a)) + Tt * sin(a)
            if up >= s.m * G:
                d = -M / (2 * s.arm)                                           # belly pair minus back pair, per motor pair: M = arm*(T_belly - T_back)
                tb, tk = Tt / 4 + d / 2, Tt / 4 - d / 2; W = 0; ok = min(tb, tk) > 0
                for t in (tb, tk): vm, I = s.prop.for_thrust(max(t, .01), u); W += 2 * vm * I * s.prop.loss(vm)
                return dict(v=v, deg=i / 10, T=Tt, belly=tb, back=tk, ok=ok, W=W + s.p['avionics_w'], M=M)
        return None

    def neutral(s, v=30):
        """height where extra lift acts (small angles), engine idle."""
        a, b = radians(2), radians(4); Fa = s.air(v * cos(a), 0, v * sin(a), 0, 0, 0, [1] * 4); Fb = s.air(v * cos(b), 0, v * sin(b), 0, 0, 0, [1] * 4)
        return s.cg - (Fb[4] - Fa[4]) / (Fb[2] - Fa[2])


def load(path=None): return Aircraft(json.load(open(path or os.path.join(HERE, 'tailsitter.json'))))
