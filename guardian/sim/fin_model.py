"""Tail fins for the flight model: the wings-and-body model (model.py, unchanged) plus four swept fins at the very bottom. ALL MODELLED.

The fins keep the aircraft steady in fast flight. guardian_model.py turns them so they sit between the wings. Each fin is a low-aspect-ratio panel that works like the wings: lift while the flow is
nearly along it, flat-plate push when the wind hits it side-on (hover in a side wind). No propeller wash reaches them.
Their skin drag is inside cda0 (the plane file), so only their normal force is added here.

Plane file key 'fins': dict(root_c, tip_c, root_le, tip_le, tip_r) in metres, heights from the ground, tip_r from the axis.
"""
from math import atan2, cos, exp, pi, radians, sin, sqrt
from model import Aircraft as _Base, G  # noqa: F401  (G re-exported for physics.py)
from propulsion import air as _air


def fin_shape(f, body_r):
    b = f['tip_r'] - body_r; cr, ct = f['root_c'], f['tip_c']; S = (cr + ct) / 2 * b
    mac = 2 / 3 * (cr * cr + cr * ct + ct * ct) / (cr + ct); k = (cr + 2 * ct) / (3 * (cr + ct))
    le = f['root_le'] - (f['root_le'] - f['tip_le']) * k                                  # leading edge height at the mean chord
    sweep = atan2((f['root_le'] - cr / 2) - (f['tip_le'] - ct / 2), b)
    AR = (2 * b) ** 2 / (2 * S); cla = 2 * pi * AR / (2 + sqrt(4 + (AR / cos(sweep)) ** 2))
    kbw = (1 + body_r / (b + body_r)) ** 2 / 1.6                                          # body carry-over, smaller than for the wings (Barrowman K_fb about 1.4)
    return dict(S=S, mac=mac, qc=le - .25 * mac, r=body_r + b * k, AR=AR, cla=cla, kbw=kbw, sweep=sweep)


class Aircraft(_Base):
    def alt(s, h):
        """h metres above sea level; plane key 'isa_dT' = degrees warmer than the standard atmosphere (e.g. 3,500 m +20 C)."""
        s.rho, s.prop.a = _air(h, s.p.get('isa_dT', 0) if hasattr(s, 'p') else 0); s.prop.rho = s.rho; s.h = h

    def __init__(s, p):
        super().__init__(p)
        s.fins = fin_shape(p['fins'], p['fins'].get('root_r', s.R)) if p.get('fins') else None          # root_r: the body is narrower at the tail
        if s.fins: s.xf = s.fins['qc'] - s.cg; s.fstall = radians(p['fins'].get('stall', 24))

    def tailfin_cn(s, al, F):
        sg = 1 if al >= 0 else -1; a = abs(al); a = pi - a if a > pi / 2 else a
        lin = F['cla'] * F['kbw'] * sin(a) * cos(a); flat = 1.25 * sin(a); w = 1 / (1 + exp((a - s.fstall) / radians(2.5)))
        return sg * (lin * w + flat * (1 - w))

    def air(s, u, v, w, p, q, r, T):
        X, Y, Z, L, M, N = super().air(u, v, w, p, q, r, T)
        if not s.fins: return X, Y, Z, L, M, N
        F = s.fins; x = s.xf
        for cy, cz in s.panels:
            py, pz = F['r'] * cy, F['r'] * cz; ux = u + q * pz - r * py
            vy, vz = v + r * x - p * pz, w + p * py - q * x; vn = -vy * cz + vz * cy
            al = atan2(vn, ux) if abs(ux) + abs(vn) > 1e-6 else 0
            Fn = -.5 * s.rho * (ux * ux + vn * vn) * F['S'] * s.tailfin_cn(al, F)
            Fy, Fz = -Fn * cz, Fn * cy; Y += Fy; Z += Fz; L += py * Fz - pz * Fy; M += -x * Fz; N += x * Fy
        return X, Y, Z, L, M, N
