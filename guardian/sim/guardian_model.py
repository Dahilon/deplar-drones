"""Guardian flight physics. ALL MODELLED, nothing measured.

The wings-and-body model (model.py) and the fin model (fin_model.py), changed for Guardian's layout:
  * propellers are PUSHERS at the back (bottom, standing) of the four pods, behind the wings. The wings sit in the
    propellers' inflow, not their outflow, so much less extra air reaches them in hover: plane key 'wash' (0.75 with propellers in front of the wings).
  * the four swept tail fins sit BETWEEN the wings (0, 90, 180, 270 degrees) so they stay out of the propeller discs.
    They carry the feet: the aircraft stands on the fin tips.
Plane file key 'guardian': true selects this model in physics.py.
"""
from math import cos, pi, sin
from fin_model import Aircraft as _Fins, G  # noqa: F401

FIN_ANG = (0, pi / 2, pi, 3 * pi / 2)


class Aircraft(_Fins):
    def __init__(s, p):
        super().__init__(p)
        s.fin_panels = [(cos(a), sin(a)) for a in FIN_ANG]
        fr = p['fins']['tip_r']; s.feet = [(-s.cg, fr * cos(a), fr * sin(a)) for a in FIN_ANG]

    def air(s, u, v, w, p, q, r, T):
        keep = s.fins; s.fins = None
        X, Y, Z, L, M, N = super().air(u, v, w, p, q, r, T)            # wings, body, pods (no fins)
        s.fins = keep
        if not s.fins: return X, Y, Z, L, M, N
        from math import atan2
        F = s.fins; x = s.xf
        for cy, cz in s.fin_panels:
            py, pz = F['r'] * cy, F['r'] * cz; ux = u + q * pz - r * py
            vy, vz = v + r * x - p * pz, w + p * py - q * x; vn = -vy * cz + vz * cy
            al = atan2(vn, ux) if abs(ux) + abs(vn) > 1e-6 else 0
            Fn = -.5 * s.rho * (ux * ux + vn * vn) * F['S'] * s.tailfin_cn(al, F)
            Fy, Fz = -Fn * cz, Fn * cy; Y += Fy; Z += Fz; L += py * Fz - pz * Fy; M += -x * Fz; N += x * Fy
        return X, Y, Z, L, M, N
