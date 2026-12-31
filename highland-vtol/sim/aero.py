"""Wing + tail aerodynamics with AeroSandbox (vortex lattice + NeuralFoil). MODELLED. -> sim/aero.json
   python3 sim/aero.py [balance point in mm behind the wing nose, default 104]"""
import sys, os, json, numpy as np, warnings; warnings.filterwarnings('ignore')
H = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, H); from design import *
import aerosandbox as asb
af = asb.Airfoil('naca4415'); sy = asb.Airfoil('naca0010'); mm = 1e-3; S, mac, xl = area_mac()
def plane(xcg, inc=INC_ST, elev=0.):
    W = asb.Wing('wing', symmetric=True, xsecs=[asb.WingXSec([xle(y)*mm, y*mm, 0], chord(y)*mm, 0, af) for y in (0, YC, SPAN/2)])
    cs = lambda: [asb.ControlSurface('elev', symmetric=True, deflection=elev, hinge_point=1-ELE_C)]
    H_ = asb.Wing('stab', symmetric=True, xsecs=[asb.WingXSec([X_ST*mm, y*mm, Z_ST*mm], C_ST*mm, inc, sy, control_surfaces=cs()) for y in (0, B_ST/2)])
    F = asb.Wing('fins', symmetric=True, xsecs=[asb.WingXSec([X_FIN*mm, YB*mm, ZB*mm], FIN_C0*mm, 0, sy), asb.WingXSec([(X_FIN+FIN_C0-FIN_C1)*mm, YB*mm, (ZB+FIN_H)*mm], FIN_C1*mm, 0, sy)])
    return asb.Airplane('v', xyz_ref=[xcg*mm, 0, Z_TH*0], wings=[W, H_, F], s_ref=S*1e-6, c_ref=mac*mm, b_ref=SPAN*mm)
atm = asb.Atmosphere(altitude=ALT, temperature_deviation=T_C+273.15-asb.Atmosphere(altitude=ALT).temperature())
def run(a, xcg, V=20., b=0., inc=INC_ST, elev=0., vlm=True):
    op = asb.OperatingPoint(atm, velocity=V, alpha=a, beta=b)
    if vlm: r = asb.VortexLatticeMethod(plane(xcg, inc, elev), op, spanwise_resolution=8, chordwise_resolution=6).run()
    else: r = asb.AeroBuildup(plane(xcg, inc, elev), op).run()
    return {k: float(np.ravel(r[k])[0]) for k in ('CL', 'CD', 'Cm', 'Cl', 'Cn', 'CY')}
if __name__ == '__main__':
    x0 = 100.; a, b = run(1, x0), run(4, x0); cla = (b['CL']-a['CL'])/3; xn = x0-(b['Cm']-a['Cm'])/(b['CL']-a['CL'])*mac
    out = dict(rho=RHO, S_m2=S*1e-6, mac=mac, mac_x=xl, AR=SPAN**2/S, CLa_per_deg=cla, neutral_x=xn, cg_for_margin={m: xn-m/100*mac for m in (8, 10, 15, 20)})
    print(json.dumps(out, indent=1))
    xcg = 104. if len(sys.argv) < 2 else float(sys.argv[1]); out['cg_used'] = xcg
    # tail setting that trims hands-off at the cruise lift
    for inc in (-4., -3., -2., -1., 0.):
        c0, c1 = run(0, xcg, inc=inc), run(6, xcg, inc=inc); print('tail', inc, 'hands-off CL %.2f' % float(np.interp(0, [c1['Cm'], c0['Cm']], [c1['CL'], c0['CL']])), {k: round(v, 3) for k, v in c0.items()})
    e0, e1 = run(3, xcg), run(3, xcg, elev=5); out['Cm_per_deg_elevator'] = (e1['Cm']-e0['Cm'])/5
    s0 = run(3, xcg, b=4); out['Cn_beta_per_deg'] = s0['Cn']/4; out['Cl_beta_per_deg'] = s0['Cl']/4
    pol = []
    for V in (15., 20.):
        for al in np.arange(-2, 15, 1.):
            r = run(al, xcg, V, vlm=False); pol.append([V, al, r['CL'], r['CD'], r['Cm']])
    out['polar_wing_tail'] = pol; W = [asb.Airfoil('naca4415').get_aero_from_neuralfoil(alpha=np.arange(0, 19.), Re=RHO*15*mac*mm/MU)]
    out['foil_CLmax_Re'] = [float(RHO*15*mac*mm/MU), float(np.max(W[0]['CL']))]
    json.dump(out, open(H+'/sim/aero.json', 'w'), indent=1)
    print({k: v for k, v in out.items() if k not in ('polar_wing_tail',)}); [print([round(q, 3) for q in p]) for p in pol[::2]]
