#!/usr/bin/env python3
"""Highland VTOL v1: builds every part from design.py, weighs it, checks overlaps, writes CAD files.
   python3 build.py        -> cad/model.json (weights, balance, overlaps)
   python3 build.py -x     -> also cad/highland_vtol_v1.step, cad/body_plug.step, cad/step/*.step, cad/stl/*.stl
   -q skips the overlap check, -w sweeps the propellers against every part, -n writes nothing
MODELLED: nothing here has been built or flown. Mass of bought parts: see `why` in each add()."""
import sys, os, json, time, math, numpy as np, cadquery as cq
from concurrent.futures import ThreadPoolExecutor
H = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, H); from design import *
V = cq.Vector; t0 = time.time(); PARTS = []
RHO_M = dict(eps=2.0e-5, ply=6.5e-4, alu=2.70e-3, asa=1.07e-3, glass=1.70e-3, steel=7.85e-3, rubber=1.15e-3, alu_strip=2.70e-3)
SKIN_W, SKIN_T = 4.0e-4, 2.2e-4         # g/mm2 of finished skin: wing 2 x 100 g/m2 glass + epoxy, tail 1 x 100 g/m2
def meshprops(s):                                        # volume and centre from a fine mesh: the CAD kernel's own figures are up to 23 % off on airfoil shapes
    v, f = s.tessellate(.08, .12); v = np.array([p.toTuple() for p in v]); t = v[np.array(f)]; o = v.mean(0); t = t-o; q = np.einsum('ij,ij->i', t[:, 0], np.cross(t[:, 1], t[:, 2]))/6; return abs(q.sum()), tuple((q[:, None]*t.sum(1)/4).sum(0)/q.sum()+o), np.ptp(v, axis=0)
def per(c, sym=False): q = foil(c, 0., m=0. if sym else M, t=TT if sym else T); return float(np.linalg.norm(np.diff(q, axis=0), axis=1).sum())
def add(name, s, mat, src, grp, mass=None, skin=0., fill=1., n=1, why='', col=None):
    s = s.val() if isinstance(s, cq.Workplane) else s; vol, cen_, ext_ = meshprops(s)
    m = mass if mass is not None else vol*RHO_M[mat]*fill+skin
    PARTS.append(dict(name=name, s=s, mat=mat, src=src, grp=grp, mass=m, vol=vol, why=why, col=col, c=cen_, ext=ext_)); return s
def mir(s): return s.mirror('XZ')
def add2(name, s, *a, **k):
    s = s.val() if isinstance(s, cq.Workplane) else s; add(name+'_R', s, *a, **k); add(name+'_L', mir(s), *a, **k)
def box(x0, x1, y0, y1, z0, z1): return cq.Solid.makeBox(x1-x0, y1-y0, z1-z0, V(x0, y0, z0))
def cyl(r, h, p, d): return cq.Solid.makeCylinder(r, h, V(*p), V(*d))
def wire(pts):                                          # smooth airfoil loop + the flat tail edge
    v = [V(*p) for p in pts]; return cq.Wire.assembleEdges([cq.Edge.makeSpline(v), cq.Edge.makeLine(v[-1], v[0])])
def loft(ws, ruled=True): return cq.Solid.makeLoft(ws, ruled)
def wfoil(y, c=None, x0=None, dz=0.):
    c = chord(y) if c is None else c; x0 = xle(y) if x0 is None else x0; return wire([(a, y, b+dz) for a, b in foil(c, x0)])
def wing(y0, y1, dz=0.): return loft([wfoil(y0, dz=dz), wfoil(y1, dz=dz)])
def side_area(s, y0, y1): return s.Area()-sum(f.Area() for f in s.Faces() if abs(abs(f.normalAt().y)-1) < 1e-3)
def tube(d, t, L, p, dr): return cyl(d/2, L, p, dr).cut(cyl(d/2-t, L+2, tuple(np.array(p)-np.array(dr)), dr))
def zlow(x, y=0.): p = foil(chord(y), xle(y)); k = len(p)//2; return float(np.interp(x, p[k:, 0], p[k:, 1]))
def zup(x, y=0.): p = foil(chord(y), xle(y)); k = len(p)//2; return float(np.interp(x, p[k::-1, 0], p[k::-1, 1]))
BOLT_X = (60., 268.); BOLT_Y = 45.; SAD_X = (55., 250.); CH_X = 172.
# ================================================================= tubes
print('  %5.1f s  start: tubes' % (time.time()-t0)) if '-t' in sys.argv else None
add('Spar_tube', tube(TUBE_D, TUBE_T, SPAR_L, (XT, -SPAR_L/2, 0), (0, 1, 0)), 'alu', 'LOCAL', 'wing')
add2('Boom_tube', tube(TUBE_D, TUBE_T, XB1-XB0, (XB0, YB, ZB), (1, 0, 0)), 'alu', 'LOCAL', 'boom')
spar = cyl(TUBE_D/2+.15, SPAR_L+8, (XT, -SPAR_L/2-4, 0), (0, 1, 0))
PINZ = (zlow(X_PIN, YC)+zup(X_PIN, YC))/2; pin = cyl(4.1, 160, (X_PIN, YC-80, PINZ), (0, 1, 0))
add2('Wing_pin_8mm', cyl(4, 150, (X_PIN, YC-75, PINZ), (0, 1, 0)), 'alu', 'LOCAL', 'wing')
CHZ = (zlow(CH_X)+zup(CH_X))/2; chan = cyl(8, 2*YC+2, (CH_X, -YC-1, CHZ), (0, 1, 0))
# ================================================================= wing centre panel
print('  %5.1f s  start: wing centre panel' % (time.time()-t0)) if '-t' in sys.argv else None
cen = wing(-YC, YC); RIB = 4.; ribs_y = [(-62, 'body'), (58, 'body'), (-YC, 'end'), (YC-RIB, 'end')]+[(s*YB+q, 'boom') for s in (-1, 1) for q in (-29, 25)]
cutc = [spar, chan, pin, mir(pin)]; bolts = [cyl(2.6, 90, (x, y, -50), (0, 0, 1)) for x in BOLT_X for y in (-BOLT_Y, BOLT_Y)]
ribs = []
def cprism(y0, y1): return cq.Solid.extrudeLinear(wfoil(y0), [], V(0, y1-y0, 0))
def skinplate(x0, x1, y0, y1, t, top=False):             # plate that follows the wing surface from inside
    xs = np.linspace(x0, x1, 15); zz = [(zup if top else zlow)(x)+(-.3 if top else .3) for x in xs]; k = -t if top else t
    return cq.Workplane('XZ', origin=(0, y1, 0)).polyline([(x, z) for x, z in zip(xs, zz)]+[(x, z+k) for x, z in zip(xs[::-1], zz[::-1])]).close().extrude(y1-y0).val()
for i, (y, kind) in enumerate(sorted(ribs_y)):
    r = cprism(y, y+RIB).cut(*cutc[:2], *(cutc[2:] if abs(y) > 300 else []))
    if kind != 'boom': r = r.cut(cyl(9, 10, (140, y-2, (zlow(140)+zup(140))/2), (0, 1, 0)), cyl(11, 10, (45, y-2, (zlow(45)+zup(45))/2), (0, 1, 0)))
    ribs.append((f'Rib_C{i+1}_{kind}', r))
bplates = [skinplate(25, 282, s*YB-25, s*YB+25, 4) for s in (-1, 1)]
top_dbl = [skinplate(x-16, x+16, -58, 58, 4, True).cut(*bolts) for x in BOLT_X]
bot_dbl = [skinplate(x-16, x+16, -58, 58, 4).cut(*bolts) for x in BOLT_X]
edges = sorted(ribs_y); bays = []
for (ya, _), (yb, _) in zip(edges[:-1], edges[1:]):      # one foam block per bay between ribs
    f = cprism(ya+RIB, yb).cut(spar, chan); ym = (ya+yb)/2
    if abs(ym) > 200 and max(abs(ya), abs(yb)) > 370: f = f.cut(pin, mir(pin))
    if abs(abs(ym)-YB) < 10: f = f.cut(bplates[0 if ym < 0 else 1])
    if abs(ym) < 10: f = f.cut(*top_dbl).cut(*bot_dbl).cut(*bolts)
    bays.append(f)
bb = [cyl(2.6, 60, (x, s*YB+q, -70), (0, 0, 1)) for x in SAD_X for s in (-1, 1) for q in (-18.5, 18.5)]
sk = per(C0)*2*YC*SKIN_W; vb = sum(meshprops(q)[0] for q in bays)
for i, s in enumerate(bays): add(f'Wing_centre_foam_{i+1}', s, 'eps', 'LOCAL', 'wing', skin=sk*meshprops(s)[0]/vb)
for n, r in ribs: add(n, r, 'ply', 'LOCAL', 'wing')
for n, p in zip(('L', 'R'), bplates): add(f'Boom_plate_{n}', p.cut(*bb), 'ply', 'LOCAL', 'wing')
for i, p in enumerate(top_dbl): add(f'Wing_bolt_pad_top_{i+1}', p, 'ply', 'LOCAL', 'wing')
for i, p in enumerate(bot_dbl): add(f'Wing_bolt_pad_low_{i+1}', p, 'ply', 'LOCAL', 'wing')
# ================================================================= outer panels
print('  %5.1f s  start: outer panels' % (time.time()-t0)) if '-t' in sys.argv else None
def hinge(y): return xle(y)+chord(y)*(1-AIL_C)
out = wing(YC+.5, SPAN/2); skO = (per(C0)+per(CT))/2*(SPAN/2-YC)*SKIN_W
def ailbox(g):                                           # tapered cutter following the hinge line
    a, b = AIL_Y0-g, AIL_Y1+g; w = lambda y: cq.Wire.makePolygon([V(hinge(y)-g, y, -60), V(400, y, -60), V(400, y, 60), V(hinge(y)-g, y, 60)], close=True); return loft([w(a), w(b)])
ail = out.intersect(ailbox(0)); body = out.cut(ailbox(1.5)); yS = 1000.; xS = hinge(yS)-62
rr = box(-20, 360, YC, YC+4.5, -60, 60); rm = box(-20, 360, SPAR_L/2-2, SPAR_L/2+2, -60, 60); rt = box(-20, 360, SPAN/2-3, SPAN/2, -60, 60)
sv = box(xS, xS+24, yS-14, yS+14, zlow(xS+12, yS)-3, zlow(xS+12, yS)+13); wch = cyl(5, yS-YC+2, (CH_X, YC-1, CHZ), tuple(np.array([xS+12-CH_X, yS-YC, zlow(xS+12, yS)+7-CHZ])/np.linalg.norm([xS+12-CH_X, yS-YC, zlow(xS+12, yS)+7-CHZ])))
cuts = [spar, pin, wch]
add2('Rib_O1_root', body.intersect(rr).cut(*cuts), 'ply', 'LOCAL', 'wing'); add2('Rib_O2_mid', body.intersect(rm).cut(*cuts), 'ply', 'LOCAL', 'wing'); add2('Rib_O3_tip', body.intersect(rt), 'ply', 'LOCAL', 'wing')
fo = body.cut(rr, rm, rt, *cuts, sv); fs = sorted(fo.Solids(), key=lambda q: q.Center().y); fs = [q for q in fs if q.Volume() > 1000]
for i, s in enumerate(fs): add2(f'Wing_outer_foam_{i+1}', s, 'eps', 'LOCAL', 'wing', skin=skO*.86*meshprops(s)[0]/sum(meshprops(q)[0] for q in fs))
add2('Aileron', ail, 'eps', 'LOCAL', 'wing', skin=skO*.14)
tip = loft([wfoil(SPAN/2+.2, CT, xle(SPAN/2)), wfoil(SPAN/2+22, CT*.80, xle(SPAN/2)+CT*.09)]); add2('Wing_tip', tip, 'eps', 'LOCAL', 'wing', skin=tip.Area()*.6*SKIN_W)
add2('Servo_aileron', box(xS+.5, xS+23.5, yS-13.5, yS+13.5, zlow(xS+12, yS)-2, zlow(xS+12, yS)+10), 'servo', 'IMPORT', 'electronics', mass=25., why='mini metal-gear servo class, ESTIMATE')
# ================================================================= boom saddles, motor mounts, lift motors
print('  %5.1f s  start: boom saddles, motor mounts, lift motors' % (time.time()-t0)) if '-t' in sys.argv else None
for i, x in enumerate(SAD_X):
    b = box(x-20, x+20, YB-26, YB+26, ZB-19, -3).cut(cen, cyl(TUBE_D/2+.1, 60, (x-30, YB, ZB), (1, 0, 0)), *bb)
    add2(f'Boom_saddle_{i+1}', b.intersect(box(x-30, x+30, 300, 500, ZB+.5, 20)), 'asa', 'LOCAL', 'boom', fill=.55); add2(f'Boom_saddle_cap_{i+1}', b.intersect(box(x-30, x+30, 300, 500, -90, ZB-.5)), 'asa', 'LOCAL', 'boom', fill=.55)
for n_, x_, d_ in (('F', XB0, -1), ('A', XB1, 1)): add2(f'Boom_cap_{n_}', cq.Workplane('XY').polyline([(-14, 0), (-14, TUBE_D/2-TUBE_T-.1), (0, TUBE_D/2-TUBE_T-.1), (0, TUBE_D/2)]).threePointArc((TUBE_D/2*.7071, TUBE_D/2*.7071), (TUBE_D/2, 0)).close().revolve(360, (0, 0, 0), (1, 0, 0)).val().rotate(V(0, 0, 0), V(0, 0, 1), 0 if d_ > 0 else 180).translate(V(x_, YB, ZB)), 'asa', 'LOCAL', 'boom', fill=.5)
def blade(R, w, pitch, hand=1, tk=.10):                 # one two-blade propeller lying in XY, spin axis z
    secs = []
    for f in (.05, .22, .40, .65, .88, .985):
        r = R*f; c = w*np.interp(f, (.05, .22, .4, .65, .88, .985), (.36, .85, 1., .85, .58, .26)); th = min(math.atan(pitch/(2*math.pi*r)), math.radians(27))*hand; t = c*np.interp(f, (.1, .4, 1), (.24, .13, .08))
        L = [(-.5, 0), (-.25, .42), (.1, .5), (.5, .04), (.1, -.38), (-.25, -.36)]; e = [V(r, (a*c)*math.cos(th)-b*t*math.sin(th), (a*c)*math.sin(th)+b*t*math.cos(th)) for a, b in L]
        secs.append(cq.Wire.assembleEdges([cq.Edge.makeSpline(e, periodic=True)]))
    b = loft(secs, False); hub = cyl(R*.055, 9, (0, 0, -4.5), (0, 0, 1)); return hub.fuse(b, b.rotate(V(0, 0, 0), V(0, 0, 1), 180)).clean()
LP = blade(LPROP_R, 46, 152, 1); LPm = LP.mirror('XZ')
for k, xm in (('F', X_FM), ('A', X_RM)):
    h = cyl(TUBE_D/2+.1, 90, (xm-45, YB, ZB), (1, 0, 0)); b4 = [cyl(2.1, 60, (xm+a, YB+q, -80), (0, 0, 1)) for a in (-26, 26) for q in (-18, 18)]
    m = box(xm-34, xm+34, YB-25, YB+25, ZB-18, ZB+18).cut(h, *b4)
    add2(f'Motor_block_{k}_top', m.intersect(box(xm-50, xm+50, 300, 500, ZB+.5, 0)), 'asa', 'LOCAL', 'boom', fill=.7); add2(f'Motor_block_{k}_low', m.intersect(box(xm-50, xm+50, 300, 500, -90, ZB-.5)), 'asa', 'LOCAL', 'boom', fill=.7)
    p = cq.Workplane('XY', origin=(xm, YB, ZB+18)).rect(68, 50).extrude(3).edges('|Z').fillet(6).val().cut(*b4, cyl(5, 9, (xm, YB, ZB+15), (0, 0, 1)), *[cyl(1.7, 9, (xm+12.5*math.cos(a), YB+12.5*math.sin(a), ZB+15), (0, 0, 1)) for a in np.radians((0, 90, 180, 270))])
    add2(f'Motor_plate_{k}', p, 'alu', 'LOCAL', 'boom')
    zt = ZB+21; mo = cq.Workplane('XY', origin=(xm, YB, zt)).circle(20).extrude(5).faces('>Z').workplane().circle(27.8).extrude(24).faces('>Z').edges().fillet(4).faces('>Z').workplane().circle(8).extrude(ZLP-4.6-zt-29).val()
    add2(f'Lift_motor_{k}', mo, 'motor', 'IMPORT', 'power', mass=175., why='T-Motor MN501-S KV360: 175 g with cable, 55.6 x 33.9 mm, maker page')
    pr = (LP if k == 'F' else LPm).translate(V(xm, YB, ZLP)); add2(f'Lift_prop_{k}', pr, 'carbon', 'IMPORT', 'power', mass=36., why='20 x 6 in carbon, ESTIMATE')
    xe = xm+(75 if k == 'F' else -75); add2(f'ESC_lift_{k}', box(xe-32, xe+32, YB-14, YB+14, ZB-13-13, ZB-13), 'esc', 'IMPORT', 'power', mass=48., why='60 A 6S ESC, ESTIMATE')
# ================================================================= tail
print('  %5.1f s  start: tail' % (time.time()-t0)) if '-t' in sys.argv else None
zs = lambda x: Z_ST
def sfoil(y, c=C_ST, x0=X_ST, t=TT): return wire([(a, y, b+Z_ST) for a, b in foil(c, x0, m=0, t=t, te=.8)])
stab = loft([sfoil(-B_ST/2), sfoil(B_ST/2)]).rotate(V(X_ST+.3*C_ST, 0, Z_ST), V(X_ST+.3*C_ST, 1, Z_ST), INC_ST)
XSP = X_ST+.3*C_ST; XH = X_ST+C_ST*(1-ELE_C); stt = cyl(5.1, B_ST+80, (XSP, -B_ST/2-40, Z_ST), (0, 1, 0)); spn = cyl(3.1, 80, (XSP+42, B_ST/2-55, Z_ST+1.4), (0, 1, 0))
add('Tail_tube_10mm', tube(10, 1, B_ST+66, (XSP, -B_ST/2-33, Z_ST), (0, 1, 0)), 'alu', 'LOCAL', 'tail'); add2('Tail_pin_6mm', cyl(3, 60, (XSP+42, B_ST/2-35, Z_ST+1.4), (0, 1, 0)), 'alu', 'LOCAL', 'tail')
elev = [stab.intersect(box(XH, 1100, a, b, -60, 60)) for a, b in ((6, B_ST/2-6), (-B_ST/2+6, -6))]; sts = stab.cut(box(XH-1.5, 1100, -B_ST/2+4.5, B_ST/2-4.5, -60, 60)); gps_x = XSP+22
ys = 190.; esv = [box(XH-44, XH-20, s*ys-14, s*ys+14, Z_ST-12, Z_ST+3) for s in (-1, 1)]
rte = [stab.intersect(box(800, XH-1.5, a, a+4, -60, 60)).cut(stt, spn, mir(spn)) for a in (-B_ST/2, B_ST/2-4)]
stc = sts.cut(stt, spn, mir(spn), *esv, box(0, 1200, -B_ST/2, -B_ST/2+4, -99, 99), box(0, 1200, B_ST/2-4, B_ST/2, -99, 99)); As = per(C_ST, True)*B_ST*SKIN_T
add('Tailplane_foam', max(stc.Solids(), key=lambda q: q.Volume()), 'eps', 'LOCAL', 'tail', skin=As*.72)
for n, e in zip('RL', elev): add('Elevator_'+n, e, 'eps', 'LOCAL', 'tail', skin=As*.14)
for n, e in zip('LR', rte): add('Tailplane_rib_'+n, e, 'ply', 'LOCAL', 'tail')
add2('Servo_elevator', box(XH-43.5, XH-20.5, ys-13.5, ys+13.5, Z_ST-11.5, Z_ST+2), 'servo', 'IMPORT', 'electronics', mass=25., why='same servo as aileron, ESTIMATE')
zt = 1.5; tb = box(928, 1068, B_ST/2+.5, YB+15, ZB-17, zt).cut(cyl(TUBE_D/2+.1, 400, (700, YB, ZB), (1, 0, 0)), stt, spn, box(996, 1060, B_ST/2-1, YB-14.5, ZB-20, Z_ST-9), cyl(1.7, 80, (946, YB, -22), (0, 0, 1)), cyl(1.7, 80, (1056, YB, -22), (0, 0, 1)))
add2('Tail_block', tb, 'asa', 'LOCAL', 'tail', fill=.45)
def ffoil(z, c): return wire([(a, YB+b, z) for a, b in foil(c, X_FIN+FIN_C0-c, m=0, t=TT, te=.8)])
fin = loft([ffoil(zt+.3, FIN_C0), ffoil(zt+FIN_H, FIN_C1)]); fr = box(700, 1100, 300, 500, zt, zt+6.3); fs_ = [cyl(1.7, 30, (x, YB, -10), (0, 0, 1)) for x in (946, 1056)]
add2('Fin_root_rib', fin.intersect(fr).cut(*fs_), 'ply', 'LOCAL', 'tail'); add2('Fin_foam', fin.cut(fr, *fs_), 'eps', 'LOCAL', 'tail', skin=(per(FIN_C0, True)+per(FIN_C1, True))/2*FIN_H*SKIN_T)
add('GPS_compass_CAN', cyl(16, 11, (gps_x-6, 0, Z_ST+9.6), (0, 0, 1)), 'elec', 'IMPORT', 'electronics', mass=40., why='DroneCAN GPS + compass, ESTIMATE')
# ================================================================= body shell
print('  %5.1f s  start: body shell' % (time.time()-t0)) if '-t' in sys.argv else None
ST = [(-465, 24, 25), (-440, 42, 45), (-395, 61, 66), (-330, 77, 84), (-260, 84, 93.5), (-180, 85, 95), (-80, 85, 95), (60, 85, 95), (190, 84, 94), (290, 74, 82), (355, 60, 64), (XF, 50, 50)]
ZC0 = (ZTOP+ZBOT)/2
def zc(x): return float(np.interp(x, (-480, -180, 190, XF), (ZC0-14, ZC0, ZC0, Z_TH)))
def sect(x, a, b, off=0., nn=2.5, N=36):
    a, b = a-off, b-off; th = np.linspace(0, 2*np.pi, N, endpoint=False); p = [V(x, a*np.sign(np.cos(u))*abs(np.cos(u))**(2/nn), zc(x)+b*np.sign(np.sin(u))*abs(np.sin(u))**(2/nn)) for u in th]
    return cq.Wire.assembleEdges([cq.Edge.makeSpline(p, periodic=True)])
def hull(off=0., x1=XF):
    s = loft([sect(x, a, b, off) for x, a, b in ST], False); tipc = cq.Workplane('XY').sphere(1).val()
    n0 = [sect(-465, 24, 25, off)]+[sect(-465-(15-off)*f, (24-off)*math.sqrt(1-f*f), (25-off)*math.sqrt(1-f*f)) for f in (.5, .8, .95)]; return s.fuse(loft(n0[::-1], True))
OUT = hull(); INN = hull(SKIN_F)
ab = lambda x: (float(np.interp(x, [s[0] for s in ST], [s[1] for s in ST])), float(np.interp(x, [s[0] for s in ST], [s[2] for s in ST])))
wcut = loft([wire([(a, y, b-1.2 if i > 40 else b) for i, (a, b) in enumerate(foil(C0+4, -2, z0=-float(camber(XS))*C0))]) for y in (-140, 140)]); xs_ = np.linspace(1, 330, 30); wcut = wcut.fuse(cq.Workplane('XZ', origin=(0, 140, 0)).polyline([(-2.5, 70), (-2.5, 0)]+[(x, zlow(x)-1.0) for x in xs_]+[(332, zlow(330)-1.0), (332, 70)]).close().extrude(280).val())
deck = cq.Workplane('XZ', origin=(0, 140, 0)).polyline([(150, 70)]+[(x, zup(x)+.25) for x in np.linspace(150, 330, 20)]+[(331.6, zup(330)+.25), (331.6, 70)]).close().extrude(280).val()
fairing = OUT.cut(INN).intersect(deck); shell = OUT.cut(INN, wcut, box(XF-6, XF+5, -90, 90, -200, 60)); hx = (-312., -14.)
hb = box(hx[0], hx[1], -120, 120, -8, 60); hatch = shell.intersect(box(hx[0]+.6, hx[1]-.6, -120, 120, -7.4, 60)); shell = shell.cut(hb)
vents = [cyl(9, 60, (-160, s*60, -70), (0, s, 0)) for s in (-1, 1)]+[cyl(7, 60, (350, s*30, -60), (0, s, 0)) for s in (-1, 1)]; gh = cyl(14, 30, (-320, 0, -180), (0, 0, 1)); pit = cyl(3.1, 90, (-520, 0, zc(-480)), (1, 0, 0))
shell = shell.cut(*vents, gh, pit); shell = max(shell.Solids(), key=lambda q: q.Volume())
bot = shell.intersect(box(-700, 500, -120, 120, -300, ZC0)); topS = shell.cut(box(-700, 500, -120, 120, -300, ZC0))
def one(s): return s if len(s.Solids()) < 2 else cq.Compound.makeCompound([q for q in s.Solids() if q.Volume() > 200])
add('Body_shell_lower', one(bot), 'glass', 'LOCAL', 'body'); add('Body_shell_upper', one(topS), 'glass', 'LOCAL', 'body'); add('Wing_root_cover', one(fairing), 'glass', 'LOCAL', 'body'); add('Hatch', one(hatch), 'glass', 'LOCAL', 'body')
# frames, tray, seats, firewall
def frame(x, t, win): return INN.intersect(box(x, x+t, -120, 120, -200, 60)).cut(wcut, *win)
ZT = -120.; tray = INN.intersect(box(-342, 386, -120, 120, ZT, ZT+4)); FR = {'F1': -342., 'F2': -206., 'F3': -84., 'F4': 34., 'F5': 288.}; frs = {}
for n, x in FR.items():
    a, b = ab(x); w = [box(x-5, x+9, -min(a-12, 71.5), min(a-12, 71.5), ZT+4, -32 if x > 0 else 70)] if n != 'F1' else [cyl(26, 20, (x-5, 0, -75), (1, 0, 0))]
    lo = box(x-5, x+9, -min(a-45, 40), min(a-45, 40), zc(x)-b+17, ZT-9); f = frame(x, 4, w+([lo] if n != 'F1' else [])); frs[n] = f
slots = []
for n, x in FR.items():                                  # tray tabs pass through slots in the frames (half-lap)
    for s in (-1, 1): slots.append(box(x-.1, x+4.1, *sorted((s*40, s*200)), ZT-1, ZT+5))
tray = tray.cut(*slots, *[box(x-.1, x+4.1, -200, 200, ZT-1, ZT+5) for n, x in FR.items() if n == 'F1']); tray = max(tray.Solids(), key=lambda q: q.Volume())
tray = tray.cut(*[cyl(r, 9, (x, y, ZT-2), (0, 0, 1)) for x, y, r in [(-275, s*30, 22) for s in (-1, 1)]+[(x, s*37, 25) for x in (-165, -115, -50, 5) for s in (-1, 1)]+[(x, s*48, 17) for x in (75, 115, 155, 195, 235) for s in (-1, 1)]+[(330, s*38, 10) for s in (-1, 1)]])
for n, f in frs.items(): add('Frame_'+n, one(f.cut(tray)), 'ply', 'LOCAL', 'body')
add('Tray', tray, 'ply', 'LOCAL', 'body')
rail = INN.intersect(box(-337.8, 33.8, 66, 120, -21, -9.5)).cut(*[f for f in frs.values()], wcut); add2('Hatch_rail', max(rail.Solids(), key=lambda q: q.Volume()) if len(rail.Solids()) == 1 else cq.Compound.makeCompound(rail.Solids()), 'ply', 'LOCAL', 'body')
for i, x in enumerate(BOLT_X):
    zz = min(zlow(x-14), zlow(x+14))-1.6; add(f'Wing_seat_{i+1}', INN.intersect(box(x-20 if i == 0 else x-20, x+20 if i == 0 else x+19.5, -120, 120, zz-6, zz)).cut(*bolts, frs['F4'], frs['F5'], wcut), 'ply', 'LOCAL', 'body')
fw = OUT.intersect(box(XF-6, XF, -120, 120, -200, 60)); add('Firewall', fw.cut(cyl(6, 20, (XF-10, 0, Z_TH), (1, 0, 0)), cyl(6, 20, (XF-10, 30, Z_TH), (1, 0, 0))), 'ply', 'LOCAL', 'body')
# cruise motor + propeller, pushing from behind
cm = cq.Workplane('YZ', origin=(XF, 0, Z_TH)).circle(22).extrude(5).faces('>X').workplane().circle(24.8).extrude(34).faces('>X').edges().fillet(4).faces('>X').workplane().circle(5).extrude(18).val()
add('Cruise_motor', cm, 'motor', 'IMPORT', 'power', mass=304., why='T-Motor AT4120 KV500 class; 304 g is the store figure for the KV250 long shaft')
CP = blade(CPROP_R, 34, 203, 1).rotate(V(0, 0, 0), V(0, 1, 0), 90).rotate(V(0, 0, 0), V(1, 0, 0), 90).translate(V(X_CP, 0, Z_TH)).cut(cyl(5.05, 60, (XF, 0, Z_TH), (1, 0, 0)))
add('Cruise_prop', CP, 'nylon', 'IMPORT', 'power', mass=60., why='APC 15 x 8 E class, ESTIMATE'); add('Prop_nut', cq.Workplane('YZ', origin=(X_CP+12, 0, Z_TH)).circle(9).workplane(offset=16).circle(2).loft().val(), 'alu', 'IMPORT', 'power')
# ================================================================= landing gear: two bent flat bars
print('  %5.1f s  start: landing gear: two bent flat bars' % (time.time()-t0)) if '-t' in sys.argv else None
def strip(pts, t):
    p = np.array(pts, float); d = np.diff(p, axis=0); d /= np.linalg.norm(d, axis=1)[:, None]; nn = np.c_[-d[:, 1], d[:, 0]]; off = [nn[0]]+[(a+b)/(1+a@b) for a, b in zip(nn[:-1], nn[1:])]+[nn[-1]]; off = np.array(off)*t/2; return np.vstack([p+off, (p-off)[::-1]])
for i, x in enumerate(GEAR_X):
    bz = OUT.intersect(box(x-18, x+18, -58, 58, -300, -100)).BoundingBox().zmin; zt_ = bz-GEAR_T/2-.3; P_ = [(-GEAR_Y-28, Z_GND+9), (-GEAR_Y, Z_GND+9), (-66, zt_), (66, zt_), (GEAR_Y, Z_GND+9), (GEAR_Y+28, Z_GND+9)]
    g = cq.Workplane('YZ', origin=(x-GEAR_W/2, 0, 0)).polyline([tuple(q) for q in strip(P_, GEAR_T)]).close().extrude(GEAR_W); g = g.edges('|X').edges(cq.selectors.BoxSelector((-999, -240, -400), (999, 240, 0))).fillet(1.9); add(f'Gear_bar_{i+1}', g.val().cut(*[cyl(2.6, 30, (x, y, zt_-15), (0, 0, 1)) for y in (-35, 35)]), 'alu_strip', 'LOCAL', 'gear')
    add(f'Gear_pad_{i+1}', INN.intersect(box(x-18, x+18, -58, 58, -200, bz+SKIN_F+9)).cut(*[cyl(2.6, 60, (x, y, -200), (0, 0, 1)) for y in (-35, 35)]), 'ply', 'LOCAL', 'gear')
    wd = box(x-15, x+15, -58, 58, bz-.3, bz+25).cut(OUT, *[cyl(2.6, 60, (x, y, -200), (0, 0, 1)) for y in (-35, 35)])
    if i == 1: add('Gear_wedge_2', max(wd.Solids(), key=lambda q: q.Volume()), 'rubber', 'LOCAL', 'gear')
    for s in (-1, 1): add(f'Gear_foot_{i+1}{"L" if s < 0 else "R"}', box(x-19, x+19, *sorted((s*(GEAR_Y+4), s*(GEAR_Y+32))), Z_GND, Z_GND+16).cut(g.val()), 'rubber', 'LOCAL', 'gear')
# ================================================================= battery, camera, electronics
print('  %5.1f s  start: battery, camera, electronics' % (time.time()-t0)) if '-t' in sys.argv else None
bm = CELLS*71*PACK_EXTRA/2
add2('Battery_6S3P', box(X_BAT-PACK[0]/2, X_BAT+PACK[0]/2, .4, .4+PACK[1], ZT+4.2, ZT+4.2+PACK[2]), 'cells', 'IMPORT', 'power', mass=bm, why='18 x Molicel P50B at 71 g (datasheet maximum) + 13 % for strip, wire, wrap; cells imported, pack welded here')
xg = -320.; zg = zc(xg)-ab(xg)[1]; cam = cq.Workplane('XY', origin=(xg, 0, zg-14.5)).rect(78, 70).extrude(14).edges('|Z').fillet(12).val().fuse(box(xg-12, xg+22, -14, 14, zg-52, zg-14), box(xg-12, xg+22, -44, -32, zg-104, zg-40), box(xg-12, xg+22, -44, 14, zg-52, zg-40), cq.Workplane('XY').sphere(31).val().translate(V(xg, 0, zg-80)), cyl(17, 38, (xg, 0, zg-80), (-1, 0, 0)), cyl(6, 14, (xg+5, -44, zg-80), (0, 1, 0)))
cam = cam.cut(OUT); add('Camera_gimbal', max(cam.Solids(), key=lambda q: q.Volume()), 'camera', 'IMPORT', 'payload', mass=381., why='SIYI ZR10: 381 g, 121 x 101 x 78 mm from a shop page')
add('Autopilot', box(62, 147, -22, 22, ZT+4.2, ZT+17), 'elec', 'IMPORT', 'electronics', mass=45., why='Pixhawk 6C class, ESTIMATE'); add('Power_module', box(42, 60, -13, 12, ZT+4.2, ZT+16), 'elec', 'IMPORT', 'electronics', mass=25., why='analog 6S-12S module, ESTIMATE')
add('Radio_video_link', box(165, 245, -25, 25, ZT+4.2, ZT+20), 'elec', 'IMPORT', 'electronics', mass=95., why='one link for control + telemetry + video (SIYI MK15/HM30 air unit class), ESTIMATE'); add('ESC_cruise', box(300, 370, -17, 17, ZT+4.2, ZT+20), 'esc', 'IMPORT', 'power', mass=80., why='80 A 6S ESC, ESTIMATE')
add('Airspeed_sensor', box(-310, -285, -8, 8, ZT+4.2, ZT+14), 'elec', 'IMPORT', 'electronics', mass=12., why='ASPD-4525 class, ESTIMATE'); add('Pitot_tube', tube(6, 1, 92, (-545, 0, zc(-480)), (1, 0, 0)), 'alu', 'IMPORT', 'electronics', mass=8.)
add('Rangefinder', box(60, 95, -21, 21, ZBOT+4.5, ZBOT+20), 'elec', 'IMPORT', 'electronics', mass=12., why='TF-Luna / TFmini class, ESTIMATE')
# loose mass with no drawn body: name, g, (x, y, z), source, why
LUMPS = [('Wiring, plugs', 420., (90., 0., -55.), 'IMPORT', 'silicone wire 10-14 AWG + plugs, ESTIMATE'), ('Screws, nuts, washers', 140., (170., 0., -50.), 'LOCAL', 'ESTIMATE'), ('Glue, filler, paint', 260., (190., 0., -20.), 'LOCAL', 'ESTIMATE')]
def cog(ps, lumps):
    m = [p['mass'] for p in ps]+[l[1] for l in lumps]; c = [p['c'] for p in ps]+[l[2] for l in lumps]; m = np.array(m); c = np.array(c); return m, c, (m[:, None]*c).sum(0)/m.sum()
def overlaps():
    bbs = [p['s'].BoundingBox() for p in PARTS]; pr = [(i, j) for i in range(len(PARTS)) for j in range(i) if not (bbs[i].xmin > bbs[j].xmax or bbs[j].xmin > bbs[i].xmax or bbs[i].ymin > bbs[j].ymax or bbs[j].ymin > bbs[i].ymax or bbs[i].zmin > bbs[j].zmax or bbs[j].zmin > bbs[i].zmax)]
    def f(ij):
        a, b = PARTS[ij[0]], PARTS[ij[1]]
        try: v = a['s'].intersect(b['s']).Volume()
        except Exception: v = -1
        return (a['name'], b['name'], v)
    with ThreadPoolExecutor(6) as ex: return len(pr), [r for r in ex.map(f, pr) if abs(r[2]) > 1.]
def swept():                                             # every propeller turned through its whole circle, 8 mm bigger and 6 mm up/down for flex
    D = [('Lift_'+k+'_'+n, cyl(LPROP_R+8, 20, (x, s*YB, ZLP-10), (0, 0, 1)).cut(cyl(40, 22, (x, s*YB, ZLP-11), (0, 0, 1)))) for k, x in (('F', X_FM), ('A', X_RM)) for n, s in (('R', 1), ('L', -1))]
    D.append(('Cruise', cyl(CPROP_R+8, 22, (X_CP-9, 0, Z_TH), (1, 0, 0)).cut(cyl(28, 24, (X_CP-10, 0, Z_TH), (1, 0, 0)))))
    hit = [(n, p['name'], p['s'].intersect(d).Volume()) for n, d in D for p in PARTS if '_prop' not in p['name'] and 'nut' not in p['name'] and p['s'].BoundingBox().zmax > d.BoundingBox().zmin and p['s'].BoundingBox().xmax > d.BoundingBox().xmin and p['s'].BoundingBox().xmin < d.BoundingBox().xmax]
    gap = {n: min((p['s'].distance(d), p['name']) for p in PARTS if '_prop' not in p['name'] and 'nut' not in p['name'] and 'otor' not in p['name']) for n, d in D if not n.endswith('_L')}
    dd = [(a[0], b[0], a[1].distance(b[1])) for i, a in enumerate(D) for b in D[:i]]; return [h for h in hit if h[2] > 1], gap, min(dd, key=lambda q: q[2])
if __name__ == '__main__':
    print('built %d parts in %.0f s' % (len(PARTS), time.time()-t0)); m, c, cg = cog(PARTS, LUMPS); I = np.zeros((3, 3))
    for mi, ci in zip(m, c): d = (ci-cg)/1000; I += mi/1000*((d@d)*np.eye(3)-np.outer(d, d))
    loose = [(p['name'], len([q for q in p['s'].Solids() if q.Volume() > 1])) for p in PARTS if len([q for q in p['s'].Solids() if q.Volume() > 1]) != 1]; print('parts not in ONE piece:', loose)
    bad = [p['name'] for p in PARTS if not p['s'].isValid()]; g = {}; 
    for p in PARTS: g[p['grp']] = g.get(p['grp'], 0)+p['mass']
    for l in LUMPS: g['loose'] = g.get('loose', 0)+l[1]
    imp = sum(p['mass'] for p in PARTS if p['src'] == 'IMPORT')+sum(l[1] for l in LUMPS if l[3] == 'IMPORT')
    print('MASS %.0f g  imported %.0f g  balance x %.1f z %.1f' % (m.sum(), imp, cg[0], cg[2]), {k: round(v) for k, v in g.items()}); print('not valid:', bad)
    if '-w' in sys.argv: print('PROPELLER SWEEP hits / nearest part mm / nearest discs:', *swept(), sep='\n  ')
    if '-q' not in sys.argv: np_, ov = overlaps(); print(np_, 'pairs; overlaps mm3:', *['%s x %s %.0f' % o for o in ov], sep='\n  ')
    else: ov = None
    if '-n' in sys.argv: sys.exit()
    json.dump(dict(mass=m.sum(), import_mass=imp, cg=list(cg), inertia_kgm2=I.tolist(), groups=g, overlaps=ov, loose=LUMPS, parts=[dict({k: p[k] for k in ('name', 'mat', 'src', 'grp', 'mass', 'vol', 'why')}, size=[round(float(q), 1) for q in p['ext']]) for p in PARTS]), open(H+'/cad/model.json', 'w'), indent=1)
    if '-x' in sys.argv:
        os.makedirs(H+'/cad/stl', exist_ok=True); os.makedirs(H+'/cad/step', exist_ok=True); A = cq.Assembly(name='Highland VTOL v1')
        for p in PARTS: A.add(p['s'], name=p['name']); cq.exporters.export(cq.Workplane(obj=p['s']), f'{H}/cad/stl/{p["name"]}.stl', tolerance=.08, angularTolerance=.12); cq.exporters.export(cq.Workplane(obj=p['s']), f'{H}/cad/step/{p["name"]}.step')
        A.save(H+'/cad/highland_vtol_v1.step'); cq.exporters.export(cq.Workplane(obj=OUT), H+'/cad/body_plug.step')
    print('done %.0f s' % (time.time()-t0))
