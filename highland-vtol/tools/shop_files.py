#!/usr/bin/env python3
"""Workshop files from the CAD: DXF for every flat part (CNC / laser), hot-wire templates (DXF + 1:1 PDF), A3 drawings (PDF), print list. Reads cad/step/*.step and cad/model.json.
   python3 tools/shop_files.py   (after build.py -x)"""
import sys, os, json, glob, math, csv, numpy as np, cadquery as cq, ezdxf, trimesh
H = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path[:0] = [H, os.path.join(H, 'tools')]; from design import *
import drawlib as DL; import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt; from matplotlib.backends.backend_pdf import PdfPages
D = json.load(open(H+'/cad/model.json')); OUT = H+'/cad/shop'; ZC_ = (ZTOP+ZBOT)/2; [os.makedirs(f'{OUT}/{d}', exist_ok=True) for d in ('flat_dxf', 'hotwire', 'print_stl')]
step = lambda n: cq.importers.importStep(f'{H}/cad/step/{n}.step').val()
def loops(w):                                            # points round a wire in order, every corner kept exactly
    from OCP.BRepTools import BRepTools_WireExplorer
    ex = BRepTools_WireExplorer(w.wrapped); segs = []
    while ex.More(): e = cq.Edge(ex.Current()); segs.append(np.array([e.positionAt(t).toTuple() for t in np.linspace(0, 1, 2 if e.geomType() == 'LINE' else max(12, int(e.Length()/.5)))])); ex.Next()
    if len(segs) > 1 and min(np.linalg.norm(segs[0][0]-segs[1][k]) for k in (0, -1)) < min(np.linalg.norm(segs[0][-1]-segs[1][k]) for k in (0, -1)): segs[0] = segs[0][::-1]
    out = [segs[0]]; worst = 0
    for q in segs[1:]:
        if np.linalg.norm(q[-1]-out[-1][-1]) < np.linalg.norm(q[0]-out[-1][-1]): q = q[::-1]
        worst = max(worst, np.linalg.norm(q[0]-out[-1][-1])); out.append(q[1:])
    assert worst < .02, ('gap in outline', worst); return np.vstack(out)
def shoelace(q): return abs(np.dot(q[:, 0], np.roll(q[:, 1], 1))-np.dot(q[:, 1], np.roll(q[:, 0], 1)))/2
FLAT = [p for p in D['parts'] if p['mat'] in ('ply',) and not p['name'].startswith(('Boom_plate', 'Wing_bolt_pad', 'Gear_pad', 'Hatch_rail'))]+[p for p in D['parts'] if p['name'].startswith('Motor_plate')]
rows = []; seen = {}
def key(p): return p['name'][:-2] if p['name'].endswith(('_L', '_R')) else p['name']
for p in FLAT:
    k = key(p)
    if k in seen: seen[k]['qty'] += 1; continue
    s = step(p['name']); f = max((f for f in s.Faces() if f.geomType() == 'PLANE'), key=lambda f: f.Area()); nn = np.abs(np.array(f.normalAt().toTuple())); ax = int(nn.argmax()); uv = [i for i in range(3) if i != ax]; doc = ezdxf.new(units=4); ms = doc.modelspace(); doc.layers.add('CUT', color=1); doc.layers.add('NOTE', color=5)
    lo = None; ar = []
    for w in [f.outerWire()]+f.innerWires():
        e = w.Edges(); c = loops(w)[:, uv]; ar.append(shoelace(c)); lo = c.min(0) if lo is None else lo
        if len(e) == 1 and e[0].geomType() == 'CIRCLE': r = e[0].radius(); q = np.array(e[0].arcCenter().toTuple())[uv]-lo; ms.add_circle(tuple(q), r, dxfattribs=dict(layer='CUT'))
        else:
            v = c-lo
            ms.add_lwpolyline([tuple(q) for q in v], close=True, dxfattribs=dict(layer='CUT'))
    th = min(p['size']); err = abs((ar[0]-sum(ar[1:]))*th/p['vol']-1); assert err < .03 or 'Motor' in k or k == 'Firewall', (k, 'outline does not match the mesh volume', err)
    if k.startswith('Rib_C'): q_ = foil(C0, n=400); assert abs(ar[0]/shoelace(q_)-1) < .001, (k, 'rib outline is not the airfoil', ar[0], shoelace(q_))
    seen[k] = dict(part=k, qty=1, material='birch or good poplar plywood' if p['mat'] == 'ply' else 'aluminium sheet', thickness_mm=round(min(p['size']), 1), size_mm=' x '.join(str(round(p['size'][i], 1)) for i in uv), file=k+'.dxf')
    ms.add_text(f"{k} t={seen[k]['thickness_mm']}", height=5, dxfattribs=dict(layer='NOTE')).set_placement((0, -9)); doc.saveas(f'{OUT}/flat_dxf/{k}.dxf')
rows = list(seen.values()); csv.DictWriter(open(OUT+'/flat_parts.csv', 'w', newline=''), rows[0].keys()).writeheader(); w_ = csv.DictWriter(open(OUT+'/flat_parts.csv', 'a', newline=''), rows[0].keys()); w_.writerows(rows)
# ---- hot-wire templates: 1:1, with the tube holes and 10 numbered stations so both ends of the wire move together
TPL = [('Wing_330_centre_and_outer_root', C0, M, T, XS, TUBE_D, 'centre panel both ends; outer panel inner end'), ('Wing_210_outer_tip', CT, M, T, XS, 0, 'outer panel outer end'), ('Tailplane_180', C_ST, 0., TT, .30, 10., 'both ends'), ('Fin_190_root', FIN_C0, 0., TT, .30, 0, 'fin bottom'), ('Fin_125_tip', FIN_C1, 0., TT, .30, 0, 'fin top')]
with PdfPages(OUT+'/hotwire/HOTWIRE_TEMPLATES_1to1_A3.pdf') as pdf:
    for n, c, m_, t_, xs, hd, note in TPL:
        q = foil(c, 0., m=m_, t=t_); doc = ezdxf.new(units=4); ms = doc.modelspace(); ms.add_lwpolyline([tuple(a) for a in q], close=True)
        if hd: ms.add_circle((xs*c, 0), hd/2)
        fig = plt.figure(figsize=(420/25.4, 297/25.4)); a = fig.add_axes([0, 0, 1, 1]); a.set_xlim(0, 420); a.set_ylim(0, 297); a.axis('off'); ox, oy = 45, 170
        a.plot(q[:, 0]+ox, q[:, 1]+oy, 'k-', lw=.7); a.plot([ox-8, ox+c+8], [oy, oy], 'b-', lw=.4); k = len(q)//2
        if hd: a.add_patch(plt.Circle((ox+xs*c, oy), hd/2, fill=False, lw=.7))
        a.plot([ox+xs*c]*2, [oy-40, oy+45], 'b--', lw=.4); a.text(ox+xs*c, oy+47, f'spar line, {xs*c:.1f} mm from the nose', ha='center', fontsize=8, color='b')
        for i in range(11):
            x = c*i/10; zu = np.interp(x, q[k::-1, 0], q[k::-1, 1]); zl = np.interp(x, q[k:, 0], q[k:, 1])
            for z, s in ((zu, 1), (zl, -1)): a.plot([ox+x]*2, [oy+z, oy+z+4*s], 'r-', lw=.5); a.text(ox+x, oy+z+6*s, str(i), fontsize=7, ha='center', va='center', color='r'); ms.add_line((x, z), (x, z+4*s))
        doc.saveas(f'{OUT}/hotwire/{n}.dxf'); a.plot([45, 145], [60, 60], 'k-', lw=1.2); [a.plot([x, x], [57, 63], 'k-', lw=1.2) for x in (45, 145)]; a.text(95, 65, 'CHECK: this line must measure exactly 100 mm on paper. Print at 100 %, not "fit to page".', ha='center', fontsize=9)
        a.text(45, 262, f'Highland VTOL v1   {n}   chord {c:.0f} mm', fontsize=15, weight='bold'); a.text(45, 252, f'{note}. Two people call the red numbers aloud so both ends of the wire pass the same number together. Blue line = tube height, keep it level on the block.', fontsize=9); pdf.savefig(fig); plt.close(fig)
# ---- parts to print: lay flat (largest flat face down)
pr = {}
for p in D['parts']:
    if p['mat'] != 'asa': continue
    k = p['name'][:-2]
    if k in pr: pr[k]['qty'] += 1; continue
    ms_ = trimesh.load(f'{H}/cad/stl/{p["name"]}.stl'); ms_.merge_vertices(digits_vertex=3); ms_.update_faces(ms_.nondegenerate_faces()); ms_.update_faces(ms_.unique_faces()); i = int(np.argmax(ms_.facets_area)); ms_.apply_transform(trimesh.geometry.align_vectors(ms_.facets_normal[i], [0, 0, -1])); ms_.apply_translation(-np.array([*ms_.bounds.mean(0)[:2], ms_.bounds[0][2]])); pr[k] = dict(part=k, qty=1, closed=bool(ms_.is_watertight), size_mm=' x '.join('%.0f' % q for q in ms_.extents), grams_each=round(p['mass']), file=k+'.stl'); ms_.export(f'{OUT}/print_stl/{k}.stl')
w_ = csv.DictWriter(open(OUT+'/print_parts.csv', 'w', newline=''), ['part', 'qty', 'closed', 'size_mm', 'grams_each', 'file']); w_.writeheader(); w_.writerows(pr.values())
# ---- body plug: the solid the glass mould is taken from; one card template every 50 mm
os.makedirs(OUT+'/body_plug', exist_ok=True); plug = cq.importers.importStep(H+'/cad/body_plug.step').val(); cq.exporters.export(cq.Workplane(obj=plug), OUT+'/body_plug/Body_plug.stl', tolerance=.1, angularTolerance=.15)
for x in list(range(-450, 390, 50))+[397]:
    f = max(plug.intersect(cq.Solid.makeBox(1, 400, 400, cq.Vector(x, -200, -300))).Faces(), key=lambda f: f.Area()*(abs(f.normalAt().x) > .99)*(f.Center().x < x+.5)); q = loops(f.outerWire())[:, 1:]; doc = ezdxf.new(units=4); ms = doc.modelspace(); ms.add_lwpolyline([tuple(a) for a in q], close=True); ms.add_line((-100, ZC_), (100, ZC_)); ms.add_line((0, -190), (0, 50)); ms.add_text(f'x = {x}', height=6).set_placement((-20, 58)); doc.saveas(f'{OUT}/body_plug/section_x{x:+04d}.dxf')
# ---- A3 drawings
def sheet(title, scale, n): 
    s = DL.Sheet(); s.rect(10, 10, 410, 287, 'BORDER'); s.rect(270, 10, 410, 34, 'BORDER'); s.text(273, 27, 'DEPLAR INDUSTRIES · Highland VTOL v1', 3., bold=True); s.text(273, 21, title, 2.8); s.text(273, 15.5, f'scale: {scale} · mm · sheet {n} of 5 · 2026-12-29 · generated from the CAD by script', 1.9); s.text(12, 289.5, 'DESIGNED AND MODELLED ONLY. Never built, never flown. Check every bought part with a caliper before cutting.', 2.5, bold=True, color='#b3261e'); return s
names = [p['name'] for p in D['parts']]; ext = [n for n in names if n.startswith(('Wing_centre_foam', 'Wing_outer_foam', 'Aileron', 'Wing_tip', 'Boom_tube', 'Boom_cap', 'Boom_saddle', 'Motor_block', 'Tail_block', 'Tailplane_foam', 'Elevator', 'Fin_foam', 'Body_shell', 'Hatch', 'Wing_root', 'Gear_bar', 'Gear_foot', 'Lift_motor', 'Cruise_motor')) and 'rail' not in n]
BODY = ('Body_shell_lower', 'Body_shell_upper', 'Hatch', 'Wing_root_cover'); half = lambda n: step(n).intersect(cq.Solid.makeBox(1400, 300, 700, cq.Vector(-700, 0, -400)))
C = cq.Compound.makeCompound([step(n) for n in ext]); CS = cq.Compound.makeCompound([half(n) if n in BODY else step(n) for n in ext if not n.endswith('_L')]); C2 = C.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), -90)      # nose up on paper
from concurrent.futures import ThreadPoolExecutor
with ThreadPoolExecutor(3) as ex: vt, vs, vf = ex.map(lambda a: DL.hlr(*a, hidden=False), [(C2, 'top'), (CS, 'front'), (C2, 'front')])
S1 = sheet('General arrangement', '1:12', 1); SH = [S1]
def put(sh, v, sc, cx, cy): T_, lo, hi = DL.place(sh, v, sc, cx, cy, hidden=False); return T_
T1 = put(S1, vt, 12, 140, 185); a, b = T1((-SPAN/2-22, 0)), T1((SPAN/2+22, 0)); lo, hi = DL.bbox2(vt); mir_ = 1
DL.dim_h(S1, a[0], b[0], 100, 112, 112, f'wingspan with tips {SPAN+44:.0f}'); p1, p2 = T1((-YB, 0)), T1((YB, 0)); DL.dim_h(S1, p1[0], p2[0], 108, 112, 112, f'booms {2*YB:.0f} apart'); y0, y1 = T1((0, lo[1]))[1], T1((0, hi[1]))[1]; DL.dim_v(S1, y0, y1, 20, 108, 108, f'length without pitot tube {hi[1]-lo[1]:.0f}')
for x, y in ((YB, X_FM), (-YB, X_FM), (YB, X_RM), (-YB, X_RM)): 
    q = T1((x, -y)) if abs(lo[1]+1100) < 200 else T1((x, y)); S1.circle(*q, LPROP_R/12, 'CL')
T2 = put(S1, vs, 12, 338, 222); l2, h2 = DL.bbox2(vs); DL.dim_h(S1, T2((X_FM, 0))[0], T2((X_RM, 0))[0], 196, 204, 204, f'lift motors {X_RM-X_FM:.0f}'); S1.text(338, 252, 'SIDE', 2.6, ha='center', bold=True); T3 = put(S1, vf, 12, 300, 140) if False else None
q = T2((D['cg'][0], 0)); S1.line([(q[0], 204), (q[0], 238)], 'RED'); S1.text(q[0]+1, 239, f'BALANCE {104:.0f} behind the wing nose (+/- 8)', 2., color='#b3261e')
DL.table(S1, 270, 170, ['', ''], [['Take-off weight (model)', f"{D['mass']/1000:.1f} kg with 381 g camera"], ['Wing', f'{area_mac()[0]/1e6:.3f} m2, NACA 4415'], ['Lift motors / propellers', '4 x MN501-S KV360 / 20 x 6 in'], ['Cruise motor / propeller', 'AT4120 KV500 / 15 x 8 in'], ['Battery', '2 x 6S3P of 21700 cells, side by side, in parallel'], ['Spar and booms', f'{TUBE_D:.0f} x {TUBE_T} aluminium tube, 6063-T6'], ['Longest piece for the pickup', f'boom {XB1-XB0:.0f}; spar tube {SPAR_L:.0f}']], [48, 88], size=2.2)
S2 = sheet('Tubes and flat bar: cut, drill, bend', '1:5 (bars), tubes not to scale', 2); SH.append(S2); y = 265
for nm, L, n, hs in (('BOOM TUBE  25 x 1.5', XB1-XB0, 2, [('nose of tube', 0), ('front motor centre', X_FM-XB0), ('saddle 1 centre', 55-XB0), ('saddle 2 centre', 250-XB0), ('rear motor centre', X_RM-XB0), ('tail block centre', 998-XB0), ('end', XB1-XB0)]), ('SPAR TUBE  25 x 1.5', SPAR_L, 1, [('end', 0), ('outer joint L', SPAR_L/2-YC), ('boom L', SPAR_L/2-YB), ('centre', SPAR_L/2), ('boom R', SPAR_L/2+YB), ('outer joint R', SPAR_L/2+YC), ('end', SPAR_L)]), ('TAIL TUBE  10 x 1', B_ST+66, 1, [('end', 0), ('tailplane rib', 33), ('tailplane rib', B_ST+33), ('end', B_ST+66)])):
    k = 360/L; S2.text(25, y+7, f'{nm}   length {L:.0f}   quantity {n}', 3., bold=True); S2.rect(25, y-2, 25+L*k, y+2)
    for i, (t, x) in enumerate(hs): S2.line([(25+x*k, y-4), (25+x*k, y+4)], 'CL'); S2.text(25+x*k, y-8-4*(i % 2), f'{x:.0f}  {t}', 1.9, ha='center' if 0 < i < len(hs)-1 else ('left' if i == 0 else 'right'))
    y -= 38
S2.text(25, y+7, 'Do NOT drill the booms at the motors or the saddles: the blocks clamp them. Mark the lines with tape. A drilled boom breaks there.', 2.4, color='#b3261e'); y -= 8
for i, nm in enumerate(('Gear_bar_1', 'Gear_bar_2')):
    s = step(nm).rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), -90); v = DL.hlr(s, 'front', hidden=False); T_ = put(S2, v, 5, 85+i*130, 95); l_, h_ = DL.bbox2(v); a, b = T_((l_[0], l_[1])), T_((h_[0], h_[1])); DL.dim_h(S2, a[0], b[0], a[1]-8, a[1]-1, a[1]-1, f'{h_[0]-l_[0]:.0f}'); DL.dim_v(S2, a[1], b[1], a[0]-6, a[0]-1, a[0]+38, f'{h_[1]-l_[1]:.0f}')
    p = json.load(open(H+'/cad/model.json')); flatL = [q['vol'] for q in p['parts'] if q['name'] == nm][0]/GEAR_W/GEAR_T; S2.text(85+i*130, b[1]+6, f'{"FRONT" if i == 0 else "REAR"} LANDING GEAR  {GEAR_W:.0f} x {GEAR_T:.0f} flat bar, straight length {flatL:.0f}', 2.4, ha='center', bold=True)
S2.text(25, 50, 'Bend cold round a 10 mm bar, slowly, once. If the bar cracks on the outside of the bend, the alloy is too hard: warm it or change it. Two 5.2 mm holes, 70 apart, on the flat.', 2.2)
S3 = sheet('Wing: ribs and foam blocks', 'none, use the numbers and the DXF files', 3); SH.append(S3); q0 = lambda x, y_: (40+y_/4.4, 235-x/4.4)
for pts in ([(xle(0), 0), (xle(YC), YC), (xle(SPAN/2), SPAN/2), (xle(SPAN/2)+CT, SPAN/2), (xle(YC)+C0, YC), (C0, 0), (0, 0)],): S3.line([q0(*p) for p in pts])
for y_, t in ((58, 'C'), (YB-29, 'C'), (YB+25, 'C'), (YC-4, 'C end'), (YC+.5, 'O1'), (SPAR_L/2-2, 'O2'), (SPAN/2-3, 'O3')): S3.line([q0(xle(y_), y_), q0(xle(y_)+chord(y_), y_)], 'RED'); 
for y_, t, k in ((58, 'body rib 58', 0), (YB-27, 'boom rib 373', 1), (YB+27, 'boom rib 427', 0), (YC, 'joint 450', 2), (SPAR_L/2, 'mid rib 825', 0), (SPAN/2, 'tip rib 1300', 0)): a = q0(0, y_); S3.line([(a[0], 236), (a[0], 246+5*k)], 'DIM'); S3.text(a[0], 247+5*k, t, 2., ha='center', color='#1f4e8c')
S3.line([q0(XT, 0), q0(XT, SPAR_L/2)], 'CL'); S3.text(*q0(XT-8, 180), 'spar tube, 99 behind the nose, everywhere', 2.); hy = lambda y_: xle(y_)+chord(y_)*(1-AIL_C); S3.line([q0(hy(AIL_Y0)+chord(AIL_Y0)*AIL_C, AIL_Y0), q0(hy(AIL_Y0), AIL_Y0), q0(hy(AIL_Y1), AIL_Y1), q0(hy(AIL_Y1)+chord(AIL_Y1)*AIL_C, AIL_Y1)]); S3.text(*q0(320, 940), 'aileron, 780 to 1240', 2., ha='center')
S3.text(40, 150, 'Right half shown from above; the left half is the mirror image. The lines across the wing are the plywood ribs.', 2.4)
for i, t in enumerate(['Foam blocks from EPS, 20 kg/m3 (white construction foam, fine beads), knife-straight faces:', '   centre panel: one 330 x 900 x 60 block, cut to the 330 template at both ends, then sliced at the ribs', '   outer panels: two 330 x 850 x 60 blocks: 330 template inside, 210 template outside, spar line level and square to the joint', '   tailplane 180 x 760 x 25; fins two 190 x 250 x 25', 'Drill the 25 mm spar hole with a sharpened piece of the same tube, turned by hand, before the skin goes on.', 'Skin: two layers of about 100 g/m2 glass cloth in EPOXY on the wing, one layer on the tail. Polyester resin melts EPS: never let it touch the foam.', 'Extra 25 mm wide glass tape over the spar line, top and bottom, from tip to tip.', 'Each outer panel slides on the spar tube and the 8 mm rear pin; one M4 screw through the root ribs keeps it on.']): S3.text(40, 135-i*7, t, 2.4)
S4 = sheet('Body: frames and tray', 'none, use the numbers and the DXF files', 4); SH.append(S4)
for i, (n, x) in enumerate((('Frame_F1', -342), ('Frame_F2', -206), ('Frame_F3', -84), ('Frame_F4', 34), ('Frame_F5', 288), ('Firewall', 392))):
    s = step(n).rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), -90); v = DL.hlr(s, 'front', hidden=False); cx, cy = 45+(i % 6)*63, 235; T_ = put(S4, v, 3.5, cx, cy); l_, h_ = DL.bbox2(v); S4.text(cx, 270, f'{n}', 2.4, ha='center', bold=True); S4.text(cx, 265.5, f'front face at x = {x}', 1.9, ha='center'); a, b = T_((l_[0], l_[1])), T_((h_[0], h_[1])); DL.dim_h(S4, a[0], b[0], a[1]-6, a[1]-1, a[1]-1, f'{h_[0]-l_[0]:.0f}')
v = DL.hlr(step('Tray'), 'top', hidden=False); T_ = put(S4, v, 3, 140, 160); l_, h_ = DL.bbox2(v); a, b = T_((l_[0], l_[1])), T_((h_[0], h_[1])); DL.dim_h(S4, a[0], b[0], a[1]-7, a[1]-1, a[1]-1, f'tray {h_[0]-l_[0]:.0f} long, 4 mm plywood; frames slot into it'); v = DL.hlr(cq.Compound.makeCompound([half(n) for n in BODY]), 'front', hidden=False); put(S4, v, 4, 140, 85); S4.text(140, 118, 'Glass shell: two halves (upper, lower), battery hatch, wing root cover. 0.8 mm = 3 layers of about 200 g/m2 cloth', 2.2, ha='center'); S4.text(290, 160, 'x is measured from the wing nose:\nminus = toward the nose, plus = toward the tail.', 2.4)
S5 = sheet('Tail and motor mounts', 'none, use the numbers', 5); SH.append(S5)
tail = cq.Compound.makeCompound([step(n) for n in names if n.startswith(('Tail_block', 'Tailplane', 'Elevator', 'Fin_', 'Tail_tube'))]).rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), -90); put(S5, DL.hlr(tail, 'top', hidden=False), 5, 105, 235); put(S5, DL.hlr(tail, 'front', hidden=False), 5, 105, 170); S5.text(105, 203, f'tailplane {B_ST:.0f} x {C_ST:.0f}, set {abs(INC_ST):.0f} deg nose DOWN; elevators {ELE_C*C_ST:.0f} wide', 2.3, ha='center'); S5.text(105, 137, f'fins {FIN_H:.0f} high, {FIN_C0:.0f} at the bottom, {FIN_C1:.0f} at the top', 2.3, ha='center')
mm_ = cq.Compound.makeCompound([step(n) for n in ('Motor_block_F_top_R', 'Motor_block_F_low_R', 'Motor_plate_F_R', 'Lift_motor_F_R')]).translate(cq.Vector(-X_FM, -YB, -ZB)); mm_r = mm_.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), -90)
for i, (s, vw, t) in enumerate(((mm_, 'front', 'motor mount, side'), (mm_r, 'front', 'motor mount, from the front'), (cq.Compound.makeCompound([step('Motor_plate_F_R')]), 'top', '3 mm aluminium plate'))): put(S5, DL.hlr(s, vw), 1.25, 240+i*62, 235); S5.text(240+i*62, 200, t, 2.2, ha='center')
S5.text(212, 185, 'The motor screw circle is drawn at 25 mm across and is NOT confirmed by the maker page.\nMeasure your motor first, then drill the plate. Four M4 screws clamp the block on the tube;\nput a strip of rubber glue or coarse sandpaper between block and tube so it cannot turn.', 2.3, color='#b3261e')
with PdfPages(OUT+'/HIGHLAND_VTOL_v1_DRAWINGS_A3.pdf') as pdf:
    for i, s in enumerate(SH):
        fig = plt.figure(figsize=(420/25.4, 297/25.4)); s.draw_mpl(fig); pdf.savefig(fig); fig.savefig(f'{OUT}/sheet_{i+1}.png', dpi=75); plt.close(fig)
print(len(rows), 'flat part files;', len(pr), 'print files, all closed:', all(p['closed'] for p in pr.values())); [print(' ', r) for r in rows]; [print(' ', r) for r in pr.values()]
