"""
guardian_builder.py - GUARDIAN, a camera-only inspection tail-sitter. Our own design in the style the design picked from a photo
(blunt egg nose with a camera slot, one smooth body, four thick stub wings in an X, pods with pointed cones, swept tail fins as feet).
Design and simulation only: nothing is built. Camera only: no payload bay, no release, nothing that fires or drops.

Runs ON TOP of tailsitter/drone_builder/drone_builder.py (same namespace) and reuses its helpers:
Sk, prism, rod, rev_poly, rev_shape, combine, radial_box, turn_bodies, place, set_mat, set_mass, material, paint, stage_parameters, P, log, part, new_comp.

    python3 tools/build.py          (from hardware/guardian, Fusion running with the earlierBridge add-in)

Units mm. Origin on the body axis at the ground, standing on its four fin feet. Z up toward the nose.
+X = camera side (the TOP of the aircraft in forward flight). -X = access hatch (belly in forward flight).
Wings, pods and motors at 45, 135, 225, 315 degrees. Fins at 0, 90, 180, 270 degrees, between the wings, so they stay out of
the propeller discs. Propellers are pushers: under the pods while standing, behind the wings in forward flight.
VERSION 3 (design, 2026-12-21): short fat pods, thick wings mid-body, narrow tail with small fins, side air scoops.
VERSION 2 (design, 2026-12-21): his spec's size (500 tall, 110 body, 6S 3000 mAh) and the look of his photos: long nose, wings low
near the tail, short pods, small swept tail fins as feet. Version 1 is the git tag v1. Sizes from sim/sizing.py. Construction: molded glass and carbon skins, foam-core wings and fins (ESTIMATED densities).
"""
import math, traceback
import adsk
import adsk.core as C, adsk.fusion as F

PARAMS = [
    # ---- body: one molded shell plus a removable nose cone
    ('BodyD', '110', 'mm', 'body diameter at the widest'),
    ('ShellT', '1.5', 'mm', 'molded skin as modelled (real laminate about 0.7 mm + paint; density below is set to match)'),
    ('TailZ', '24', 'mm', 'bottom tip of the body above the ground'),
    ('TailR', '30', 'mm', 'radius where the rounded tail meets the boat tail'),
    ('BoatZ', '165', 'mm', 'body narrows below here to a thin tail'),
    ('NoseJointZ', '350', 'mm', 'nose cone joint (the egg starts here)'),
    ('Height', '500', 'mm', 'nose tip'),
    ('NoseExp', '2.0', '', 'egg nose: r = R (1 - t^n)^(1/n). 2 = ellipse, higher = blunter'),
    ('SlotW', '22', 'mm', 'camera slot width (top front of the nose)'),
    ('SlotX0', '12', 'mm', 'camera slot starts this far toward +X'),
    ('SlotZ0', '440', 'mm', 'camera slot lower end'),
    ('HatchZ0', '272', 'mm', 'hatch lower edge (-X side), above where the -X fin meets the skin'), ('HatchZ1', '322', 'mm', 'hatch upper edge'), ('HatchW', '64', 'mm', 'hatch width (chord across the curve)'),
    # ---- wings: NACA 0016, rectangular, carbon spar stubs into sockets in the body
    ('WingChord', '110', 'mm', 'stub wing chord'),
    ('WingLE_Z', '275', 'mm', 'wing leading edge height standing: low, near the tail'),
    ('WingT', '0.22', '', 'wing thickness / chord: thick and boxy'),
    ('PodOffset', '190', 'mm', 'pod axis from the body axis: pods close in, short wings (7 in props: 269 mm between neighbours, 135 to the body)'),
    ('SparOD', '8', 'mm', 'carbon tube spar stub, one per wing'), ('SparID', '6', 'mm', ''),
    ('SparZ', 'WingLE_Z - 0.3 * WingChord', 'mm', 'spar at 30 % chord'),
    ('SocketR0', '30', 'mm', 'spar socket inner end, clear of the battery corners'),
    # ---- pods: pointed cone on top (forward in flight), motor and pusher propeller underneath
    ('PodD', '48', 'mm', 'pod diameter: short and fat'),
    ('PodBotZ', '160', 'mm', 'pod bottom = motor mount face'),
    ('PodConeZ', '272', 'mm', 'pod cone starts'),
    ('PodTipZ', '326', 'mm', 'pod cone tip (sticks out ahead of the wing, like the reference)'),
    ('MotorD', '33.4', 'mm', 'T-Motor F90 2806.5 bell'), ('MotorH', '34.7', 'mm', ''), ('MotorBolt', '16', 'mm', 'F90 mount: 4 x M3 on 16 x 16'),
    ('PropD', '178', 'mm', 'HQ 7x4x3 (7 inch, three blades): the maker-tested propeller for the F90 1300KV'),
    ('PropZ', 'PodBotZ - 2 - MotorH - 6', 'mm', 'propeller plane (pusher, under the motor)'),
    # ---- tail fins: swept plates between the wings; the tips are the feet
    ('FinT', '5', 'mm', 'fin thickness (foam core, glass skin)'),
    ('FinRootLE', '130', 'mm', 'fin root leading edge height'),
    ('FinRootTE', '30', 'mm', 'fin root trailing edge height'),
    ('FinTipR', '92', 'mm', 'fin tip from the axis: small fins close to the tail'),
    ('FinTipLE', '52', 'mm', 'fin tip leading edge height'),
    ('FinTipTE', '8', 'mm', 'fin tip trailing edge height (the foot below it reaches the ground)'),
    # ---- inside
    ('BattZ0', '230', 'mm', 'battery floor'),
    ('StackZ', '182', 'mm', 'speed controller + flight controller stack'),
    # ---- masses of bought parts, grams (CATALOG where known, else ESTIMATE)
    ('M_Motor', '50.6', '', 'g each, F90 1300KV 46.6 g + 4 screws (CATALOG)'), ('M_Prop', '9', '', 'g each, HQ 7040-3 (ESTIMATE)'),
    ('M_ESC', '25', '', 'g, 4-in-1 55 A 6S (ESTIMATE)'), ('M_FC', '12', '', 'g, H743 board'),
    ('M_Rx', '6', '', 'g, ELRS receiver'), ('M_Cam', '35', '', 'g, 4K camera + digital video link (DJI O4 Pro class, ESTIMATE)'),
    ('M_GPS', '12', '', 'g, M10 + compass'), ('M_Air', '8', '', 'g, airspeed sensor'), ('M_Lidar', '5', '', 'g, TF-Luna'),
    ('M_RID', '5', '', 'g, Remote ID'), ('M_Lights', '6', '', 'g, four navigation lights'),
    ('M_Wiring', '80', '', 'g, wires, plugs'), ('M_Fasteners', '25', '', 'g, screws, inserts'),
    ('M_LiIon', '440', '', 'g, 6S1P Molicel P50B 5 Ah (installed in the model)'), ('M_LiPo', '450', '', 'g, 6S 3000 mAh (the other pack, the first spec'),
    # ---- effective densities, g/cm3 (ESTIMATE)
    ('D_Shell', '0.85', '', 'molded skin modelled 1.5 mm: about 0.7 mm glass/carbon + resin + paint'), ('D_Wing', '0.11', '', 'foam core + skins'),
    ('D_Fin', '0.20', '', 'foam core + glass'), ('D_Pod', '0.07', '', 'foam-core pod with skins'), ('D_TPU', '0.75', '', 'TPU feet, printed with 50 % gyroid infill'),
    ('D_Carbon', '1.55', '', ''), ('D_Al', '2.70', '', 'aluminium'), ('D_PC', '1.2', '', 'polycarbonate'), ('D_Frame', '0.32', '', 'bulkheads and fin root blocks: carbon-faced foam'),
]
WANG = (45, 135, 225, 315)
FANG = (0, 90, 180, 270)


# ------------------------------------------------------------------------------------- outside shape
def body_r(z):
    R, zt, rt, zb, zn, H, n = P('BodyD') / 2, P('TailZ'), P('TailR'), P('BoatZ'), P('NoseJointZ'), P('Height'), P('NoseExp')
    dome = 26.0
    if z <= zt: return 0.0
    if z <= zt + dome: t = (z - zt) / dome; return rt * math.sqrt(max(0.0, 1 - (1 - t) ** 2))
    if z <= zb: t = (z - zt - dome) / (zb - zt - dome); return rt + (R - rt) * (1 - (1 - t) ** 2.2)
    if z <= zn: return R
    t = min(1.0, (z - zn) / (H - zn)); return R * max(0.0, 1 - t ** n) ** (1 / n)


def prof_pts(z0, z1, inset=0.0, k=40):
    pts = []
    for i in range(k + 1):
        t = (1 - math.cos(math.pi * i / k)) / 2; z = z0 + (z1 - z0) * t; pts.append((max(body_r(z) - inset, 0.4), z))
    return pts


def envelope(comp, grow=0.0, name='envelope'):
    """solid of the whole outside, used to trim wing and fin roots so they sit exactly on the curved skin."""
    zt, H = P('TailZ'), P('Height'); o = [(max(r + grow, .4), z) for r, z in prof_pts(zt + .3, H - .3, k=70)]
    return rev_shape(comp, [('l', [(0, zt + .3), o[0]]), ('s', o), ('l', [o[-1], (0, H - .3), (0, zt + .3)])], name=name)


def shell_part(c, z0, z1, closed_lo, closed_hi, name):
    """revolved skin from z0 to z1, ShellT thick, closed by a cap at either end if asked."""
    t = P('ShellT')
    out = prof_pts(z0, z1, k=36); inn = prof_pts(z0 + (t if closed_lo else 0), z1 - (t if closed_hi else 0), inset=t, k=36)
    segs = [('s', out)]
    segs.append(('l', [out[-1], (0, out[-1][1]), (0, inn[-1][1]), inn[-1]]) if closed_hi else ('l', [out[-1], inn[-1]]))
    segs.append(('s', inn[::-1]))
    segs.append(('l', [inn[0], (0, inn[0][1]), (0, out[0][1]), out[0]]) if closed_lo else ('l', [inn[0], out[0]]))
    return rev_shape(c, segs, name=name)


def radial_rod(comp, angle, z, d, r0, r1, op=NEW, target=None):
    b = rod(comp, 'x', 0, z, d, r0, r1)
    if angle: turn_bodies(comp, b, angle)
    return b if op == NEW else combine(comp, target, b, op)


def spin(comp, body, deg, about_x):
    oc = C.ObjectCollection.create(); oc.add(body); m = C.Matrix3D.create()
    m.setToRotation(math.radians(deg), C.Vector3D.create(0, 0, 1), C.Point3D.create(cm(about_x), 0, 0))
    mi = comp.features.moveFeatures.createInput2(oc); mi.defineAsFreeMove(m); comp.features.moveFeatures.add(mi)


def shift(comp, body, dx=0, dy=0, dz=0):
    oc = C.ObjectCollection.create(); oc.add(body); m = C.Matrix3D.create(); m.translation = C.Vector3D.create(cm(dx), cm(dy), cm(dz))
    mi = comp.features.moveFeatures.createInput2(oc); mi.defineAsFreeMove(m); comp.features.moveFeatures.add(mi)


def try_fillet(comp, body, r, pick):
    """round the edges `pick` chooses. Fusion's script interface sometimes refuses a fillet: then the edge stays sharp (logged)."""
    try:
        oc = C.ObjectCollection.create()
        for e in body.edges:
            if pick(e): oc.add(e)
        if not oc.count: return 0
        fi = comp.features.filletFeatures.createInput(); fi.addConstantRadiusEdgeSet(oc, V(cm(r)), True); comp.features.filletFeatures.add(fi); return oc.count
    except Exception as ex:
        log(f'  fillet {r} mm on {comp.name} refused: {str(ex)[:90]}'); return 0


def fin_outline():
    return [(26, P('FinRootLE')), (P('FinTipR'), P('FinTipLE')), (P('FinTipR'), P('FinTipTE')), (26, P('FinRootTE'))]


def stage_tree_g():
    root = des.rootComponent
    T['Airframe'], af = new_comp(root, 'Airframe')
    for g in ('Body', 'Wings', 'Pods', 'Fins', 'Propulsion', 'Structure', 'Electronics', 'Details'):
        T[g], _ = new_comp(af, g)
    T['OtherPack'], _ = new_comp(root, 'OtherPack (LiPo, not installed)')


# ------------------------------------------------------------------------------------- body
def stage_body_g():
    R, t = P('BodyD') / 2, P('ShellT'); zt, zn, H = P('TailZ'), P('NoseJointZ'), P('Height')
    c = part('Body', 'Fuselage')
    b = shell_part(c, zt, zn, True, False, 'Fuselage shell')
    rev_poly(c, [(R - t - 3, zn - 10), (R - t + .01, zn - 10), (R - t + .01, zn), (R - t - 3, zn)], JOIN, b)        # bonded joint ring for the nose
    # hatch: a conformal panel cut out of the shell on the -X side, 0.5 mm gap all round
    z0, z1, hw = P('HatchZ0'), P('HatchZ1'), P('HatchW')
    src = shell_part(c, z0 - 5, z1 + 5, False, False, 'hatch src')
    combine(c, src, prism(c, 'x', -hw / 2, z0, hw / 2, z1, -R - 5, -R + 25), INTER)
    combine(c, b, prism(c, 'x', -hw / 2 - .5, z0 - .5, hw / 2 + .5, z1 + .5, -R - 5, -R + 25), CUT)
    h = part('Body', 'HatchCover'); oc = C.ObjectCollection.create(); oc.add(src); h.features.copyPasteBodies.add(oc); c.features.removeFeatures.add(src)
    h.bRepBodies.item(0).name = 'Hatch cover'
    land = rev_poly(c, [(R - 2 * t, z0 - 9), (R - t, z0 - 9), (R - t, z1 + 9), (R - 2 * t, z1 + 9)], name='flange')   # landing flange inside the opening, one skin thickness further in
    combine(c, land, prism(c, 'x', -hw / 2 - 9, z0 - 9, hw / 2 + 9, z1 + 9, -R - 5, -R + 30), INTER)
    combine(c, land, prism(c, 'x', -hw / 2 + 6, z0 + 6, hw / 2 - 6, z1 - 6, -R - 5, -R + 30), CUT)
    combine(c, b, land, JOIN)
    # cooling: inlet louvres on the -X side below the hatch (air over the ESC), exhaust slots low on the +X side
    for k in range(6):
        y = -15 + k * 6; prism(c, 'x', y - 1.4, P('SparZ') - 30, y + 1.4, P('SparZ') - 18, -R - 5, -R + 14, CUT, b)
    for y in (-20, -14, -8, 8, 14, 20):                                                             # either side of the +X fin
        prism(c, 'x', y - 1.2, P('BoatZ') + 35, y + 1.2, P('BoatZ') + 55, 20, R + 5, CUT, b)
    for a in FANG:                                                                                   # fin slots through the skin: the fin's own outline, 0.2 mm clearance
        sl = Sk(c, 'y', 0).poly(fin_outline()).extrude(P('FinT') + .4, sym=True)
        if a: turn_bodies(c, sl, a)
        combine(c, b, sl, CUT)
    for a in WANG:                                                                                   # spar sockets with bosses
        combine(c, b, radial_rod(c, a, P('SparZ'), 18, P('SocketR0'), R - t + .3), JOIN)
        radial_rod(c, a, P('SparZ'), P('SparOD') + .2, P('SocketR0') + 2, R + 2, CUT, b)
    rod(c, 'z', 0, 0, 14, zt - 1, zt + 8, CUT, b)                                                    # lidar window at the tail tip
    set_mat(c, 'Molded glass/carbon skin', P('D_Shell')); set_mat(h, 'Molded glass/carbon skin', P('D_Shell'))
    paint(c, 'black'); paint(h, 'black')
    c = part('Body', 'NoseCone')
    b = shell_part(c, zn + .5, H, False, True, 'Nose cone')                                          # 0.5 mm joint line
    combine(c, b, prism(c, 'z', P('SlotX0'), -P('SlotW') / 2, R + 5, P('SlotW') / 2, P('SlotZ0'), H + 5), CUT)
    set_mat(c, 'Molded glass skin (radio-clear nose)', P('D_Shell')); paint(c, 'black')
    log('body: molded fuselage shell with conformal hatch and flange, cooling louvres, fin slots, spar sockets, lidar window; nose cone with camera slot')


# ------------------------------------------------------------------------------------- wings
def stage_wings_g():
    ch, le, po, t = P('WingChord'), P('WingLE_Z'), P('PodOffset'), P('WingT')
    naca = lambda x: 5 * t * (0.2969 * math.sqrt(x) - 0.1260 * x - 0.3516 * x ** 2 + 0.2843 * x ** 3 - 0.1036 * x ** 4)   # closed trailing edge
    n = 30; xs = [(1 - math.cos(math.pi * i / n)) / 2 for i in range(n + 1)]
    up = [(naca(x) * ch, le - x * ch) for x in reversed(xs)]; lo = [(-naca(x) * ch, le - x * ch) for x in xs[1:]]
    occ, c = new_comp(G('Wings'), 'Wing'); T['Wing'] = occ
    s = Sk(c, 'x', 30); s.spline(up + lo); s.line(lo[-1], up[0])
    b = s.extrude(po - 30, name='Wing')
    combine(c, b, envelope(c, 0.0), CUT)                                                              # root follows the skin exactly
    combine(c, b, rod(c, 'z', po, 0, P('PodD') + .4, le - ch - 10, le + 10), CUT)
    rod(c, 'x', 0, P('SparZ'), P('SparOD') + .2, 30, po, CUT, b)
    place(G('Wings'), occ, c, WANG)
    set_mat(c, 'Foam-core wing, glass/carbon skin', P('D_Wing')); paint(c, 'black')
    occ, c = new_comp(G('Wings'), 'Spar'); T['Spar'] = occ
    sb = rod(c, 'x', 0, P('SparZ'), P('SparOD'), P('SocketR0') + 2.5, po + 14, name='Carbon spar 10 x 8')
    rod(c, 'x', 0, P('SparZ'), P('SparID'), P('SocketR0'), po + 20, CUT, sb)
    place(G('Wings'), occ, c, WANG); set_mat(c, 'Carbon tube', P('D_Carbon'), 'Steel, Carbon'); paint(c, 'grey')
    log('wings: 4 NACA 0016 stub wings, roots trimmed to the skin, 4 carbon spar stubs')


# ------------------------------------------------------------------------------------- pods, motors, propellers
def stage_pods_g():
    po, pr = P('PodOffset'), P('PodD') / 2; zb, zc, ztip = P('PodBotZ'), P('PodConeZ'), P('PodTipZ')
    occ, c = new_comp(G('Pods'), 'Pod'); T['Pod'] = occ
    L = ztip - zc; rho = (pr * pr + L * L) / (2 * pr)                                                   # tangent ogive cone
    cone = []
    for i in range(17):
        z = zc + (ztip - 0.4 - zc) * (1 - (1 - i / 16) ** 1.3); cone.append((max(0.4, math.sqrt(max(0, rho * rho - (L - (ztip - z)) ** 2)) + pr - rho), z))
    sh = [(pr - 5 + 5 * math.sin(math.pi / 2 * i / 8), zb + 5 - 5 * math.cos(math.pi / 2 * i / 8)) for i in range(9)]   # rounded shoulder at the motor end
    b = rev_shape(c, [('l', [(0, zb), sh[0]]), ('s', sh), ('l', [sh[-1], (pr, zc)]), ('s', [(pr, zc)] + cone[1:]), ('l', [cone[-1], (0, cone[-1][1]), (0, zb)])], name='Pod')
    rod(c, 'z', 0, 0, 2.6, ztip - 7, ztip + 1, CUT, b)                                                  # light lens hole at the tip
    for k in range(4):                                                                                 # cooling slots at the motor end
        sl = prism(c, 'z', pr - 3, -1.2, pr + 2, 1.2, zb + 9, zb + 24); turn_bodies(c, sl, 45 + 90 * k); combine(c, b, sl, CUT)
    shift(c, b, dx=po)
    rod(c, 'x', 0, P('SparZ'), P('SparOD') + .2, po - pr - 1, po + 14.5, CUT, b)
    place(G('Pods'), occ, c, WANG); set_mat(c, 'Foam-core pod, glass skin', P('D_Pod')); paint(c, 'black')
    occ, c = new_comp(G('Details'), 'NavLight'); T['NavLight'] = occ
    rod(c, 'z', po, 0, 2.5, ztip - 7, ztip + .8, name='Nav light lens')
    place(G('Details'), occ, c, WANG); set_mass(c, 'nav light', P('M_Lights') / 4); paint(c, 'clear')
    occ, c = new_comp(G('Propulsion'), 'MotorMount'); T['MotorMount'] = occ
    mp = rod(c, 'z', po, 0, 38, zb - 2, zb, name='Aluminium motor mount'); rod(c, 'z', po, 0, 9, zb - 3, zb + 1, CUT, mp)
    h = P('MotorBolt') / 2
    for dx, dy in ((h, h), (h, -h), (-h, h), (-h, -h)): rod(c, 'z', po + dx, dy, 3.2, zb - 3, zb + 1, CUT, mp)
    place(G('Propulsion'), occ, c, WANG); set_mat(c, 'Aluminium 6061', P('D_Al'), 'Aluminum'); paint(c, 'metal')
    # motor: base (fixed), bell with six windows (turns), copper stator inside, shaft + nut downward
    occ, c = new_comp(G('Propulsion'), 'Motor'); T['Motor'] = occ
    z1 = zb - 2; z0 = z1 - P('MotorH'); md = P('MotorD')
    base = rod(c, 'z', po, 0, md - 3, z1 - 4, z1, name='T-Motor F90 1300KV')
    bell = rod(c, 'z', po, 0, md, z0, z1 - 4.5, name='bell')
    rod(c, 'z', po, 0, md - 2.6, z0 + 2.5, z1 - 4.4, CUT, bell)
    for k in range(6):
        w = prism(c, 'z', po + 6, -2.6, po + md / 2 - 2.8, 2.6, z0 - .1, z0 + 2.6); spin(c, w, 60 * k + 30, po); combine(c, bell, w, CUT)
    stator = rod(c, 'z', po, 0, md - 4.2, z0 + 2.7, z1 - 4.6, name='stator (copper)')
    shaft = rod(c, 'z', po, 0, 5, P('PropZ') - 11, z0 + .5, name='shaft')
    combine(c, bell, [base, shaft], JOIN)
    set_mass(c, 'motor F90', P('M_Motor')); paint(c, 'metal')
    # anodised trim rings on the bell and a hex lock nut on the shaft (look only; their weight is inside the motor's 50.7 g)
    occ3, ct = new_comp(G('Propulsion'), 'MotorTrim'); T['MotorTrim'] = occ3; first = None
    for za, zb_ in ((z0 + 3.5, z0 + 5.5), (z1 - 9, z1 - 7.5)):
        r_ = rod(ct, 'z', po, 0, md + .5, za, zb_, name='trim ring'); rod(ct, 'z', po, 0, md + .02, za - .1, zb_ + .1, CUT, r_)
        if first is None: first = r_
        else: combine(ct, first, r_, JOIN)
    set_mass(ct, 'trim', .2); paint(ct, 'red')
    occ4, cn = new_comp(G('Propulsion'), 'PropNut'); T['PropNut'] = occ4
    hx = [(po + 4.6 * math.cos(math.radians(60 * i)), 4.6 * math.sin(math.radians(60 * i))) for i in range(6)]
    nb = Sk(cn, 'z', P('PropZ') - 9.5).poly(hx).extrude(5.5, name='M5 lock nut'); rod(cn, 'z', po, 0, 5.2, P('PropZ') - 10, P('PropZ') - 3, CUT, nb)
    set_mass(cn, 'nut', .2); paint(cn, 'metal')
    # propeller: three blades, each a tapered plate set at its pitch angle, on a hub
    occ2, cp = new_comp(G('Propulsion'), 'Prop'); T['Prop'] = occ2
    zp = P('PropZ'); bl = P('PropD') / 2
    hub = rod(cp, 'z', po, 0, 15, zp - 3.5, zp + 3.5, name='HQ 7x4x3')
    rs = [6, 14, 30, 50, 68, bl - 4, bl]; ws = [9, 14, 17, 15, 11.5, 6.5, 2.0]
    for k in range(3):
        a_ = [(po + r, -w * .42) for r, w in zip(rs, ws)]; b_ = [(po + r, w * .58) for r, w in zip(rs, ws)]
        s = Sk(cp, 'z', zp - .65); s.spline(a_); s.spline(b_); s.line(a_[0], b_[0]); s.line(a_[-1], b_[-1])
        blade = s.extrude(1.3, name='blade')
        oc = C.ObjectCollection.create(); oc.add(blade)
        m = C.Matrix3D.create(); m.setToRotation(math.radians(-16), C.Vector3D.create(1, 0, 0), C.Point3D.create(cm(po), 0, cm(zp)))
        rz = C.Matrix3D.create(); rz.setToRotation(math.radians(120 * k), C.Vector3D.create(0, 0, 1), C.Point3D.create(cm(po), 0, 0)); m.transformBy(rz)
        mi = cp.features.moveFeatures.createInput2(oc); mi.defineAsFreeMove(m); cp.features.moveFeatures.add(mi)
        combine(cp, hub, blade, JOIN)
    rod(cp, 'z', po, 0, 5.2, zp - 5, zp + 5, CUT, hub)
    set_mass(cp, 'prop HQ 7040', P('M_Prop')); paint(cp, 'grey')
    T['prop_axis_pt'] = cp.sketches.add(cp.xYConstructionPlane).sketchPoints.add(C.Point3D.create(cm(po), 0, 0))
    place(G('Propulsion'), occ, c, WANG); place(G('Propulsion'), occ2, cp, WANG); place(G('Propulsion'), occ3, ct, WANG); place(G('Propulsion'), occ4, cn, WANG)
    log('pods: 4 foam-core pods with ogive cones, light lenses, motor-end cooling slots; 4 motor mounts, 4 F90 1300KV motors with bell windows, 4 HQ 7x4x3 pusher propellers')


# ------------------------------------------------------------------------------------- fins and feet
def stage_fins_g():
    rl, rt, tr, tle, tte = P('FinRootLE'), P('FinRootTE'), P('FinTipR'), P('FinTipLE'), P('FinTipTE')
    occ, c = new_comp(G('Fins'), 'Fin'); T['Fin'] = occ
    r0 = 26; ft = P('FinT')
    b = Sk(c, 'y', 0).poly(fin_outline()).extrude(ft, sym=True, name='Fin')
    n = try_fillet(c, b, ft / 2 - .5, lambda e: e.boundingBox.minPoint.x > cm(r0 + 1) and abs(e.boundingBox.maxPoint.y - e.boundingBox.minPoint.y) < 1e-4)
    log(f'  fin edges rounded: {n}')
    hold = envelope(c, -P('ShellT') - 6); combine(c, b, hold, CUT)                                       # fin runs through the skin slot, 6 mm into the root bosses
    rod(c, 'z', tr - 10, 0, 3.2, tte - 1, tte + 14, CUT, b)
    place(G('Fins'), occ, c, FANG); set_mat(c, 'Foam-core fin, glass skin', P('D_Fin')); paint(c, 'black')
    occ, c = new_comp(G('Fins'), 'FinFoot'); T['FinFoot'] = occ
    fb = Sk(c, 'y', 0).poly([(tr - 26, tte + 10), (tr + 3, tte + 10), (tr + 3, 0), (tr - 16, 0)]).extrude(ft + 5, sym=True, name='TPU foot')
    n = try_fillet(c, fb, 2.0, lambda e: True)
    combine(c, fb, Sk(c, 'y', 0).poly([(tr - 60, tte), (tr, tte), (tr, tle), (tr - 60, tle + 30)]).extrude(ft + .1, sym=True), CUT)   # pocket the fin tip slides into
    rod(c, 'z', tr - 10, 0, 3.2, -1, tte + 1, CUT, fb)
    place(G('Fins'), occ, c, FANG); set_mat(c, 'TPU 95A', P('D_TPU')); paint(c, 'grey')
    log('fins: 4 swept foam-core fins between the wings, edges rounded, roots through the skin; 4 TPU boots as feet')


# ------------------------------------------------------------------------------------- structure and inside
def stage_structure_g():
    R, t = P('BodyD') / 2, P('ShellT')
    c = part('Structure', 'Bulkheads'); first = None
    for z, ri, name in ((P('BattZ0') - 6, 30, 'battery floor ring'), (P('SparZ') + 14, 36, 'wing bulkhead'), (P('NoseJointZ') - 14, 41, 'nose bulkhead')):
        ro = body_r(z + 3) - t - .05; bb = rev_poly(c, [(ri, z), (ro, z), (ro, z + 3), (ri, z + 3)], name=name)
        if first is None: first = bb
        else: combine(c, first, bb, JOIN)
    combine(c, first, prism(c, 'z', -36, -26, 36, 26, P('BattZ0') - 6, P('BattZ0') - 3), JOIN)
    rz0, rz1 = P('FinRootTE') + 12, P('FinRootLE') + 10
    for a in FANG:                                                                                     # fin root bosses (the fin is glued into their slot)
        rmax = math.sqrt(max(400.0, (body_r(rz0) - t - 1.5) ** 2 - 64)) - .5                     # box corners (8 mm off the centre line) stay inside the skin
        bx = radial_box(c, a, 20, rmax, 16, rz0, rz1)
        sl = Sk(c, 'y', 0).poly(fin_outline()).extrude(P('FinT') + .3, sym=True)
        if a: turn_bodies(c, sl, a)
        combine(c, bx, sl, CUT); combine(c, first, bx, JOIN)                                           # slot cut in the boss itself: a boss that does not touch the floor stays a separate body
    set_mat(c, 'Carbon/foam bulkheads', P('D_Frame')); paint(c, 'grey')
    bz = P('BattZ0')
    c = part('Structure', 'BatteryLiIon')
    prism(c, 'z', -32.5, -21.5, 32.5, 21.5, bz + 30, bz + 105, name='Li-ion 6S1P P50B 21700 (65 x 43 x 75) on a 30 mm foam block'); set_mass(c, 'Li-ion 6S1P', P('M_LiIon')); paint(c, 'green')
    c = T['OtherPack'].component
    prism(c, 'z', -21, -19, 21, 19, bz, bz + 135, name='LiPo 6S 3000 (42 x 38 x 135)'); set_mass(c, 'LiPo 6S 3000', P('M_LiPo')); paint(c, 'blue')
    T['OtherPack'].isLightBulbOn = False
    c = part('Structure', 'BatteryStraps'); s0 = None
    for zz in (bz + 40, bz + 78):
        s = prism(c, 'z', -34, -23, 34, 23, zz, zz + 18); combine(c, s, prism(c, 'z', -32.6, -21.6, 32.6, 21.6, zz - 1, zz + 19), CUT)
        if s0 is None: s0 = s
        else: combine(c, s0, s, JOIN)
    set_mat(c, 'Nylon strap', 1.1); paint(c, 'black')
    log('structure: 3 bulkheads, battery floor, fin root bosses; Li-ion 6S1P installed, LiPo 6S 3000 beside it (hidden); two battery straps')


def stage_electronics_g():
    z = P('StackZ'); zt = P('TailZ')
    for name, sx, sy, h, m, col in (('ESC', 40, 40, 7, P('M_ESC'), 'red'), ('FlightController', 36, 36, 7, P('M_FC'), 'green')):
        c = part('Electronics', name); prism(c, 'z', -sx / 2, -sy / 2, sx / 2, sy / 2, z, z + h, name=name); set_mass(c, name, m); paint(c, col); z += h + 4
    for name, box, m, col in (('Receiver', (14, -9, 38, 9, 214, 220), P('M_Rx'), 'blue'), ('RemoteID', (-40, -9, -28, 9, 210, 220), P('M_RID'), 'white'),
                              ('AirspeedSensor', (-40, -10, -26, 10, 360, 372), P('M_Air'), 'white'), ('GPS', (-14, -14, 14, 14, 392, 400), P('M_GPS'), 'white'),
                              ('VideoLink', (-30, -16, 4, 16, 410, 432), P('M_Cam') - 12, 'grey'), ('Lidar', (-10.5, -7, 10.5, 7, zt + 8, zt + 20), P('M_Lidar'), 'red')):
        c = part('Electronics', name); prism(c, 'z', *box, name=name); set_mass(c, name, m); paint(c, col)
    # camera head in the slot: tilt bracket, rounded body, lens barrel and glass, looking out of +X (forward in flight)
    zc = P('Height') - 37
    c = part('Electronics', 'Camera')
    cb = prism(c, 'x', -10, zc - 10, 10, zc + 10, -4, 14, name='Camera head'); try_fillet(c, cb, 2.0, lambda e: True)
    combine(c, cb, rod(c, 'x', 0, zc, 13, 14, 25), JOIN); rod(c, 'x', 0, zc, 9, 23.4, 26, CUT, cb)
    set_mass(c, 'camera head', 12); paint(c, 'black')
    c = part('Electronics', 'CameraGlass'); rod(c, 'x', 0, zc, 9, 23.4, 24.4, name='lens glass'); set_mat(c, 'Glass', 2.5, 'Glass'); paint(c, 'clear')
    c = part('Electronics', 'CameraBracket')
    br = prism(c, 'x', -12, zc - 14, -10.2, zc + 14, -6, 10, name='tilt bracket'); combine(c, br, prism(c, 'x', 10.2, zc - 14, 12, zc + 14, -6, 10), JOIN)
    combine(c, br, prism(c, 'z', -6, -12, 10, 12, zc - 16, zc - 14), JOIN); set_mat(c, 'Aluminium 6061', P('D_Al'), 'Aluminum'); paint(c, 'metal')
    # pitot probe: L-shaped tube out of the -Y side of the nose, pointing forward (+Z)
    c = part('Electronics', 'PitotTube'); zp = 400; rr = body_r(zp)
    pt = rod(c, 'y', 0, zp, 4, -rr - 16, -rr + 3, name='Pitot tube')
    combine(c, pt, rod(c, 'z', 0, -rr - 14, 4, zp - 2, zp + 70), JOIN); rod(c, 'z', 0, -rr - 14, 2.2, zp + 50, zp + 71, CUT, pt)
    paint(c, 'metal'); set_mass(c, 'pitot', 3)
    rod(G('NoseCone'), 'y', 0, zp, 4.1, -rr - 3, -rr + 6, CUT, G('NoseCone').bRepBodies.item(0))                 # hole in the nose skin for the tube
    c = part('Electronics', 'Antennas')                                                                   # ELRS whips beside the +Y and -Y fin tips, on clips
    a0 = rod(c, 'z', 6, P('FinTipR') - 22, 2.4, P('FinTipLE') - 8, P('FinTipLE') + 34, name='ELRS whip')
    combine(c, a0, rod(c, 'z', 6, -(P('FinTipR') - 22), 2.4, P('FinTipLE') - 8, P('FinTipLE') + 34), JOIN); set_mass(c, 'antennas', 3); paint(c, 'black')
    c = part('Electronics', 'WiringAllowance')
    rod(c, 'z', 0, 0, 22, 145, 161, name='wiring (mass only)'); rod(c, 'z', 0, 0, 16, 120, 130, name='fasteners (mass only)')
    vw, vf = c.bRepBodies.item(0).volume, c.bRepBodies.item(1).volume
    c.bRepBodies.item(0).material = material(f"Stand-in wiring ({P('M_Wiring'):g} g)", P('M_Wiring') / vw)
    c.bRepBodies.item(1).material = material(f"Stand-in fasteners ({P('M_Fasteners'):g} g)", P('M_Fasteners') / vf); paint(c, 'yellow')
    log('electronics: ESC + flight controller stack, receiver, Remote ID, airspeed sensor + L pitot, GPS, video link, camera head on a tilt bracket, lidar, two antennas, wiring and screw mass')


def stage_details_g():
    R = P('BodyD') / 2; z0, z1, hw = P('HatchZ0'), P('HatchZ1'), P('HatchW')
    c = part('Details', 'HatchScrews'); first = None
    for zz in (z0 + 7, (z0 + z1) / 2, z1 - 7):
        for yy in (-hw / 2 + 7, hw / 2 - 7):
            xo = -math.sqrt(max(0, R * R - yy * yy))
            s = rod(c, 'x', yy, zz, 5, xo - .3, xo + 1.6)
            combine(c, s, [prism(c, 'x', yy - .4, zz - 1.7, yy + .4, zz + 1.7, xo - .5, xo + .1), prism(c, 'x', yy - 1.7, zz - .4, yy + 1.7, zz + .4, xo - .5, xo + .1)], CUT)
            for tgt in ('HatchCover', 'Fuselage'): rod(G(tgt), 'x', yy, zz, 5.1, xo - 1, xo + 4, CUT, G(tgt).bRepBodies.item(0))   # screw hole through the cover and the flange
            if first is None: first = s
            else: combine(c, first, s, JOIN)
    set_mat(c, 'Stainless steel', 7.9, 'Steel'); paint(c, 'metal')
    c = part('Details', 'LidarWindow'); rod(c, 'z', 0, 0, 13.6, P('TailZ') + .3, P('TailZ') + 1.5, name='lidar window'); set_mat(c, 'Polycarbonate', P('D_PC')); paint(c, 'clear')
    c = part('Details', 'ArmPlug'); zz = 280; rr = body_r(zz)
    rod(G('Fuselage'), 'y', 0, zz, 11.1, rr - 4, rr + 2, CUT, G('Fuselage').bRepBodies.item(0))                   # hole in the skin for the plug
    pl = rod(c, 'y', 0, zz, 11, rr - 2, rr + 3.5, name='arm plug'); rod(c, 'y', 0, zz, 4, rr + 2.4, rr + 4, CUT, pl); set_mat(c, 'Nylon', 1.1); paint(c, 'red')
    c = part('Details', 'NamePlate'); zz = 300
    npl = prism(c, 'x', -16, zz - 5, 16, zz + 5, 40, R + 3, name='name plate')        # block trimmed to a 0.5 mm curved plate on the skin
    combine(c, npl, rod(c, 'z', 0, 0, 2 * R + .02, zz - 6, zz + 6), CUT); combine(c, npl, rod(c, 'z', 0, 0, 2 * R + .6, zz - 6, zz + 6), INTER)
    set_mat(c, 'Aluminium 6061', P('D_Al'), 'Aluminum'); paint(c, 'metal')
    log('details: 6 hatch screws, lidar window, arm plug, name plate')


def stage_scoops_g():
    """two air scoops on the sides (+Y and -Y) above the wings, open at the nose end: the intake for cooling air.
    Each is a rounded fairing on the skin with a 12 mm mouth; the duct runs 18 mm into the fairing."""
    R, t = P('BodyD') / 2, P('ShellT'); z0, z1 = 290, 336
    occ, c = new_comp(G('Body'), 'AirScoop'); T['AirScoop'] = occ
    b = rod(c, 'z', R - 4, 0, 22, z0, z1, name='Air scoop')
    combine(c, b, envelope(c, 0.0), CUT)
    combine(c, b, rod(c, 'z', R + 1.5, 0, 13, z1 - 18, z1 + 1), CUT)                                   # the mouth, facing forward in flight
    n = try_fillet(c, b, 2.0, lambda e: e.boundingBox.minPoint.z < (z0 + .5) / 10)
    place(G('Body'), occ, c, (90, 270)); set_mat(c, 'Molded glass/carbon skin', P('D_Shell')); paint(c, 'black')
    log(f'air scoops: 2 side intakes with forward mouths (rounded edges: {n})')


def stage_joints_g():
    root = des.rootComponent; occs = list(root.allOccurrences)
    base = [o for o in occs if o.component.name == 'Fuselage'][0]; n = 0
    for o in [o for o in occs if o.component.name == 'Prop']:
        try:
            pt = T['prop_axis_pt'].createForAssemblyContext(o)
            inp = root.asBuiltJoints.createInput(o, base, F.JointGeometry.createByPoint(pt)); inp.setAsRevoluteJointMotion(F.JointDirections.ZAxisJointDirection); root.asBuiltJoints.add(inp); n += 1
        except Exception: pass
    try: base.isGrounded = True
    except Exception: pass
    log(f'joints: {n} (propellers turn)')


def stage_check_g():
    af = T['Airframe']; pp = af.getPhysicalProperties(F.CalculationAccuracy.HighCalculationAccuracy); m = pp.mass * 1000; cg = pp.centerOfMass
    li = [o for o in af.component.allOccurrences if o.component.name == 'BatteryLiIon'][0].getPhysicalProperties(); lp = T['OtherPack'].getPhysicalProperties()
    m2 = m - li.mass * 1000 + lp.mass * 1000
    cz2 = (m * cg.z - li.mass * 1000 * li.centerOfMass.z + lp.mass * 1000 * lp.centerOfMass.z) / m2
    log(f'total mass with the Li-ion {m:.0f} g, with the LiPo {m2:.0f} g (sizing guessed 1,420 and 1,430 g)')
    log(f'balance point with the Li-ion: Z {cg.z * 10:.1f} mm (X {cg.x * 10:.1f}, Y {cg.y * 10:.1f}); with the LiPo Z {cz2 * 10:.1f} mm')
    bodies = C.ObjectCollection.create()
    for o in af.component.allOccurrences:
        for b in o.bRepBodies:
            if b.isLightBulbOn: bodies.add(b)
    hits = []
    try:
        ii = des.createInterferenceInput(bodies); ii.areCoincidentFacesIncluded = False; res = des.analyzeInterference(ii)
        for r in (res or []):                                                        # Fusion returns nothing at all when no two bodies overlap
            v = r.interferenceBody.volume * 1000; nm = lambda e: (e.assemblyContext.name if e.assemblyContext else '') + '/' + e.name
            if v > 1: hits.append((nm(r.entityOne), nm(r.entityTwo), round(v)))
    except Exception as e: log('interference check failed', str(e)[:100])
    log(f'overlaps bigger than 1 mm3: {len(hits)}', hits[:40])
    rows = {}
    for o in af.component.allOccurrences:
        if o.childOccurrences.count: continue
        rows[o.component.name] = rows.get(o.component.name, 0) + o.getPhysicalProperties().mass * 1000
    log('mass by part (g): ' + ', '.join(f'{k} {v:.0f}' for k, v in sorted(rows.items(), key=lambda kv: -kv[1])))
    return {'mass_g': round(m), 'mass_lipo_g': round(m2), 'cg_mm': [round(cg.x * 10, 1), round(cg.y * 10, 1), round(cg.z * 10, 1)], 'cg_lipo_z': round(cz2 * 10, 1), 'overlaps': hits, 'parts': rows}


STAGES = [('parameters', None), ('component tree', stage_tree_g), ('body', stage_body_g), ('wings', stage_wings_g), ('pods, motors, props', stage_pods_g),
          ('fins', stage_fins_g), ('structure', stage_structure_g), ('electronics', stage_electronics_g), ('details', stage_details_g),
          ('air scoops', stage_scoops_g), ('joints', stage_joints_g), ('weight and balance check', stage_check_g)]


def build_guardian(values=None):
    global des
    LOG.clear(); T.clear(); _MATS.clear()
    doc = app.documents.add(C.DocumentTypes.FusionDesignDocumentType)
    des = F.Design.cast(app.activeProduct); des.designType = F.DesignTypes.ParametricDesignType
    try: doc.name = 'Guardian'
    except Exception: pass
    result = None
    for name, fn in STAGES:
        try:
            if name == 'parameters': stage_parameters(values)
            else:
                r = fn()
                if name == 'weight and balance check': result = r
        except Exception:
            raise RuntimeError(f'stage "{name}" failed:\n{traceback.format_exc()}')
        try: app.activeViewport.fit(); app.activeViewport.refresh(); adsk.doEvents()
        except Exception: pass
    for c in des.allComponents:
        for k in ('isJointsFolderLightBulbOn', 'isSketchFolderLightBulbOn', 'isConstructionFolderLightBulbOn'):
            try: setattr(c, k, False)
            except Exception: pass
    app.activeViewport.fit()
    return result
