"""
drone_builder.py - builds a parametric tail-sitter VTOL drone in Fusion 360.

Run it from UTILITIES > ADD-INS > Scripts and Add-Ins (Scripts tab). It opens a new design,
writes every dimension as a user parameter, builds every part as its own component,
adds joints and materials, then prints the weight and balance check.

To change the drone: edit the user parameters (MODIFY > Change Parameters) in a design that this
script made, keep that design open, and run the script again. It reads your values and builds a
fresh design from them. (Geometry here is computed from the parameters when the script runs,
so changing a parameter alone does not move the parts: re-run the script.)

Units: millimetres. Origin on the fuselage axis at the base plane. Z up toward the nose,
X forward when flying, Y right. Fusion works in cm inside, so every length goes through cm().

Sensors or ballast only. No weapon, explosive or warhead features, by design.
"""
import adsk.core as C
import adsk.fusion as F
import math, os, json, traceback

# ----------------------------------------------------------------------------------------------
# 1. PARAMETER TABLE  (name, expression, unit, comment).  unit '' = plain number.
#    Values marked CHANGED differ from the first spec, for the reason given.
# ----------------------------------------------------------------------------------------------
PARAMS = [
    # fuselage
    ('BodyD', '110', 'mm', 'fuselage outside diameter'),
    ('Height', '500', 'mm', 'base to nose tip'),
    ('WallT', '1.6', 'mm', 'printed wall thickness'),
    ('Fit', '0.2', 'mm', 'clearance added to bores and sliding fits'),
    ('SkirtH', '80', 'mm', 'base skirt height'),
    ('SkirtBaseD', '180', 'mm', 'CHANGED from 160: steadier standing, and the flare steadies it in cruise'),
    ('BaseFlangeT', '4', 'mm', 'flat ring at the bottom of the skirt'),
    ('NotchW', '20', 'mm', 'skirt bottom notches'),
    ('NotchH', '8', 'mm', ''),
    ('ChargePinD', '3.2', 'mm', 'spring charge-pin holes in the base flange'),
    ('ChargePinR', 'SkirtBaseD / 2 - 9', 'mm', 'radius of the charge pins, in the base flange'),
    ('NoseStartZ', '330', 'mm', 'top of the cylinder = start of the ogive'),
    ('NoseCapStartZ', '440', 'mm', 'swappable nose cap starts here'),
    ('LipH', '10', 'mm', 'push-fit lip between printed sections'),
    ('FlangeT', '3', 'mm', 'internal joining flange on the cylinder halves'),
    ('FlangeW', '8', 'mm', ''),
    ('LatchD', '6', 'mm', 'quarter-turn latch hole'),
    ('CapLockD', '56', 'mm', 'CHANGED from 100: the ogive is only 67 mm across at Z 440'),
    ('LugW', '8', 'mm', 'twist-lock lug width'),
    ('CamWinD', '14', 'mm', 'camera window in the nose cap tip'),
    # wings  (CHANGED: moved 35 mm toward the tail so the balance point sits ahead of the wing lift)
    ('WingChord', '120', 'mm', 'NACA 0010 stub wing chord'),
    ('WingLE_Z', '176', 'mm', 'CHANGED from 225: as low as the battery stack above it allows (balance margin)'),
    ('WingTE_Z', 'WingLE_Z - WingChord', 'mm', 'wing trailing edge (tail side)'),
    ('PodOffset', '230', 'mm', 'motor pod centre from the axis'),
    ('WingSpan', 'PodOffset - BodyD / 2', 'mm', 'CHANGED from 195: wing runs from the body to the pod centre'),
    ('PodD', '36', 'mm', 'CHANGED from 30: fits a 35 mm motor bell'),
    ('PodTopZ', 'WingLE_Z', 'mm', 'CHANGED from 225 (wings moved)'),
    ('PodConeL', '28', 'mm', 'tail cone under each pod'),
    ('PodFootD', '16', 'mm', 'flat foot at the end of each pod cone'),
    ('PodBottomZ', 'PodConeL', 'mm', 'CHANGED: pods reach the ground and it stands on the four pod tips (wide footing; the simulator showed the skirt alone lets it blow over after landing in wind)'),
    ('MountT', '4', 'mm', 'motor mount plate on the pod top'),
    ('MotorBoltCircle', '19', 'mm', 'CHANGED from 19 x 19: T-Motor 2812 uses 4 x M3 on a 19 mm circle'),
    ('MotorD', '33', 'mm', 'CHANGED from 28: T-Motor 2812 KV900 (32.9 x 38.6 mm), 2807 is too weak at 3,500 m'),
    ('MotorH', '39', 'mm', ''),
    ('PropD', '241', 'mm', 'CHANGED from 203: 9.5 in three-blade (T-Motor C9.5x5x3), maker-tested on this motor'),
    ('PropZ', 'PodTopZ + MountT + MotorH + 6', 'mm', 'propeller plane'),
    # spars
    ('SparOD', '6', 'mm', 'carbon tube'),
    ('SparID', '4', 'mm', ''),
    ('SparLen', '470', 'mm', 'ends 5 mm past the pod centre in a blind hole'),
    ('SparHoleD', 'SparOD + Fit', 'mm', ''),
    ('SparZ_FB', 'WingLE_Z - 28', 'mm', 'CHANGED from 181: front-back spar (wings on X), 23 % chord'),
    ('SparZ_LR', 'WingLE_Z - 18', 'mm', 'CHANGED from 197: left-right spar (wings on Y), 15 % chord'),
    # inside
    ('RingOD', '106', 'mm', ''),
    ('RingID', '70', 'mm', ''),
    ('RingT', '3', 'mm', ''),
    ('RodD', '3', 'mm', 'carbon rods'),
    ('RodR', '48', 'mm', 'CHANGED from 40: rods sit inside the ring material and clear the bay'),
    ('BattModL', '70', 'mm', 'CHANGED: two 6S1P 21700 modules (3 x 2 cells upright), wired in parallel = 6S2P'),
    ('BattW', '67', 'mm', 'module size along X'),
    ('BattT', '46', 'mm', 'module size along Y'),
    ('RingBayZ', 'SparZ_FB - SparOD / 2 - RingT / 2 - 1', 'mm', 'ring under the spars = ceiling of the payload bay'),
    ('Ring1Z', 'SparZ_LR + SparOD / 2 + RingT / 2 + 1', 'mm', 'ring over the spars, the lower battery sled rests on it'),
    ('Batt1Z0', 'Ring1Z + RingT / 2 + 3', 'mm', 'CHANGED: lower battery module, above the wings'),
    ('Ring2Z', 'Batt1Z0 + BattModL + RingT / 2 + 1', 'mm', 'ring between the two modules, the upper sled rests on it'),
    ('Batt2Z0', 'Ring2Z + RingT / 2 + 3', 'mm', 'upper battery module'),
    ('Ring3Z', 'Batt2Z0 + BattModL + RingT / 2 + 1', 'mm', 'top ring, must stay below the nose lip'),
    ('BattSlide', '80', 'mm', 'slider joint travel: each sled slides out of the side hatch'),
    ('BattHatchW', 'BattT + 8', 'mm', 'CHANGED from 40 x 120: one hatch, both modules come out sideways'),
    ('BattHatchZ0', 'Batt1Z0 - 4', 'mm', ''),
    ('BattHatchH', 'Batt2Z0 + BattModL + 2 - BattHatchZ0', 'mm', ''),
    ('DoorT', '2.4', 'mm', 'bottom door = payload hatch'),
    ('SensorWinD', '64', 'mm', 'window in the bottom door: the payload looks straight down in hover'),
    ('BayD', '90', 'mm', 'payload bay'),
    ('BayZ0', 'BaseFlangeT + 6', 'mm', 'CHANGED from 160: payload low, loads through the bottom door'),
    ('BayH', 'RingBayZ - RingT / 2 - 1.5 - BayZ0', 'mm', 'everything up to the bay ceiling ring'),
    ('CradleClear', '20', 'mm', 'gap around the drone inside the launch cradle'),
    ('CradleH', '640', 'mm', 'cradle height'),
    ('CradleWallT', '12', 'mm', 'cradle walls (plywood or aluminium sheet, not printed)'),
    # masses of bought parts, grams (used for the stand-ins)
    ('M_Motor', '77', '', 'g each, T-Motor 2812 KV900 73.4 g + screws'),
    ('M_Prop', '11', '', 'g each, T-Motor C9.5x5x3'),
    ('M_ESC', '30', '', 'g, 4-in-1 60 A'),
    ('M_FC', '12', '', 'g'),
    ('M_Radio', '40', '', 'g, receiver + video + telemetry'),
    ('M_GPS', '12', '', 'g'),
    ('M_Cam', '8', '', 'g'),
    ('M_BattMod', '440', '', 'g each, 6S1P Molicel P50B 5 Ah module (two of them)'),
    ('M_Payload', '250', '', 'g, sensors or ballast only'),
    ('M_Wiring', '80', '', 'g, wires and connectors'),
    ('M_Fasteners', '30', '', 'g, screws, inserts, latches'),
    # densities, g/cm3
    ('D_ASA', '1.07', '', 'CHANGED from PETG-CF: ASA for every printed part. Stays stiff to ~94 C (black skin reaches ~74 C in 40 C sun, PETG-CF softens ~70 C) and radio passes through it'),
    ('D_Wing', '0.32', '', 'wings printed 2 walls + 8 % gyroid infill (effective)'),
    ('D_Pod', '0.66', '', 'pods printed 3 walls + 25 % infill (effective)'),
    ('D_Carbon', '1.55', '', ''),
    ('D_Ply', '0.68', '', 'cradle plywood'),
    # targets for the check
    ('TargetMass', '1785', '', 'g, from the first spec'),
    ('TargetCGZ', '190', '', 'mm, from the first spec'),
    ('MinMargin', '15', '', 'mm the balance point must sit ahead (higher Z) of the wing quarter-chord'),
]

# ----------------------------------------------------------------------------------------------
# 2. SMALL HELPERS
# ----------------------------------------------------------------------------------------------
app = C.Application.get()
des = None
LOG = []

def log(*a):
    s = ' '.join(str(x) for x in a); LOG.append(s); print(s)

def cm(mm): return mm / 10.0

def P(name):
    """Parameter value: mm for lengths, plain number otherwise."""
    p = des.userParameters.itemByName(name)
    return p.value * 10.0 if p.unit == 'mm' else p.value

V = C.ValueInput.createByReal
NEW, JOIN, CUT, INTER = (F.FeatureOperations.NewBodyFeatureOperation, F.FeatureOperations.JoinFeatureOperation,
                         F.FeatureOperations.CutFeatureOperation, F.FeatureOperations.IntersectFeatureOperation)

def rotz(deg):
    m = C.Matrix3D.create()
    m.setToRotation(math.radians(deg), C.Vector3D.create(0, 0, 1), C.Point3D.create(0, 0, 0))
    return m

def new_comp(parent, name, angle=0):
    occ = parent.occurrences.addNewComponent(rotz(angle) if angle else C.Matrix3D.create())
    occ.component.name = name
    return occ, occ.component

def add_copy(parent, comp, angle):
    return parent.occurrences.addExistingComponent(comp, rotz(angle))

def place(parent, occ0, comp, angles):
    """Parts are drawn on +X with their first copy unrotated; put copies at `angles`, drop the unrotated one if unused."""
    for a in angles:
        if a: add_copy(parent, comp, a)
    if 0 not in angles: occ0.deleteMe()

AXIS = {'x': 0, 'y': 1, 'z': 2}
PLANE_FOR = {'x': 'yz', 'y': 'xz', 'z': 'xy'}

def _plane(comp, normal_axis, offset_mm):
    base = {'xy': comp.xYConstructionPlane, 'xz': comp.xZConstructionPlane, 'yz': comp.yZConstructionPlane}[PLANE_FOR[normal_axis]]
    if abs(offset_mm) < 1e-9: return base
    n = base.geometry.normal
    sign = (n.x, n.y, n.z)[AXIS[normal_axis]]
    inp = comp.constructionPlanes.createInput()
    inp.setByOffset(base, V(cm(offset_mm) * sign))
    pl = comp.constructionPlanes.add(inp); pl.isLightBulbOn = False
    return pl

class Sk:
    """Sketch on a plane normal to an axis; all points given in model mm as (a, b) on the two other axes."""
    def __init__(s, comp, normal_axis, offset_mm=0):
        s.comp, s.ax, s.off = comp, normal_axis, offset_mm
        s.sk = comp.sketches.add(_plane(comp, normal_axis, offset_mm))
        s.sk.isComputeDeferred = True
        s.others = [k for k in 'xyz' if k != normal_axis]
    def p(s, a, b):
        v = [0.0, 0.0, 0.0]
        v[AXIS[s.ax]] = cm(s.off); v[AXIS[s.others[0]]] = cm(a); v[AXIS[s.others[1]]] = cm(b)
        return s.sk.modelToSketchSpace(C.Point3D.create(*v))
    def poly(s, pts):
        L = s.sk.sketchCurves.sketchLines; g = [s.p(*q) for q in pts]
        for i in range(len(g)): L.addByTwoPoints(g[i], g[(i + 1) % len(g)])
        return s
    def rect(s, a0, b0, a1, b1): return s.poly([(a0, b0), (a1, b0), (a1, b1), (a0, b1)])
    def circ(s, a, b, d):
        s.sk.sketchCurves.sketchCircles.addByCenterRadius(s.p(a, b), cm(d) / 2); return s
    def spline(s, pts):
        oc = C.ObjectCollection.create()
        for q in pts: oc.add(s.p(*q))
        s.sk.sketchCurves.sketchFittedSplines.add(oc); return s
    def line(s, a, b):
        s.sk.sketchCurves.sketchLines.addByTwoPoints(s.p(*a), s.p(*b)); return s
    def profiles(s, pick=None):
        s.sk.isComputeDeferred = False; s.sk.isVisible = False
        oc = C.ObjectCollection.create()
        for i in range(s.sk.profiles.count):
            pr = s.sk.profiles.item(i)
            if pick is None or pick(pr): oc.add(pr)
        if not oc.count: raise RuntimeError('no closed profile in a sketch of ' + s.comp.name)
        return oc
    def extrude(s, dist_mm, op=NEW, target=None, name=None, pick=None, sym=False):
        """Extrude along + normal axis by dist (from the sketch plane)."""
        inp = s.comp.features.extrudeFeatures.createInput(s.profiles(pick), op)
        nrm = s.sk.xDirection.crossProduct(s.sk.yDirection)
        sign = (nrm.x, nrm.y, nrm.z)[AXIS[s.ax]]
        if sym: inp.setSymmetricExtent(V(cm(dist_mm)), True)
        else: inp.setDistanceExtent(False, V(cm(dist_mm) * (1 if sign > 0 else -1)))
        return _finish(s.comp, s.comp.features.extrudeFeatures, inp, op, target, name)
    def revolve(s, op=NEW, target=None, name=None, pick=None):
        inp = s.comp.features.revolveFeatures.createInput(s.profiles(pick), s.comp.zConstructionAxis, op)
        inp.setAngleExtent(False, V(2 * math.pi))
        return _finish(s.comp, s.comp.features.revolveFeatures, inp, op, target, name)

def _finish(comp, feats, inp, op, target, name):
    if op != NEW and target is not None:
        inp.participantBodies = target if isinstance(target, list) else [target]
    f = feats.add(inp)
    if op == NEW:
        b = f.bodies.item(0)
        if name: b.name = name
        return b
    return target

def prism(comp, axis, a0, b0, a1, b1, s0, s1, op=NEW, target=None, name=None):
    """Box: rectangle (a, b) on the plane normal to axis, from s0 to s1 along the axis."""
    return Sk(comp, axis, s0).rect(a0, b0, a1, b1).extrude(s1 - s0, op, target, name)

def rod(comp, axis, a, b, d, s0, s1, op=NEW, target=None, name=None):
    return Sk(comp, axis, s0).circ(a, b, d).extrude(s1 - s0, op, target, name)

def rev_poly(comp, rz, op=NEW, target=None, name=None):
    """Revolve a closed polygon given as (r, z) points about Z. Drawn on the XZ plane."""
    return Sk(comp, 'y').poly(rz).revolve(op, target, name)

def rev_shape(comp, segs, op=NEW, target=None, name=None):
    """segs: list of ('l', [(r,z),...]) or ('s', [(r,z),...]); consecutive segments share end points."""
    s = Sk(comp, 'y')
    for kind, pts in segs:
        if kind == 's': s.spline(pts)
        else:
            for i in range(len(pts) - 1): s.line(pts[i], pts[i + 1])
    return s.revolve(op, target, name)

def combine(comp, target, tools, op, keep=False):
    oc = C.ObjectCollection.create()
    for t in (tools if isinstance(tools, list) else [tools]): oc.add(t)
    inp = comp.features.combineFeatures.createInput(target, oc)
    inp.operation = op; inp.isKeepToolBodies = keep
    comp.features.combineFeatures.add(inp); return target

def turn_bodies(comp, bodies, deg):
    oc = C.ObjectCollection.create()
    for b in (bodies if isinstance(bodies, list) else [bodies]): oc.add(b)
    inp = comp.features.moveFeatures.createInput2(oc); inp.defineAsFreeMove(rotz(deg))
    comp.features.moveFeatures.add(inp)

def radial_box(comp, angle, r0, r1, w, z0, z1, op=NEW, target=None, name=None):
    """Box from radius r0 to r1, width w, along the direction at `angle` degrees from +X."""
    b = prism(comp, 'z', r0, -w / 2, r1, w / 2, z0, z1, NEW, None, name or 'tmp')
    if angle: turn_bodies(comp, b, angle)
    if op == NEW: return b
    return combine(comp, target, b, op)

# ----- the outside shape -----------------------------------------------------------------------
def ogive_r(z):
    """Tangent ogive radius at height z (mm). R = body radius, L = Height - NoseStartZ."""
    R, L = P('BodyD') / 2, P('Height') - P('NoseStartZ')
    rho = (R * R + L * L) / (2 * R)
    x = P('Height') - z                          # distance from the tip
    if x <= 0: return 0.0
    return max(0.0, math.sqrt(max(0.0, rho * rho - (L - x) ** 2)) + R - rho)

def skirt_r(z):
    return P('SkirtBaseD') / 2 + (P('BodyD') / 2 - P('SkirtBaseD') / 2) * z / P('SkirtH')

def outer_r(z):
    if z <= P('SkirtH'): return skirt_r(z)
    if z <= P('NoseStartZ'): return P('BodyD') / 2
    return ogive_r(z)

def ogive_pts(z0, z1, inset=0.0, n=14):
    pts = []
    for i in range(n + 1):
        z = z0 + (z1 - z0) * i / n
        pts.append((max(ogive_r(z) - inset, 0.0), z))
    return pts

def envelope(comp, grow=0.0, name='envelope'):
    """Solid of the whole outside shape (used as a cutting tool), grown by `grow` mm."""
    H, ns, sh = P('Height'), P('NoseStartZ'), P('SkirtH')
    tip = ogive_pts(ns, H - 0.5)
    tip = [(r + grow, z) for r, z in tip]
    segs = [('l', [(0, -1), (skirt_r(0) + grow + 2, -1), (skirt_r(0) + grow, 0), (P('BodyD') / 2 + grow, sh), (P('BodyD') / 2 + grow, ns)]),
            ('s', tip), ('l', [tip[-1], (0, tip[-1][1]), (0, -1)])]
    return rev_shape(comp, segs, name=name)

# ----- materials and stand-in masses -----------------------------------------------------------
_MATS = {}
def material(name, density_gcc, base='ABS Plastic'):
    key = (name, round(density_gcc, 6))
    if key in _MATS: return _MATS[key]
    lib = app.materialLibraries.itemByName('Fusion Material Library')
    m = des.materials.itemByName(name)
    if not m:
        m = des.materials.addByCopy(lib.materials.itemByName(base), name)
    m.materialProperties.itemById('structural_Density').value = density_gcc * 1000.0   # kg/m3
    _MATS[key] = m; return m

def set_mat(comp, name, dens, base='ABS Plastic'):
    m = material(name, dens, base)
    for b in comp.bRepBodies: b.material = m

def set_mass(comp, label, grams):
    """Stand-in part: give it a material whose density makes the body weigh `grams`."""
    vol = sum(b.volume for b in comp.bRepBodies)             # cm3
    set_mat(comp, f'Stand-in {label} ({grams:g} g)', grams / vol)

def paint(comp, which):
    lib = app.materialLibraries.itemByName('Fusion Appearance Library')
    names = {'black': 'Plastic - Matte (Black)', 'grey': 'Plastic - Matte (Gray)', 'white': 'Plastic - Matte (White)',
             'blue': 'Plastic - Matte (Blue)', 'green': 'Plastic - Matte (Green)', 'red': 'Plastic - Matte (Red)',
             'yellow': 'Plastic - Matte (Yellow)', 'metal': 'Aluminum - Satin', 'clear': 'Plastic - Translucent Matte (White)'}
    a = des.appearances.itemByName(names[which]) or (lib and lib.appearances.itemByName(names[which]))
    if a:
        for b in comp.bRepBodies: b.appearance = a

# ----------------------------------------------------------------------------------------------
# 3. STAGES
# ----------------------------------------------------------------------------------------------
T = {}   # occurrences and components by name, filled as we build

def stage_parameters(values=None):
    for name, expr, unit, comment in PARAMS:
        e = (values or {}).get(name, expr)
        p = des.userParameters.itemByName(name)
        if p: p.expression = e
        else: des.userParameters.add(name, C.ValueInput.createByString(e if unit else e), unit, comment)
    log(f'parameters: {len(PARAMS)}')

def stage_tree():
    root = des.rootComponent
    T['Airframe'], af = new_comp(root, 'Airframe')
    for g in ('Fuselage', 'Wings', 'Pods', 'Propulsion', 'InternalFrame', 'Battery', 'PayloadBay', 'Electronics'):
        T[g], _ = new_comp(af, g)
    T['LaunchCradle'], _ = new_comp(root, 'LaunchCradle')

def G(name): return T[name].component

def part(group, name):
    occ, c = new_comp(G(group), name); T[name] = occ; return c

def stage_fuselage():
    R, w, fit = P('BodyD') / 2, P('WallT'), P('Fit')
    ri = R - w
    sh, ns, cs, H = P('SkirtH'), P('NoseStartZ'), P('NoseCapStartZ'), P('Height')
    lip_o, lip_i = ri - fit, ri - fit - w
    # --- skirt: cone shell + base flange + lip into the cylinder ---
    c = part('Fuselage', 'Skirt')
    b0 = P('SkirtBaseD') / 2
    s = rev_poly(c, [(b0, 0), (R, sh), (ri, sh), (b0 - w, 0)], name='Skirt')
    ft = P('BaseFlangeT')
    rev_poly(c, [(b0 - 18, 0), (b0 - 0.5, 0), (b0 - 0.5 - ft * (b0 - R) / sh, ft), (b0 - 18, ft)], JOIN, s)
    rev_poly(c, [(lip_i, sh - 4), (R - 0.5, sh - 4), (R - 0.5, sh), (lip_o, sh), (lip_o, sh + P('LipH')), (lip_i, sh + P('LipH'))], JOIN, s)
    for k in range(4):        # notches between the wings
        radial_box(c, 45 + 90 * k, b0 - 25, b0 + 5, P('NotchW'), -1, P('NotchH'), CUT, s)
    for a in (0, 180):        # charge pins
        x, y = P('ChargePinR') * math.cos(math.radians(a)), P('ChargePinR') * math.sin(math.radians(a))
        rod(c, 'z', x, y, P('ChargePinD'), -1, ft + 1, CUT, s)
    set_mat(c, 'ASA', P('D_ASA')); paint(c, 'black')

    # --- cylinder halves, split on X = 0 ---
    for half, sign in (('CylinderHalfA', 1), ('CylinderHalfB', -1)):
        c = part('Fuselage', half)
        b = rev_poly(c, [(ri, sh), (R, sh), (R, ns), (ri, ns)], name=half)
        prism(c, 'z', -sign * 70, -70, 0, 70, sh - 1, ns + 1, CUT, b)          # remove the other half
        # joining flanges along the seam, with M3 holes every ~60 mm
        for ys in (1, -1):
            y0, y1 = ys * (ri - P('FlangeW')), ys * (ri + 0.5)
            fl = prism(c, 'z', 0, min(y0, y1), sign * P('FlangeT'), max(y0, y1), sh + P('LipH') + 1, ns - P('LipH') - 1, NEW)
            combine(c, b, fl, JOIN)
            n = int((ns - sh - 30) // 60) + 1
            for i in range(n):
                z = sh + 20 + i * (ns - sh - 40) / max(n - 1, 1)
                rod(c, 'x', ys * (ri - P('FlangeW') / 2), z, 3.2, -5, 5, CUT, b)
        T[half + '_body'] = b
        # spar holes (front-back spar along X, left-right spar along Y)
        rod(c, 'x', 0, P('SparZ_FB'), P('SparHoleD'), -70, 70, CUT, b)
        rod(c, 'y', 0, P('SparZ_LR'), P('SparHoleD'), -70, 70, CUT, b)  # note: on the y-normal sketch, (a, b) = (x, z)
        set_mat(c, 'ASA', P('D_ASA')); paint(c, 'black')

    # hatches: cut the opening, make a door from the same piece, two latch holes in each door
    def hatch(half, door_name, w_, h_, z0, sign):
        c, b = T[half].component, T[half + '_body']
        prism(c, 'z', 0, -w_ / 2, sign * 70, w_ / 2, z0, z0 + h_, CUT, b)
        d = part('Fuselage', door_name)
        db = rev_poly(d, [(ri, z0 + fit), (R, z0 + fit), (R, z0 + h_ - fit), (ri, z0 + h_ - fit)], name=door_name)
        prism(d, 'z', -sign * 70, -70, 0, 70, z0 - 1, z0 + h_ + 1, CUT, db)
        prism(d, 'z', 0, w_ / 2 - fit, sign * 70, 70, z0 - 1, z0 + h_ + 1, CUT, db)
        prism(d, 'z', 0, -70, sign * 70, -(w_ / 2 - fit), z0 - 1, z0 + h_ + 1, CUT, db)
        for z in ((z0 + 8, z0 + h_ / 2, z0 + h_ - 8) if h_ > 120 else (z0 + 8, z0 + h_ - 8)):
            rod(d, 'x', 0, z, P('LatchD'), min(0, sign * 70), max(0, sign * 70), CUT, db)
        # TODO(latch): the quarter-turn receivers (small lugs inside the frame edge) are not modelled.
        set_mat(d, 'ASA', P('D_ASA')); paint(d, 'grey')
    hatch('CylinderHalfA', 'BatteryHatch', P('BattHatchW'), P('BattHatchH'), P('BattHatchZ0'), 1)
    # the payload hatch is the bottom door (payload bay sits low and looks down), so half B stays closed and stiff

    # --- nose: ogive shell ASA, lip into the cylinder, twist-lock collar on top ---
    c = part('Fuselage', 'Nose')
    out = ogive_pts(ns, cs); inn = [(r - w, z) for r, z in out][::-1]
    b = rev_shape(c, [('s', out), ('l', [out[-1], inn[0]]), ('s', inn), ('l', [inn[-1], out[0]])], name='Nose')
    rev_poly(c, [(lip_i, ns - P('LipH')), (lip_o, ns - P('LipH')), (lip_o, ns), (ri + 0.6, ns), (ri + 0.6, ns + 6), (lip_i, ns + 6)], JOIN, b)
    lock_r = P('CapLockD') / 2
    top_in = ogive_r(cs) - w
    rev_poly(c, [(lock_r + fit, cs - 12), (top_in + 0.8, cs - 12), (top_in + 0.8, cs), (lock_r + fit, cs)], JOIN, b)       # collar
    rev_poly(c, [(lock_r - 1, cs - 9.4), (lock_r + 2.6, cs - 9.4), (lock_r + 2.6, cs - 4.6), (lock_r - 1, cs - 4.6)], CUT, b)  # lug groove
    for k in range(3):                      # three entry notches for the lugs
        radial_box(c, 120 * k, lock_r - 1, lock_r + 2.6, P('LugW') + 1, cs - 5, cs + 1, CUT, b)
    for k in range(3):                      # detent bumps, 35 deg past each notch
        a = math.radians(120 * k + 35)
        d = rod(c, 'z', (lock_r + 2.2) * math.cos(a), (lock_r + 2.2) * math.sin(a), 1.6, cs - 9.4, cs - 4.6)
        combine(c, b, d, JOIN)
    set_mat(c, 'ASA', P('D_ASA')); paint(c, 'black')

    # --- swappable nose cap ---
    c = part('Fuselage', 'NoseCap')
    out = ogive_pts(cs, H - 0.3, n=10)
    b = rev_shape(c, [('s', out), ('l', [out[-1], (0, out[-1][1]), (0, cs), out[0]])], name='NoseCap')
    inn = ogive_pts(cs, H - 12, inset=w, n=8)
    rev_shape(c, [('s', inn), ('l', [inn[-1], (0, inn[-1][1]), (0, cs), inn[0]])], CUT, b)
    sp_o, sp_i = lock_r, lock_r - w
    rev_poly(c, [(sp_i, cs - 14), (sp_o, cs - 14), (sp_o, cs), (top_in, cs), (top_in, cs + 3), (sp_i, cs + 3)], JOIN, b)       # spigot
    rev_poly(c, [(0, cs - 14), (sp_i + 0.5, cs - 14), (sp_i + 0.5, cs - 8), (0, cs - 8)], JOIN, b)                               # connector floor
    for k in range(3):                      # lugs
        lug = radial_box(c, 120 * k, sp_o - 1, lock_r + 2.2, P('LugW'), cs - 8.6, cs - 5.4)
        combine(c, b, lug, JOIN)
    prism(c, 'z', -6.2, -2.2, 6.2, 2.2, cs - 15, cs - 10, CUT, b)          # 4-pin pogo pocket
    for i in range(4):
        rod(c, 'z', -3.81 + 2.54 * i, 0, 1.0, cs - 11, cs - 7, CUT, b)
    rod(c, 'z', 0, 0, P('CamWinD'), H - 32, H + 1, CUT, b)                 # camera window
    # TODO(pogo): the cap turns about 35 deg when it locks, so the nose-side contacts should be ring pads
    #             on a small round PCB, not a matching 4-pin socket. The PCB is not modelled.
    set_mat(c, 'ASA', P('D_ASA')); paint(c, 'black')
    log('fuselage: skirt, 2 cylinder halves, battery hatch door, nose, nose cap')

def stage_wings():
    R, ch, le, te = P('BodyD') / 2, P('WingChord'), P('WingLE_Z'), P('WingTE_Z')
    po = P('PodOffset')
    def naca(xc):
        t = 0.10
        return 5 * t * (0.2969 * math.sqrt(xc) - 0.1260 * xc - 0.3516 * xc ** 2 + 0.2843 * xc ** 3 - 0.1015 * xc ** 4)
    n = 22
    xs = [(1 - math.cos(math.pi * i / n)) / 2 for i in range(n + 1)]
    upper = [(naca(x) * ch, le - x * ch) for x in reversed(xs)]          # (y, z) from TE to LE
    lower = [(-naca(x) * ch, le - x * ch) for x in xs[1:]]                # LE to TE
    for name, spar_z, angles in (('Wing_FB', P('SparZ_FB'), (0, 180)), ('Wing_LR', P('SparZ_LR'), (90, 270))):
        occ, c = new_comp(G('Wings'), name)
        s = Sk(c, 'x', 0); s.spline(upper + lower); s.line(lower[-1], upper[0])
        b = s.extrude(po, name=name)
        env = envelope(c, 0.0, 'env'); combine(c, b, env, CUT)
        rod(c, 'z', po, 0, P('PodD') + 0.1, 0, 400, CUT, b)
        rod(c, 'x', 0, spar_z, P('SparHoleD'), 0, po + 10, CUT, b)
        place(G('Wings'), occ, c, angles)
        set_mat(c, 'ASA wing (2 walls, 8 % infill)', P('D_Wing')); paint(c, 'black')
        # TODO(fillet): an R3 fillet where the pod meets the wing needs one body. Pods and wings are separate
        #               printed parts here, so the joint is glued and the fillet is left out.
    # spars
    for name, z, ax in (('Spar_FB', P('SparZ_FB'), 'x'), ('Spar_LR', P('SparZ_LR'), 'y')):
        occ, c = new_comp(G('Wings'), name); T[name] = occ
        L = P('SparLen')
        b = rod(c, ax, 0, z, P('SparOD'), -L / 2, L / 2, name=name)
        rod(c, ax, 0, z, P('SparID'), -L / 2 - 1, L / 2 + 1, CUT, b)
        set_mat(c, 'Carbon tube', P('D_Carbon'), 'Steel, Carbon'); paint(c, 'grey')
    log('wings: 4 NACA 0010 stub wings (2 parts, 2 copies each), 2 carbon spars')

def stage_pods():
    po, pr, w = P('PodOffset'), P('PodD') / 2, P('WallT')
    z0, z1, cone, mt = P('PodBottomZ'), P('PodTopZ'), P('PodConeL'), P('MountT')
    for name, spar_z, angles in (('Pod_FB', P('SparZ_FB'), (0, 180)), ('Pod_LR', P('SparZ_LR'), (90, 270))):
        occ, c = new_comp(G('Pods'), name)
        b = rod(c, 'z', po, 0, P('PodD'), z0, z1 + mt, name=name)
        rod(c, 'z', po, 0, P('PodD') - 2 * w, z0 - 1, z1, CUT, b)
        # tail cone: revolved at the axis, then moved out to the pod
        fr = P('PodFootD') / 2                                    # flat foot at the tip: it stands on these four (add a rubber pad)
        cb = rev_shape(c, [('s', [(pr, z0), (pr * 0.85, z0 - cone * 0.45), (fr + 2, z0 - cone * 0.9), (fr, z0 - cone)]),
                            ('l', [(fr, z0 - cone), (0, z0 - cone), (0, z0), (pr, z0)])], name='cone')
        mv = C.ObjectCollection.create(); mv.add(cb)
        m = C.Matrix3D.create(); m.translation = C.Vector3D.create(cm(po), 0, 0)
        mi = c.features.moveFeatures.createInput2(mv); mi.defineAsFreeMove(m); c.features.moveFeatures.add(mi)
        combine(c, b, cb, JOIN)
        rod(c, 'z', po, 0, 3, z0 - cone - 1, z0 - cone * 0.5, CUT, b)                       # drain / wire hole
        # motor mount: centre hole + 19 x 19 M3 pattern
        rod(c, 'z', po, 0, 8, z1 - 1, z1 + mt + 1, CUT, b)
        h = P('MotorBoltCircle') / 2 / math.sqrt(2)
        for dx, dy in ((h, h), (h, -h), (-h, h), (-h, -h)):
            rod(c, 'z', po + dx, dy, 3.2, z1 - 1, z1 + mt + 1, CUT, b)
        # spar boss and blind hole
        boss = rod(c, 'x', 0, spar_z, 12, po - pr + 0.8, po + pr - 0.8)
        combine(c, b, boss, JOIN)
        rod(c, 'x', 0, spar_z, P('SparHoleD'), po - pr - 1, P('SparLen') / 2 + 0.5, CUT, b)
        place(G('Pods'), occ, c, angles)
        set_mat(c, 'ASA pod (3 walls, 25 % infill)', P('D_Pod')); paint(c, 'black')
    # motors and propellers (stand-ins)
    occ, c = new_comp(G('Propulsion'), 'Motor'); T['Motor'] = occ
    rod(c, 'z', po, 0, P('MotorD'), z1 + mt, z1 + mt + P('MotorH'), name='T-Motor 2812 KV900')
    rod(c, 'z', po, 0, 5, z1 + mt + P('MotorH'), P('PropZ') - 4, JOIN, c.bRepBodies.item(0))
    set_mass(c, 'motor 2812', P('M_Motor')); paint(c, 'metal')
    occ, cp = new_comp(G('Propulsion'), 'Prop'); T['Prop'] = occ
    bl = P('PropD') / 2 - 10
    pb = rod(cp, 'z', po, 0, 26, P('PropZ') - 4, P('PropZ') + 4, name='Prop 9.5 in three-blade')
    for k in range(3):                                           # three-blade outline
        bb = prism(cp, 'z', po, -9, po + bl, 9, P('PropZ') - 1, P('PropZ') + 1)
        combine(cp, bb, rod(cp, 'z', po + bl, 0, 18, P('PropZ') - 1, P('PropZ') + 1), JOIN)
        if k:
            oc = C.ObjectCollection.create(); oc.add(bb); m = C.Matrix3D.create()
            m.setToRotation(math.radians(120 * k), C.Vector3D.create(0, 0, 1), C.Point3D.create(cm(po), 0, 0))
            mi = cp.features.moveFeatures.createInput2(oc); mi.defineAsFreeMove(m); cp.features.moveFeatures.add(mi)
        combine(cp, pb, bb, JOIN)
    set_mass(cp, 'prop 9.5 in', P('M_Prop')); paint(cp, 'grey')
    # a sketch point on each prop axis, used for the revolute joints
    T['prop_axis_pt'] = cp.sketches.add(cp.xYConstructionPlane).sketchPoints.add(C.Point3D.create(cm(po), 0, 0))
    for a in (90, 180, 270):
        add_copy(G('Propulsion'), c, a); add_copy(G('Propulsion'), cp, a)
    log('pods: 4 (2 parts, 2 copies each), 4 motor and 4 propeller stand-ins')

def stage_internals():
    ri = P('BodyD') / 2 - P('WallT')
    # rings
    for i, z in (('Bay', P('RingBayZ')), (1, P('Ring1Z')), (2, P('Ring2Z')), (3, P('Ring3Z'))):
        idd = P('RingID')
        c = part('InternalFrame', f'Ring{i}')
        t = P('RingT')
        b = rev_poly(c, [(idd / 2, z - t / 2), (P('RingOD') / 2 - P('Fit'), z - t / 2), (P('RingOD') / 2 - P('Fit'), z + t / 2), (idd / 2, z + t / 2)], name=f'Ring{i}')
        for k in range(4):
            a = math.radians(45 + 90 * k)
            rod(c, 'z', P('RodR') * math.cos(a), P('RodR') * math.sin(a), P('RodD') + P('Fit'), z - 5, z + 5, CUT, b)
        # notches so the ring clears the seam flanges
        for ys in (1, -1):
            prism(c, 'z', -P('FlangeT') - 0.3, min(ys * (ri - P('FlangeW') - 0.3), ys * 60), P('FlangeT') + 0.3,
                  max(ys * (ri - P('FlangeW') - 0.3), ys * 60), z - 5, z + 5, CUT, b)
        set_mat(c, 'ASA', P('D_ASA')); paint(c, 'grey')
    # rods
    occ, c = new_comp(G('InternalFrame'), 'Rod'); T['Rod'] = occ
    a = math.radians(45)
    z0, z1 = P('RingBayZ') - P('RingT') / 2, P('Ring3Z') + P('RingT') / 2
    rod(c, 'z', P('RodR') * math.cos(a), P('RodR') * math.sin(a), P('RodD'), z0, z1, name='Carbon rod')
    for ang in (90, 180, 270): add_copy(G('InternalFrame'), c, ang)
    set_mat(c, 'Carbon rod', P('D_Carbon'), 'Steel, Carbon'); paint(c, 'grey')
    log(f'internal frame: 4 rings, 4 rods {z1 - z0:.0f} mm long')

    # battery: two modules, each on its own sled
    bw, bt, bl = P('BattW'), P('BattT'), P('BattModL')
    for i, bz in ((1, P('Batt1Z0')), (2, P('Batt2Z0'))):
        c = part('Battery', f'BatteryModule{i}')
        prism(c, 'z', -bw / 2, -bt / 2, bw / 2, bt / 2, bz, bz + bl, name='6S1P 21700 module')
        set_mass(c, 'battery module 6S1P', P('M_BattMod')); paint(c, 'blue')
        c = part('Battery', f'BatterySled{i}')
        s = prism(c, 'z', -bw / 2 - 3, -bt / 2 - 2, bw / 2 + 3, bt / 2 + 2, bz - 3, bz, name=f'BatterySled{i}')
        for ys in (1, -1):
            wall = prism(c, 'z', -bw / 2 + 6, min(ys * bt / 2, ys * (bt / 2 + 2)), bw / 2 - 6, max(ys * bt / 2, ys * (bt / 2 + 2)), bz, bz + 40)
            combine(c, s, wall, JOIN)
        lip = prism(c, 'z', bw / 2, -bt / 2 - 2, bw / 2 + 3, bt / 2 + 2, bz, bz + 12)      # pull tab on the hatch side
        combine(c, s, lip, JOIN)
        set_mat(c, 'ASA', P('D_ASA')); paint(c, 'grey')
    c = part('PayloadBay', 'BottomDoor')
    dr = P('SkirtBaseD') / 2 - 18 - P('Fit')
    b = rod(c, 'z', 0, 0, 2 * dr, P('BaseFlangeT') - P('DoorT'), P('BaseFlangeT'), name='BottomDoor')
    for k in range(3):
        a = math.radians(60 + 120 * k)
        rod(c, 'z', (dr - 6) * math.cos(a), (dr - 6) * math.sin(a), P('LatchD'), 0, 10, CUT, b)
    rod(c, 'z', 0, 0, P('SensorWinD'), 0, 10, CUT, b)          # sensor window: clear cover or filter mesh over it
    # TODO(latch): the three quarter-turn receivers on the base flange are not modelled.
    set_mat(c, 'ASA', P('D_ASA')); paint(c, 'grey')
    log('battery: two 6S1P modules stacked above the spars, each on a sled that slides out through the battery hatch; bottom door with sensor window')

    # payload bay
    c = part('PayloadBay', 'PayloadRails')
    z0, H, D = P('BayZ0'), P('BayH'), P('BayD')
    # two rails at 70 and 250 deg: clear of the seam flanges, the carbon rods and the payload hatch
    r1 = radial_box(c, 70, D / 2 + 0.4, D / 2 + 4.4, 6, z0, z0 + H, name='rail')
    r2 = radial_box(c, 250, D / 2 + 0.4, D / 2 + 4.4, 6, z0, z0 + H)
    # ceiling plate that ties the rails together, with the connector; the cartridge slides up from the bottom door
    b = rev_poly(c, [(0, z0 + H - 1.4), (D / 2 + 4.4, z0 + H - 1.4), (D / 2 + 4.4, z0 + H), (0, z0 + H)])
    combine(c, b, [r1, r2], JOIN)                                        # one join, so both rails end up in one body
    prism(c, 'z', -6.2, -2.2, 6.2, 2.2, z0 + H - 3, z0 + H + 1, CUT, b)  # 4-pin connector pocket
    rod(c, 'z', 0, 30, 12, z0 + H - 3, z0 + H + 1, CUT, b)               # cable pass-through
    ri = P('BodyD') / 2 - P('WallT')
    for ys in (1, -1):                                                   # notches so the plate clears the seam flanges
        prism(c, 'z', -P('FlangeT') - 0.3, min(ys * (ri - P('FlangeW') - 0.3), ys * 60), P('FlangeT') + 0.3,
              max(ys * (ri - P('FlangeW') - 0.3), ys * 60), z0 + H - 3, z0 + H + 1, CUT, b)
    b.name = 'PayloadRails'
    set_mat(c, 'ASA', P('D_ASA')); paint(c, 'grey')
    c = part('PayloadBay', 'PayloadCartridge')
    rod(c, 'z', 0, 0, D - 2, z0 + 1, z0 + H - 2, name='Payload cartridge (sensors or ballast)')
    set_mass(c, 'payload', P('M_Payload')); paint(c, 'yellow')
    log('payload bay: rails with connector pocket, cartridge stand-in')

    # electronics stand-ins
    z = P('Ring3Z') + P('RingT') / 2 + 4         # electronics stack above the battery, in the nose
    for name, sx, sy, h, m, col in (('ESC', 36, 36, 7, P('M_ESC'), 'red'), ('FlightController', 36, 36, 8, P('M_FC'), 'green'),
                                    ('RadioVideoTelemetry', 30, 30, 14, P('M_Radio'), 'blue')):
        c = part('Electronics', name)
        prism(c, 'z', -sx / 2, -sy / 2, sx / 2, sy / 2, z, z + h, name=name)
        set_mass(c, name, m); paint(c, col); z += h + 4
    c = part('Electronics', 'GPS')
    gz = P('NoseCapStartZ') - 40
    prism(c, 'z', -12.5, -12.5, 12.5, 12.5, gz, gz + 8, name='GPS M10')
    set_mass(c, 'GPS', P('M_GPS')); paint(c, 'white')
    c = part('Electronics', 'Camera')
    cz = P('Height') - 52
    prism(c, 'z', -9.5, -9.5, 9.5, 9.5, cz, cz + 20, name='Camera 19 mm')
    set_mass(c, 'camera', P('M_Cam')); paint(c, 'red')
    c = part('Electronics', 'WiringAllowance')
    rod(c, 'z', 0, 0, 20, z + 3, z + 23, name='wiring (mass only)')
    rod(c, 'z', 0, 0, 12, z + 26, z + 36, name='fasteners (mass only)')
    vol_w = c.bRepBodies.item(0).volume; vol_f = c.bRepBodies.item(1).volume
    c.bRepBodies.item(0).material = material(f"Stand-in wiring ({P('M_Wiring'):g} g)", P('M_Wiring') / vol_w)
    c.bRepBodies.item(1).material = material(f"Stand-in fasteners ({P('M_Fasteners'):g} g)", P('M_Fasteners') / vol_f)
    paint(c, 'yellow')
    log('electronics: ESC, flight controller, radios, GPS, camera, wiring and fastener mass')

def stage_cradle():
    c = G('LaunchCradle')
    span = P('PodOffset') + P('PodD') / 2
    W = 2 * (span + P('CradleClear')); t = P('CradleWallT'); H = P('CradleH')
    occ, e = new_comp(c, 'Enclosure'); T['Enclosure'] = occ
    b = prism(e, 'z', -W / 2 - t, -W / 2 - t, W / 2 + t, W / 2 + t, -t, H, name='Enclosure')
    prism(e, 'z', -W / 2, -W / 2, W / 2, W / 2, 0, H + 1, CUT, b)
    loc = rev_poly(e, [(P('SkirtBaseD') / 2 + 0.5, 0), (P('SkirtBaseD') / 2 + 8, 0), (P('SkirtBaseD') / 2 + 8, 10), (P('SkirtBaseD') / 2 + 0.5, 10)])
    combine(e, b, loc, JOIN)
    for a in (0, 180):
        x = P('ChargePinR') * math.cos(math.radians(a))
        pad = prism(e, 'z', x - 6, -6, x + 6, 6, -2, 0, name='Charge pad')
        pad.material = material('Copper pad', 8.9, 'Steel, Carbon')
    b.material = material('Plywood', P('D_Ply'))
    paint(e, 'grey')
    occ, l = new_comp(c, 'Lid'); T['Lid'] = occ
    lb = prism(l, 'z', -W / 2 - t, -W / 2 - t, W / 2 + t, W / 2 + t, H, H + t, name='Lid')
    lb.material = material('Plywood', P('D_Ply'))
    paint(l, 'grey')
    T['hinge_pt'] = l.sketches.add(l.xYConstructionPlane).sketchPoints.add(C.Point3D.create(cm(-W / 2 - t), 0, cm(H)))
    log(f'launch cradle: {W + 2 * t:.0f} x {W + 2 * t:.0f} x {H + t:.0f} mm outside, props must be off or folded')

def stage_joints():
    root = des.rootComponent
    occs = {o.fullPathName: o for o in root.allOccurrences}
    def find(name, i=0):
        hits = [o for p, o in occs.items() if p.split('+')[-1].split(':')[0] == name]
        hits.sort(key=lambda o: o.fullPathName)
        return hits[i]
    base = find('Skirt')
    n = 0
    def rigid(a, b):
        nonlocal n
        inp = root.asBuiltJoints.createInput(a, b, None); inp.setAsRigidJointMotion(); root.asBuiltJoints.add(inp); n += 1
    fixed = ['CylinderHalfA', 'CylinderHalfB', 'Nose', 'NoseCap', 'BatteryHatch', 'Spar_FB', 'Spar_LR',
             'RingBay', 'Ring1', 'Ring2', 'Ring3', 'BottomDoor', 'PayloadRails', 'PayloadCartridge', 'ESC', 'FlightController',
             'RadioVideoTelemetry', 'GPS', 'Camera', 'WiringAllowance']
    for name in fixed: rigid(find(name), base)
    for name in ('Wing_FB', 'Wing_LR', 'Pod_FB', 'Pod_LR'):
        for i in range(2): rigid(find(name, i), base)
    for i in range(4): rigid(find('Rod', i), base); rigid(find('Motor', i), base)
    # each battery module rides on its sled; each sled slides out of its side hatch along +X
    for i in (1, 2):
        rigid(find(f'BatteryModule{i}'), find(f'BatterySled{i}'))
        sled = find(f'BatterySled{i}')
        sk = sled.component.sketches.add(sled.component.xYConstructionPlane)
        pt = sk.sketchPoints.add(C.Point3D.create(0, 0, 0)).createForAssemblyContext(sled)
        inp = root.asBuiltJoints.createInput(sled, base, F.JointGeometry.createByPoint(pt))
        inp.setAsSliderJointMotion(F.JointDirections.XAxisJointDirection)
        j = root.asBuiltJoints.add(inp); n += 1
        lim = j.jointMotion.slideLimits
        lim.isMinimumValueEnabled = True; lim.minimumValue = 0
        lim.isMaximumValueEnabled = True; lim.maximumValue = cm(P('BattSlide'))
    # revolute: each prop on its motor axis
    for i in range(4):
        po, mo = find('Prop', i), find('Motor', i)
        pt = T['prop_axis_pt'].createForAssemblyContext(po)
        inp = root.asBuiltJoints.createInput(po, mo, F.JointGeometry.createByPoint(pt))
        inp.setAsRevoluteJointMotion(F.JointDirections.ZAxisJointDirection); root.asBuiltJoints.add(inp); n += 1
    # cradle: enclosure fixed in place, lid hinged on its back edge
    enc, lid = find('Enclosure'), find('Lid')
    try: enc.isGrounded = True
    except Exception: pass
    pt = T['hinge_pt'].createForAssemblyContext(lid)
    inp = root.asBuiltJoints.createInput(lid, enc, F.JointGeometry.createByPoint(pt))
    inp.setAsRevoluteJointMotion(F.JointDirections.YAxisJointDirection)
    j = root.asBuiltJoints.add(inp); n += 1
    rl = j.jointMotion.rotationLimits
    rl.isMinimumValueEnabled = True; rl.minimumValue = 0
    rl.isMaximumValueEnabled = True; rl.maximumValue = math.radians(110)
    try: base.isGrounded = True
    except Exception: pass
    log(f'joints: {n} (rigid for fixed parts, slider for the battery, revolute for props and the cradle lid)')

def stage_check():
    af = T['Airframe']
    pp = af.getPhysicalProperties(F.CalculationAccuracy.HighCalculationAccuracy)
    mass_g = pp.mass * 1000; cg = pp.centerOfMass
    cgz = cg.z * 10
    ac = P('WingLE_Z') - 0.25 * P('WingChord')
    margin = cgz - ac
    log(f"total mass {mass_g:.0f} g (first spec's target {P('TargetMass'):.0f} g, design range 1,800 to 2,500 g)")
    log(f"balance point Z {cgz:.1f} mm, X {cg.x * 10:.1f}, Y {cg.y * 10:.1f} (first spec's target Z {P('TargetCGZ'):.0f})")
    log(f"wing quarter-chord Z {ac:.1f} mm -> balance point is {margin:.1f} mm ahead of the wings alone "
        f"({'OK' if margin >= P('MinMargin') else 'TOO LITTLE'}, need {P('MinMargin'):.0f}). The nose adds lift too: "
        f"run sim/study.py for the full balance check with the body")
    rows = []
    for o in af.component.allOccurrences:
        if o.childOccurrences.count: continue
        p = o.getPhysicalProperties()
        rows.append((o.component.name, round(p.mass * 1000, 1)))
    # interference check between all leaf bodies of the airframe (stand-ins included)
    bodies = C.ObjectCollection.create()
    for o in af.component.allOccurrences:
        for b in o.bRepBodies:
            if b.isLightBulbOn: bodies.add(b)
    ii = des.createInterferenceInput(bodies); ii.areCoincidentFacesIncluded = False
    res = des.analyzeInterference(ii)
    hits = []
    for r in res:
        v = r.interferenceBody.volume * 1000
        nm = lambda e: (e.assemblyContext.name if e.assemblyContext else '') + '/' + e.name
        if v > 1: hits.append((nm(r.entityOne), nm(r.entityTwo), round(v)))
    log(f'overlaps bigger than 1 mm3: {len(hits)}', hits[:20])
    groups = {}
    for name, g in rows:
        key = name.split(' ')[0]; groups[key] = groups.get(key, 0) + g
    log('mass by part (g): ' + ', '.join(f'{k} {v:.0f}' for k, v in sorted(groups.items(), key=lambda kv: -kv[1])))
    return {'mass_g': round(mass_g), 'cg_mm': [round(cg.x * 10, 1), round(cg.y * 10, 1), round(cgz, 1)], 'wing_ac_z': ac,
            'margin_mm': round(margin, 1), 'parts': rows, 'overlaps': hits}

# ----------------------------------------------------------------------------------------------
# 4. RUN
# ----------------------------------------------------------------------------------------------
STAGES = [('parameters', None), ('component tree', stage_tree), ('fuselage', stage_fuselage), ('wings and spars', stage_wings),
          ('pods, motors, props', stage_pods), ('internals', stage_internals), ('launch cradle', stage_cradle),
          ('joints', stage_joints), ('weight and balance check', stage_check)]

def build(values=None):
    """Make a new design and build everything. Returns the check result."""
    global des
    LOG.clear(); T.clear(); _MATS.clear()
    doc = app.documents.add(C.DocumentTypes.FusionDesignDocumentType)
    des = F.Design.cast(app.activeProduct)
    des.designType = F.DesignTypes.ParametricDesignType
    result = None
    for name, fn in STAGES:
        try:
            if name == 'parameters': stage_parameters(values)
            else:
                r = fn()
                if name == 'weight and balance check': result = r
        except Exception:
            raise RuntimeError(f'stage "{name}" failed:\n{traceback.format_exc()}')
    for c in des.allComponents:
        try: c.isJointsFolderLightBulbOn = False
        except Exception: pass
    app.activeViewport.fit()
    return result

def read_existing_values():
    """If the open design was made by this script, take its parameter expressions so a re-run uses them."""
    try:
        d = F.Design.cast(app.activeProduct)
        if d and d.userParameters.itemByName('BodyD') and d.userParameters.itemByName('PodOffset'):
            return {p.name: p.expression for p in d.userParameters}
    except Exception:
        pass
    return None

def run(context):
    ui = app.userInterface
    try:
        res = build(read_existing_values())
        ui.messageBox('Drone built.\n\n' + '\n'.join(LOG[-6:]), 'drone_builder')
    except Exception as e:
        ui.messageBox(str(e), 'drone_builder: a stage failed')
