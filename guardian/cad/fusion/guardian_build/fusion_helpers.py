"""Small drawing helpers for guardian_builder.py: sketches, solids, placing copies, materials and part weights in Autodesk Fusion.

Sizes are in millimetres; Fusion works in centimetres inside, so every length goes through cm(). Origin on the body axis at the
ground, Z up toward the nose. guardian_build.py loads this file and guardian_builder.py into one namespace."""
import adsk.core as C
import adsk.fusion as F
import math, os, json, traceback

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
T = {}   # occurrences and components by name, filled as we build

def stage_parameters(values=None):
    for name, expr, unit, comment in PARAMS:
        e = (values or {}).get(name, expr)
        p = des.userParameters.itemByName(name)
        if p: p.expression = e
        else: des.userParameters.add(name, C.ValueInput.createByString(e if unit else e), unit, comment)
    log(f'parameters: {len(PARAMS)}')

def G(name): return T[name].component

def part(group, name):
    occ, c = new_comp(G(group), name); T[name] = occ; return c
