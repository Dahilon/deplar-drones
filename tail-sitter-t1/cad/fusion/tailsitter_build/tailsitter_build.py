"""Tail-sitter T1: build the whole model in Autodesk Fusion and export everything the rest of this repository reads.

Run it in Fusion: UTILITIES > ADD-INS > Scripts and Add-Ins > + > pick this folder > Run.

Writes into tail-sitter-t1/cad/: model.json (weight, balance, inertia, print sizes), step/tailsitter.step and stl/*.stl (one per printed part).
The new Fusion document is left open when a person runs the script. Set KEEP_OPEN = False to close it again without saving.
"""
import json, os, time, traceback
import adsk, adsk.core as C, adsk.fusion as F
HERE = os.path.dirname(os.path.abspath(__file__)); CAD = os.path.dirname(os.path.dirname(HERE)); KEEP_OPEN = True
PRINTED = ['Skirt', 'CylinderHalfA', 'CylinderHalfB', 'BatteryHatch', 'Nose', 'NoseCap', 'Wing_FB', 'Wing_LR', 'Pod_FB', 'Pod_LR',
           'RingBay', 'Ring1', 'Ring2', 'Ring3', 'BatterySled1', 'BatterySled2', 'BottomDoor', 'PayloadRails']


def load():
    p = os.path.join(HERE, 'tailsitter_builder.py'); ns = {'__name__': 'tailsitter_builder', '__file__': p}
    exec(compile(open(p, encoding='utf-8').read(), p, 'exec'), ns); return ns


def fits(d, bed): return all(x <= y for x, y in zip(sorted(d), sorted(bed)))


def export(ns, result):
    des = ns['des']; root = des.rootComponent; em = des.exportManager; info = {'design': 'Tail-sitter T1', 'parts': {}}
    comps = {c.name: c for c in des.allComponents}; os.makedirs(os.path.join(CAD, 'stl'), exist_ok=True); os.makedirs(os.path.join(CAD, 'step'), exist_ok=True)
    for n in PRINTED:
        b = comps[n].bRepBodies.item(0); bb = b.boundingBox; dims = [round((getattr(bb.maxPoint, k) - getattr(bb.minPoint, k)) * 10, 1) for k in 'xyz']
        o = em.createSTLExportOptions(b, os.path.join(CAD, 'stl', n + '.stl')); o.meshRefinement = F.MeshRefinementSettings.MeshRefinementMedium; em.execute(o)
        info['parts'][n] = {'size_mm': dims, 'grams': round(b.physicalProperties.mass * 1000, 1), 'count': sum(1 for oc in root.allOccurrences if oc.component.name == n),
                            'material': b.material.name, 'fits_256': fits(dims, (256, 256, 256)), 'fits_220': fits(dims, (220, 220, 250))}
    af = [o for o in root.occurrences if o.component.name == 'Airframe'][0]
    pp = af.getPhysicalProperties(F.CalculationAccuracy.HighCalculationAccuracy); _, ixx, iyy, izz, *_r = pp.getXYZMomentsOfInertia()   # kg cm2 about the world origin
    m = pp.mass; c = (pp.centerOfMass.x, pp.centerOfMass.y, pp.centerOfMass.z)
    I = [(ixx - m * (c[1] ** 2 + c[2] ** 2)) / 1e4, (iyy - m * (c[0] ** 2 + c[2] ** 2)) / 1e4, (izz - m * (c[0] ** 2 + c[1] ** 2)) / 1e4]           # moved to the centre of mass, kg m2
    bb = af.boundingBox; info['height_mm'] = round((bb.maxPoint.z - bb.minPoint.z) * 10, 1)                   # a little under Height: the camera window opens the tip
    info.update(mass_kg=round(m, 4), cg_mm=[round(v * 10, 1) + 0.0 for v in c], inertia_kgm2_about_cg=[round(v, 5) for v in I], check=result,
                params={p.name: round(p.value * 10, 3) if p.unit == 'mm' else p.value for p in des.userParameters})
    json.dump(info, open(os.path.join(CAD, 'model.json'), 'w'), indent=1)
    em.execute(em.createSTEPExportOptions(os.path.join(CAD, 'step', 'tailsitter.step'), af.component))
    return info


def make(keep_open, values=None):
    app = C.Application.get(); before = app.activeDocument; ns = load(); t = time.time(); mine = None
    try:
        n0 = app.documents.count
        try: result = ns['build'](values if values is not None else ns['read_existing_values']())
        finally: mine = app.activeDocument if app.documents.count > n0 else None
        info = export(ns, result); log = list(ns['LOG'])
    finally:
        if mine and not keep_open:
            mine.close(False)
            if before and before.isValid: before.activate()
    return info, log, round(time.time() - t)


def run(context):
    ui = C.Application.get().userInterface
    try: _, log, secs = make(KEEP_OPEN); ui.messageBox('Tail-sitter T1 built and exported in %d s.\n\n' % secs + '\n'.join(log[-6:]), 'Tail-sitter T1')
    except Exception: ui.messageBox(traceback.format_exc(), 'Tail-sitter T1: failed')
