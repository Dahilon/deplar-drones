"""Guardian: build the whole model in Autodesk Fusion and export everything the rest of this repository reads.

Run it in Fusion: UTILITIES > ADD-INS > Scripts and Add-Ins > + > pick this folder > Run.

Writes into guardian/cad/: model.json (weight, balance, inertia, part table), step/guardian.step, mesh/*.stl with transforms.json
(for the pictures) and cfd/*.stl with transforms.json (smooth outside shape for the airflow simulation).
The new Fusion document is left open when a person runs the script. Set KEEP_OPEN = False to close it again without saving.
"""
import json, math, os, shutil, time, traceback
import adsk, adsk.core as C, adsk.fusion as F
HERE = os.path.dirname(os.path.abspath(__file__)); CAD = os.path.dirname(os.path.dirname(HERE)); KEEP_OPEN = True


def load():
    ns = {'__name__': 'fusion_helpers', '__file__': os.path.join(HERE, 'fusion_helpers.py')}
    for f in ('fusion_helpers.py', 'guardian_builder.py'):
        p = os.path.join(HERE, f); exec(compile(open(p, encoding='utf-8').read(), p, 'exec'), ns)
    return ns


def leaves(af): return [o for o in af.component.allOccurrences if not o.childOccurrences.count]
def clean(d): shutil.rmtree(d, ignore_errors=True); os.makedirs(d)
def stl(em, body, path):
    o = em.createSTLExportOptions(body, path); o.meshRefinement = F.MeshRefinementSettings.MeshRefinementHigh; o.isBinaryFormat = True; em.execute(o)


def export(ns, result):
    des = ns['des']; root = des.rootComponent; em = des.exportManager
    af = [o for o in root.occurrences if o.component.name == 'Airframe'][0]; other = [o for o in root.occurrences if o.component.name.startswith('OtherPack')][0]
    liion = [o for o in leaves(af) if o.component.name == 'BatteryLiIon'][0]

    def props(o):
        p = o.getPhysicalProperties(F.CalculationAccuracy.HighCalculationAccuracy); _, ixx, iyy, izz, *_r = p.getXYZMomentsOfInertia()
        c = p.centerOfMass; return p.mass, (c.x, c.y, c.z), (ixx, iyy, izz)                                       # kg, cm, kg cm2 about the world origin

    def at_cg(m, c, I): return [(I[0] - m * (c[1] ** 2 + c[2] ** 2)) / 1e4, (I[1] - m * (c[0] ** 2 + c[2] ** 2)) / 1e4, (I[2] - m * (c[0] ** 2 + c[1] ** 2)) / 1e4]
    mA, cA, IA = props(af); mL, cL, IL = props(liion); mP, cP, IP = props(other)
    m2 = mA - mL + mP; c2 = [(mA * cA[k] - mL * cL[k] + mP * cP[k]) / m2 for k in range(3)]; I2 = [IA[k] - IL[k] + IP[k] for k in range(3)]
    pack = lambda m, c, I: dict(mass_kg=round(m, 4), cg_mm=[round(v * 10, 1) for v in c], inertia_kgm2_about_cg=[round(v, 5) for v in at_cg(m, c, I)])
    info = dict(design='Guardian', version='v3', packs=dict(liion=pack(mA, cA, IA), lipo=pack(m2, c2, I2)), overlaps=result['overlaps'],
                params={p.name: round(p.value * 10, 3) if p.unit == 'mm' else p.value for p in des.userParameters})
    rows, area, seen, nth, M, Cf = {}, {}, {}, {}, {}, {}
    mesh, cfd = os.path.join(CAD, 'mesh'), os.path.join(CAD, 'cfd'); clean(mesh); clean(cfd); os.makedirs(os.path.join(CAD, 'step'), exist_ok=True)
    group = {'Wing': 'wings', 'Pod': 'pods', 'Fin': 'fins', 'FinFoot': 'fins_foot'}
    for o in leaves(af):
        n = o.component.name; p = o.getPhysicalProperties(); b0 = o.component.bRepBodies.item(0)
        r = rows.setdefault(n, [0, 0, 0, b0.material.name]); r[0] += p.mass * 1000; r[1] += p.mass * 1000 * p.centerOfMass.z * 10; r[2] += 1
        if n in ('Fuselage', 'NoseCone', 'HatchCover', 'Wing', 'Pod', 'Fin', 'FinFoot'): area[n] = area.get(n, 0) + sum(b.area for b in o.bRepBodies) / 1e4       # m2, both sides of shells
        k = seen.get(n, 0); seen[n] = k + 1; m = list(o.transform2.asArray())                                      # a part's STL is in its own axes; this 4x4 (row-major, cm) puts it in place
        for j, b in enumerate(o.bRepBodies):
            nb = o.component.bRepBodies.item(j); f = f'{n}__{j}.stl'
            if not k: stl(em, nb, os.path.join(mesh, f))                                                          # copies share one file
            M[f'{n}__{k}_{j}'] = dict(file=f, m=m, body=nb.name, material=nb.material.name)
            g = group.get(n)
            if g: q = nth.get(g, 0); nth[g] = q + 1; Cf[f'{g}_{q}'] = dict(file=f'../mesh/{f}', m=m)
    info['mass_table'] = {k: dict(grams=round(v[0], 1), z_mm=round(v[1] / v[0], 1) if v[0] else 0, count=v[2], material=v[3]) for k, v in rows.items()}
    info['surface_m2'] = {k: round(v, 4) for k, v in area.items()}
    json.dump(info, open(os.path.join(CAD, 'model.json'), 'w'), indent=1)
    em.execute(em.createSTEPExportOptions(os.path.join(CAD, 'step', 'guardian.step'), af.component))
    # smooth outside for the airflow simulation: closed body without slot, hatch gap, scoops or vents; motors as plain cylinders; no propellers
    P = ns['P']; occ = root.occurrences.addNewComponent(C.Matrix3D.create()); c = occ.component; c.name = 'CFD temp'
    env = ns['envelope'](c, 0.0, 'body'); zb = P('PodBotZ'); mot = []
    for a in ns['WANG']: q = ns['rod'](c, 'z', P('PodOffset'), 0, P('MotorD'), zb - 2 - P('MotorH'), zb + 1); ns['turn_bodies'](c, q, a); mot.append(q)
    I4 = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]
    for f, b in [('body_0', env)] + [(f'pods_motor_{i}', b) for i, b in enumerate(mot)]: stl(em, b, os.path.join(cfd, f + '.stl')); Cf[f] = dict(file=f + '.stl', m=I4)
    occ.deleteMe()
    json.dump(M, open(os.path.join(mesh, 'transforms.json'), 'w'), indent=0); json.dump(Cf, open(os.path.join(cfd, 'transforms.json'), 'w'), indent=0)
    return info


def make(keep_open):
    app = C.Application.get(); before = app.activeDocument; ns = load(); t = time.time(); mine = None
    try:
        n0 = app.documents.count
        try: result = ns['build_guardian']()
        finally: mine = app.activeDocument if app.documents.count > n0 else None
        info = export(ns, result); log = list(ns['LOG'])
    finally:
        if mine and not keep_open:
            mine.close(False)
            if before and before.isValid: before.activate()
    return info, log, round(time.time() - t)


def run(context):
    ui = C.Application.get().userInterface
    try: _, log, secs = make(KEEP_OPEN); ui.messageBox('Guardian built and exported in %d s.\n\n' % secs + '\n'.join(log[-5:]), 'Guardian')
    except Exception: ui.messageBox(traceback.format_exc(), 'Guardian: failed')
