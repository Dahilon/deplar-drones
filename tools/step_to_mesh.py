#!/usr/bin/env python3
"""Turn a design's STEP file into triangle meshes for the pictures: build/<design>/scene.json and one STL per part, millimetres, in place.
Needs only CadQuery, not Fusion.   python3 tools/step_to_mesh.py tail-sitter-t1 | guardian | highland-vtol"""
import json, os, re, shutil, sys, time
import cadquery as cq
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
STEP = {'tail-sitter-t1': 'cad/step/tailsitter.step', 'guardian': 'cad/step/guardian.step', 'highland-vtol': 'cad/highland_vtol_v1.step'}


def parts(path):
    """(name, shape in place) for every solid in the file."""
    def walk(node, loc, name):
        here = loc * node.loc; name = node.name if node.obj is not None and not re.match(r'^(=>|[0-9a-f-]{30,})', node.name) else name or node.name
        if node.obj is not None:
            s = (node.obj.val() if isinstance(node.obj, cq.Workplane) else node.obj).moved(here)
            for k, solid in enumerate(s.Solids() or [s]): yield name, k, solid
        for c in node.children: yield from walk(c, here, node.name)
    yield from walk(cq.Assembly.load(path), cq.Location(), '')


def main(design):
    out = os.path.join(ROOT, 'build', design); shutil.rmtree(out, ignore_errors=True); os.makedirs(out); t = time.time(); scene = []; seen = {}
    for name, k, s in parts(os.path.join(ROOT, design, STEP[design])):
        base = re.sub(r'[^A-Za-z0-9_.-]+', '_', name); n = seen[base] = seen.get(base, 0) + 1; f = f'{base}__{n}.stl'
        cq.exporters.export(cq.Workplane(obj=s), os.path.join(out, f), tolerance=.05, angularTolerance=.12); scene.append(dict(part=re.sub(r':\d+$', '', name), name=f[:-4], file=f))
    json.dump(scene, open(os.path.join(out, 'scene.json'), 'w'), indent=0); print(f'{design}: {len(scene)} solids in {time.time() - t:.0f} s -> build/{design}')


if __name__ == '__main__': main(sys.argv[1])
