#!/usr/bin/env python3
"""One command for everything.   python3 run.py <task> [design]

    check                  rebuild and rerun what a normal computer can, compare with the published numbers (about 2 minutes; CI runs this)
    cad highland-vtol      rebuild every part and export STEP, STL and workshop files (about 3 minutes)
    study [design]         flight model, strength and range, rewrites sim results
    fly <design>           ArduPilot simulator flights. Needs ArduPlane 4.7.3 SITL built in $AP_DIR (default ~/ardupilot-4.7.3)
    render <design>        studio pictures. Needs Blender 4.2 or newer ($BLENDER, or `blender` on the PATH)
    docs                   fill the number tables in the READMEs and rebuild the web pages in docs/
designs: tail-sitter-t1, guardian, highland-vtol. The two tail-sitters are drawn in Autodesk Fusion: see their READMEs for the CAD.
"""
import os, shutil, subprocess, sys
ROOT = os.path.dirname(os.path.abspath(__file__)); PY = sys.executable; ALL = ('tail-sitter-t1', 'guardian', 'highland-vtol')
SHOTS = {'tail-sitter-t1': 'hero inside flight below top', 'guardian': 'hero inside flight nose motor feet', 'highland-vtol': 'hero rear top camera inside skeleton exploded'}


def sh(*cmd, cwd=ROOT): print('$', ' '.join(os.path.relpath(c, ROOT) if str(c).startswith(ROOT) else str(c) for c in cmd), flush=True); subprocess.run([str(c) for c in cmd], cwd=cwd, check=True)
def cad(d):
    if d != 'highland-vtol': sys.exit(f'{d} is drawn in Autodesk Fusion: run the script in {d}/cad/fusion (steps in {d}/README.md)')
    sh(PY, f'{d}/build.py', '-x'); sh(PY, f'{d}/tools/shop_files.py')
def study(d):
    for f in {'tail-sitter-t1': ('study.py', 'optimise.py'), 'guardian': ('sizing.py', 'study.py'), 'highland-vtol': ('aero.py', 'perf.py', 'make_sitl_model.py')}[d]: sh(PY, f'{d}/sim/{f}')
def fly(d, *extra):
    if d == 'highland-vtol':
        for name, wind in (('still', 0), ('wind7', 7), ('wind10', 10)): sh(PY, f'{d}/sim/fly_test.py', f'{d}/params/highland_vtol_v1.param', f'{d}/sim/sitl_model.json', f'{d}/sim/fly_{name}.json', wind)
    else: sh(PY, f'{d}/sim/run_matrix.py', *extra)
def render(d, *shots):
    b = os.environ.get('BLENDER') or shutil.which('blender') or '/Applications/Blender.app/Contents/MacOS/Blender'
    if d == 'highland-vtol':
        if not os.path.isdir(f'{ROOT}/{d}/cad/stl'): sh(PY, f'{d}/build.py', '-x')
    else: sh(PY, 'tools/step_to_mesh.py', d)
    sh(b, '-b', '-P', 'tools/render.py', '--', d, *(shots or SHOTS[d].split()))


if __name__ == '__main__':
    task, *rest = sys.argv[1:] or ['help']; d = rest[0] if rest else None
    if task in ('cad', 'fly', 'render') and d not in ALL or task == 'study' and d and d not in ALL or task not in ('check', 'cad', 'study', 'fly', 'render', 'docs'): sys.exit(__doc__)
    if task == 'check': sh(PY, '-m', 'pytest', '-q', 'tests')
    elif task == 'docs': sh(PY, 'tools/make_docs.py')
    elif task == 'study': [study(x) for x in ([d] if d else ALL)]
    else: {'cad': cad, 'fly': fly, 'render': render}[task](*rest)
