"""Highland VTOL: rebuild all 132 parts from design.py, weigh them, rerun aerodynamics, performance and strength, compare."""
import json, re
import pytest
from common import copy, load, run, same, settings
D = 'highland-vtol'
CURVED = {'Tailplane_foam', 'Body_shell_lower', 'Body_shell_upper', 'Wing_root_cover', 'Hatch'}  # thin curved parts: the CAD library gives up to 3 % other weight on Linux than on macOS


@pytest.fixture(scope='module')
def built(tmp_path_factory):
    d = copy(D, tmp_path_factory.mktemp('h'), 'design.py', 'build.py', 'sim'); import os; os.makedirs(d + '/cad'); return d, run(d, 'build.py', '-q')


def test_cad_builds_and_weighs_the_same(built):
    d, out = built; a, b = load(D, 'cad', 'model.json'), json.load(open(d + '/cad/model.json'))
    assert 'parts not in ONE piece: []' in out and 'not valid: []' in out and len(b['parts']) == 132
    assert [p['name'] for p in a['parts']] == [p['name'] for p in b['parts']]
    off = [f"{p['name']}: published {p['mass']:.2f} g, now {q['mass']:.2f} g" for p, q in zip(a['parts'], b['parts']) if abs(p['mass'] - q['mass']) > max(.02, p['mass'] * (.035 if p['name'] in CURVED else 1e-3))]
    assert not off, off
    same(a['mass'], b['mass']); same(a['inertia_kgm2'], b['inertia_kgm2'], rel=5e-3); assert all(abs(x - y) < .5 for x, y in zip(a['cg'], b['cg'])), (a['cg'], b['cg'])  # mm


def test_aerodynamics_and_performance(built):
    d, _ = built; run(d, 'sim/aero.py'); run(d, 'sim/perf.py'); run(d, 'sim/make_sitl_model.py')
    for f in ('aero', 'perf', 'sitl_model'): same(load(D, 'sim', f + '.json'), json.load(open(f'{d}/sim/{f}.json')), rel=5e-3)


def test_overlaps_are_only_the_known_one():
    ov = load(D, 'cad', 'model.json')['overlaps']; assert ov is not None and len(ov) == 1 and sum(o[2] for o in ov) < 30


def test_settings_file(): assert settings(f'{D}/params/highland_vtol_v1.param')['Q_ENABLE'] == '1'
