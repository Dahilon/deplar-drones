"""Guardian: the published study can be made again from the CAD numbers and the airflow results, and the CAD file is whole."""
import json, os
import cadquery as cq
from common import ROOT, copy, load, run, same, settings
D = 'guardian'


def test_study_matches_published_numbers(tmp_path):
    d = copy(D, tmp_path, 'sim', 'cad/model.json'); os.remove(f'{d}/sim/results/study.json'); run(d, 'sim/study.py')
    assert same(load(D, 'sim', 'results', 'study.json'), json.load(open(f'{d}/sim/results/study.json'))) > 500


def test_step_file():
    s = cq.importers.importStep(f'{ROOT}/{D}/cad/step/guardian.step'); p = load(D, 'cad', 'model.json')['params']; b = cq.Compound.makeCompound(s.vals()).BoundingBox()
    assert sum(len(v.Solids()) for v in s.vals()) == 97; assert abs(b.zmax - p['Height']) < 1 and abs(b.zmin) < 1


def test_no_overlapping_parts(): assert load(D, 'cad', 'model.json')['overlaps'] == []


def test_airflow_surfaces_can_be_prepared(tmp_path):
    copy(D, tmp_path, 'sim'); import shutil; [shutil.copytree(f'{ROOT}/{D}/cad/{k}', f'{tmp_path}/{D}/cad/{k}') for k in ('cfd', 'mesh')]
    out = run(f'{tmp_path}/{D}', 'sim/cfd/prep.py'); assert [l.split()[0] for l in out.splitlines()] == ['body', 'wings', 'pods', 'fins']


def test_settings_file(): assert settings(f'{D}/params/guardian.param')['Q_TAILSIT_ENABLE'] == '2'
