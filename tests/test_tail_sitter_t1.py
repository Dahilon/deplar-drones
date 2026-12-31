"""Tail-sitter T1: the published study can be made again from the CAD numbers, and the CAD file matches its part list."""
import os
import cadquery as cq
from common import ROOT, copy, load, run, same, settings
D = 'tail-sitter-t1'


def test_study_matches_published_numbers(tmp_path):
    d = copy(D, tmp_path, 'sim', 'cad/model.json'); os.remove(f'{d}/sim/results/study.json'); run(d, 'sim/study.py')
    import json; assert same(load(D, 'sim', 'results', 'study.json'), json.load(open(f'{d}/sim/results/study.json'))) > 700


def test_step_file():
    s = cq.importers.importStep(f'{ROOT}/{D}/cad/step/tailsitter.step'); b = cq.Compound.makeCompound(s.vals()).BoundingBox()
    assert sum(len(v.Solids()) for v in s.vals()) == 46; assert abs(b.zmax - load(D, 'cad', 'model.json')['height_mm']) < .5 and abs(b.zmin) < .5


def test_every_printed_part_has_a_file_and_fits_the_bed():
    for n, p in load(D, 'cad', 'model.json')['parts'].items(): assert p['fits_220'], n; assert os.path.getsize(f'{ROOT}/{D}/cad/stl/{n}.stl') > 500, n


def test_settings_file(): assert settings(f'{D}/params/tailsitter.param')['Q_TAILSIT_ENABLE'] == '2'
