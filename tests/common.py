import json, math, os, re, shutil, subprocess, sys
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
load = lambda *p: json.load(open(os.path.join(ROOT, *p)))


def copy(design, tmp, *keep):
    """a scratch copy of the parts of a design a script needs, so a test never changes the published files."""
    for k in keep:
        s, d = os.path.join(ROOT, design, k), os.path.join(tmp, design, k); os.makedirs(os.path.dirname(d), exist_ok=True)
        shutil.copytree(s, d, ignore=shutil.ignore_patterns('__pycache__', 'stl', 'step', 'mesh', 'shop')) if os.path.isdir(s) else shutil.copy(s, d)
    return os.path.join(tmp, design)


def run(cwd, *cmd):
    p = subprocess.run([sys.executable, *cmd], cwd=cwd, capture_output=True, text=True, timeout=900); assert p.returncode == 0, p.stdout[-1500:] + p.stderr[-2500:]; return p.stdout


def same(a, b, rel=1e-3, path=''):
    """every number in two result files, to one part in a thousand (or the last printed digit)."""
    if isinstance(a, dict): assert a.keys() == b.keys(), path; return sum(same(a[k], b[k], rel, f'{path}/{k}') for k in a)
    if isinstance(a, list): assert len(a) == len(b), path; return sum(same(x, y, rel, f'{path}[{i}]') for i, (x, y) in enumerate(zip(a, b)))
    if isinstance(a, (int, float)) and not isinstance(a, bool) and isinstance(b, (int, float)): assert math.isclose(a, b, rel_tol=rel, abs_tol=2e-3), f'{path}: published {a}, now {b}'
    else: assert a == b, f'{path}: published {a!r}, now {b!r}'
    return 1


def settings(path):
    rows = [l.split('#')[0].strip() for l in open(os.path.join(ROOT, path))]; rows = [re.split(r'[,\s]+', l) for l in rows if l]; assert all(len(r) == 2 for r in rows); [float(v) for _, v in rows]
    names = [n for n, _ in rows]; assert len(names) == len(set(names)), 'a setting is given twice'; return dict(rows)
