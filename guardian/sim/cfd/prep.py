#!/usr/bin/env python3
"""Turn the CAD's outside surfaces (cad/cfd/transforms.json and the STL files it lists: CAD axes, standing, Z up to the nose, +X camera
side) into sim/cfd/stl/<group>.stl in the airflow axes, metres: air flows along +x, the nose points to -x, +z = camera side (top in
flight), y = CAD Y.   python3 sim/cfd/prep.py"""
import json, os, re, struct
H = os.path.dirname(os.path.abspath(__file__)); SRC = os.path.join(H, '..', '..', 'cad', 'cfd'); OUT = os.path.join(H, 'stl')
GROUPS = dict(body=['body'], wings=['wings'], pods=['pods', 'pods_motor'], fins=['fins', 'fins_foot'])
T = lambda p: (-p[2] / 1000, p[1] / 1000, p[0] / 1000)


def read(f):
    b = open(f, 'rb').read(); n = struct.unpack('<I', b[80:84])[0]
    return [struct.unpack('<12f', b[84 + 50 * i:132 + 50 * i]) for i in range(n)]


def placed(m, tris):
    R = [m[0:3], m[4:7], m[8:11]]; t = (m[3] * 10, m[7] * 10, m[11] * 10)          # Fusion gives cm
    ap = lambda p, move=1: tuple(sum(R[i][j] * p[j] for j in range(3)) + t[i] * move for i in range(3))
    return [(ap(v[0:3], 0), ap(v[3:6]), ap(v[6:9]), ap(v[9:12])) for v in tris]


if __name__ == '__main__':
    os.makedirs(OUT, exist_ok=True); TR = json.load(open(os.path.join(SRC, 'transforms.json')))
    for g, pre in GROUPS.items():
        tris = [t for name, e in sorted(TR.items()) if re.sub(r'_\d+$', '', name) in pre for t in placed(e['m'], read(os.path.join(SRC, e['file'])))]
        with open(os.path.join(OUT, g + '.stl'), 'wb') as o:
            o.write(g.encode().ljust(80, b' ')); o.write(struct.pack('<I', len(tris)))
            for n, *v in tris: n = T(n); o.write(struct.pack('<12fH', *(x * 1000 for x in n), *T(v[0]), *T(v[1]), *T(v[2]), 0))
        P = [T(p) for t in tris for p in t[1:]]; lim = lambda f: [round(f(p[i] for p in P), 3) for i in range(3)]
        print(g, len(tris), 'triangles', lim(min), lim(max))
