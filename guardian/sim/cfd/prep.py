#!/usr/bin/env python3
"""Turn cad/cfd/*.stl (CAD millimetres, standing: Z up to the nose, +X camera side) into sim/cfd/stl/<group>.stl in the
airflow axes, metres: air flows along +x, the nose points to -x, +z = camera side (top in flight), y = CAD Y.   python3 sim/cfd/prep.py"""
import glob, os, struct
H = os.path.dirname(os.path.abspath(__file__)); SRC = os.path.join(H, '..', '..', 'cad', 'cfd'); OUT = os.path.join(H, 'stl'); os.makedirs(OUT, exist_ok=True)
GROUPS = dict(body=['body'], wings=['wings'], pods=['pods', 'pods_motor'], fins=['fins', 'fins_foot'])
def read(f):
    b = open(f, 'rb').read(); n = struct.unpack('<I', b[80:84])[0]; tris = []
    for i in range(n):
        v = struct.unpack('<12f', b[84 + 50 * i:84 + 50 * i + 48]); tris.append(v)
    return tris
import json
TR = json.load(open(os.path.join(SRC, 'transforms.json')))
T = lambda x, y, z: (-z / 1000, y / 1000, x / 1000)
def placed(f, tris):
    m = TR.get(os.path.basename(f))
    if not m: return tris                                    # body and motors were drawn in place
    R = [m[0:3], m[4:7], m[8:11]]; t = (m[3] * 10, m[7] * 10, m[11] * 10)          # Fusion gives cm
    ap = lambda p, tr=True: tuple(sum(R[i][j] * p[j] for j in range(3)) + (t[i] if tr else 0) for i in range(3))
    return [ap(v[0:3], False) + ap(v[3:6]) + ap(v[6:9]) + ap(v[9:12]) for v in tris]
for g, pre in GROUPS.items():
    tris = []
    for p in pre:
        for f in sorted(glob.glob(os.path.join(SRC, p + '_[0-9]*.stl'))): tris += placed(f, read(f))
    with open(os.path.join(OUT, g + '.stl'), 'wb') as o:
        o.write(g.encode().ljust(80, b' ')); o.write(struct.pack('<I', len(tris)))
        for v in tris:
            n = T(*v[0:3]); n = (n[0] * 1000, n[1] * 1000, n[2] * 1000)
            o.write(struct.pack('<12fH', *n, *T(*v[3:6]), *T(*v[6:9]), *T(*v[9:12]), 0))
    xs = [T(*v[3 + 3 * k:6 + 3 * k]) for v in tris for k in range(3)]
    print(g, len(tris), 'triangles', [round(min(p[i] for p in xs), 3) for i in range(3)], [round(max(p[i] for p in xs), 3) for i in range(3)])
