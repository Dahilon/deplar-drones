#!/usr/bin/env python3
"""Guardian airflow in OpenFOAM v1912.
Needs Linux with OpenFOAM v1912 (Ubuntu package `openfoam`) and MPI.   python3 cfd.py mesh | run <km/h> <deg> [height m] [steps] | table

Outside shape only (closed body, wings, pods with plain motor cylinders, fins with feet): smooth, propellers NOT there, no camera
slot, vents, gaps or screw heads. Half model: the mirror plane cuts through the camera side and the hatch side (and through two fins).
Air flows along +x, the nose points to -x, lift is +z (camera side). k-omega SST, fully turbulent skin with wall functions: a little
pessimistic for skin drag. Cases live in $CFD_DIR (default ~/guardian-cfd, about 2 GB); results go to sim/results/cfd.json. $CFD_PROCS = processors to use, an even number (default 4: more is slower when the computer is busy).
ALL MODELLED. Nothing here is a wind-tunnel or flight measurement.
"""
import json, math, os, re, shutil, subprocess, sys, threading, time
H = os.path.dirname(os.path.abspath(__file__)); W = os.path.expanduser(os.environ.get('CFD_DIR', '~/guardian-cfd')); NP = int(os.environ.get('CFD_PROCS', 4))
sys.path.insert(0, os.path.dirname(H)); from propulsion import air
CG = -json.load(open(os.path.join(H, '..', '..', 'cad', 'model.json')))['packs']['liion']['cg_mm'][2] / 1000
PARTS = ('body', 'wings', 'pods', 'fins'); RES = os.path.join(H, '..', 'results', 'cfd.json')
HEAD = 'FoamFile{version 2.0;format ascii;class %s;object %s;}\n'
def put(c, f, cls, body):
    if 'fv' not in f: body = re.sub(r'(?<=[A-Za-z0-9])\(', ' (', body)
    p = os.path.join(c, f); os.makedirs(os.path.dirname(p), exist_ok=True); open(p, 'w').write(HEAD % (cls, os.path.basename(f)) + body)
def sh(c, cmd, log): print('$', cmd, flush=True); r = subprocess.run(f'. /usr/share/openfoam/etc/bashrc 2>/dev/null; cd {c} && {cmd} > {log} 2>&1', shell=True, executable='/bin/bash'); print('  exit', r.returncode, flush=True); return r.returncode
SCH = """ddtSchemes{default steadyState;} gradSchemes{default cellLimited Gauss linear 1;grad(U) cellLimited Gauss linear 1;}
divSchemes{default none;div(phi,U) bounded Gauss linearUpwind grad(U);div(phi,k) bounded Gauss limitedLinear 1;div(phi,omega) bounded Gauss limitedLinear 1;div((nuEff*dev2(T(grad(U))))) Gauss linear;}
laplacianSchemes{default Gauss linear limited 0.5;} interpolationSchemes{default linear;} snGradSchemes{default limited 0.5;} wallDist{method meshWave;}\n"""
SOL = """solvers{ p{solver GAMG;smoother GaussSeidel;tolerance 1e-7;relTol 0.05;} Phi{solver GAMG;smoother GaussSeidel;tolerance 1e-6;relTol 0.01;}
 "(U|k|omega)"{solver smoothSolver;smoother symGaussSeidel;tolerance 1e-8;relTol 0.1;nSweeps 1;} }
SIMPLE{nNonOrthogonalCorrectors 0;consistent yes;residualControl{p 1e-5;U 1e-6;}} potentialFlow{nNonOrthogonalCorrectors 6;}
relaxationFactors{equations{U 0.85;k 0.7;omega 0.7;} fields{p 1.0;}}\n"""
def control(n, rho=1.2, w=200):
    fo = ''.join(f' F_{x}{{type forces;libs (forces);writeControl timeStep;writeInterval 1;patches (craft_{x});rho rhoInf;rhoInf {rho:.4f};CofR ({CG} 0 0);log no;}}\n' for x in PARTS)
    return f"""application simpleFoam;startFrom latestTime;startTime 0;stopAt endTime;endTime {n};deltaT 1;writeControl timeStep;writeInterval {w};purgeWrite 1;writeFormat binary;writePrecision 8;runTimeModifiable yes;
functions{{ F{{type forces;libs (forces);writeControl timeStep;writeInterval 1;patches ("craft.*");rho rhoInf;rhoInf {rho:.4f};CofR ({CG} 0 0);log no;}}
{fo} Y{{type yPlus;libs (fieldFunctionObjects);writeControl writeTime;}} }}\n"""
def mesh():
    c = f'{W}/mesh'; shutil.rmtree(c, ignore_errors=True); os.makedirs(c + '/constant/triSurface'); parts = PARTS
    for x in parts: shutil.copy(f'{H}/stl/{x}.stl', c + '/constant/triSurface/')
    put(c, 'system/controlDict', 'dictionary', control(1)); put(c, 'system/fvSchemes', 'dictionary', SCH); put(c, 'system/fvSolution', 'dictionary', SOL); put(c, 'system/decomposeParDict', 'dictionary', f'numberOfSubdomains {NP};method hierarchical;coeffs{{n ({NP // 2} 1 2);order xyz;}}\n')
    X0, X1, Y1, Z = -3.6, 6.0, 3.0, 3.0; d = .12; n = (round((X1 - X0) / d), round(Y1 / d), round(2 * Z / d))
    put(c, 'system/blockMeshDict', 'dictionary', f"""scale 1;vertices(({X0} 0 {-Z})({X1} 0 {-Z})({X1} {Y1} {-Z})({X0} {Y1} {-Z})({X0} 0 {Z})({X1} 0 {Z})({X1} {Y1} {Z})({X0} {Y1} {Z}));
blocks(hex(0 1 2 3 4 5 6 7)({n[0]} {n[1]} {n[2]}) simpleGrading(1 1 1));edges();
boundary(far{{type patch;faces((0 4 7 3)(1 2 6 5)(3 7 6 2)(0 3 2 1)(4 5 6 7));}} mirror{{type symmetryPlane;faces((0 1 5 4));}});mergePatchPairs();\n""")
    put(c, 'system/surfaceFeatureExtractDict', 'dictionary', ''.join(f'{x}.stl{{extractionMethod extractFromSurface;extractFromSurfaceCoeffs{{includedAngle 150;}}writeObj no;}}\n' for x in parts))
    lev = dict(body='(5 5)', wings='(6 6)', pods='(6 6)', fins='(6 7)'); lay = ''.join(f'craft_{x}{{nSurfaceLayers {4 if x != "fins" else 2};}}' for x in parts)
    put(c, 'system/snappyHexMeshDict', 'dictionary', f"""castellatedMesh true;snap true;addLayers true;
geometry{{ {''.join(f'{x}.stl{{type triSurfaceMesh;name craft_{x};}}' for x in parts)} near{{type searchableBox;min(-.75 0 -.34);max(.30 .34 .34);}} wake{{type searchableBox;min(-1.0 0 -.55);max(1.5 .55 .55);}} }}
castellatedMeshControls{{maxLocalCells 2000000;maxGlobalCells 5000000;minRefinementCells 10;maxLoadUnbalance 0.1;nCellsBetweenLevels 3;features({''.join(f'{{file "{x}.eMesh";level 6;}}' for x in parts)});
refinementSurfaces{{ {''.join(f'craft_{x}{{level {lev[x]};patchInfo{{type wall;}}}}' for x in parts)} }} resolveFeatureAngle 30;refinementRegions{{near{{mode inside;levels((1 3));}} wake{{mode inside;levels((1 2));}}}} locationInMesh(-2.03 1.01 1.03);allowFreeStandingZoneFaces true;}}
snapControls{{nSmoothPatch 3;tolerance 2;nSolveIter 60;nRelaxIter 5;nFeatureSnapIter 12;implicitFeatureSnap false;explicitFeatureSnap true;multiRegionFeatureSnap false;}}
addLayersControls{{relativeSizes false;layers{{ {lay} }} firstLayerThickness 0.0004;expansionRatio 1.3;minThickness 0.0001;nGrow 0;featureAngle 130;slipFeatureAngle 30;nRelaxIter 5;nSmoothSurfaceNormals 1;nSmoothNormals 3;nSmoothThickness 10;maxFaceThicknessRatio 0.6;maxThicknessToMedialRatio 0.4;minMedianAxisAngle 90;nBufferCellsNoExtrude 0;nLayerIter 50;nRelaxedIter 20;}}
meshQualityControls{{maxNonOrtho 65;maxBoundarySkewness 20;maxInternalSkewness 4;maxConcave 80;minVol 1e-16;minTetQuality -1e30;minArea -1;minTwist 0.02;minDeterminant 0.001;minFaceWeight 0.05;minVolRatio 0.01;minTriangleTwist -1;nSmoothScale 4;errorReduction 0.75;relaxed{{maxNonOrtho 75;}}}}
writeFlags(layerFields);mergeTolerance 1e-6;\n""")
    for cmd, l in (('blockMesh', 'b.log'), ('surfaceFeatureExtract', 's.log'), ('decomposePar -force', 'd.log'), (f'mpirun --use-hwthread-cpus --oversubscribe -np {NP} snappyHexMesh -overwrite -parallel', 'snappy.log'), ('reconstructParMesh -constant', 'r.log'), ('checkMesh', 'check.log')):
        if sh(c, cmd, l) and 'check' not in l: sys.exit(open(f'{c}/{l}').read()[-1500:])
    for p in range(NP): shutil.rmtree(f'{c}/processor{p}', ignore_errors=True)
    t = open(c + '/check.log').read(); print(re.findall(r'cells: +\d+|Mesh OK.*|Failed.*|Max non-ortho.*|Max skew.*', t)); print(open(c + '/snappy.log').read()[-800:])
def stop_when_settled(c, least=160, span=80, within=.015):
    """end the run early once drag and sideways force have both moved less than 1.5 % of the drag (or of the force itself) over the last 80 steps."""
    f = f'{c}/postProcessing/F/0/force.dat'
    while True:
        time.sleep(20)
        if not os.path.exists(f): continue
        R = [list(map(float, re.sub('[()]', ' ', l).split())) for l in open(f) if l.endswith('\n') and l[0] != '#'][-span:]
        if not R or R[-1][0] < least: continue
        d, z = [r[1] for r in R], [r[3] for r in R]
        if max(d) - min(d) < within * d[-1] and max(z) - min(z) < within * max(abs(z[-1]), d[-1]):
            t = open(f'{c}/system/controlDict').read(); open(f'{c}/system/controlDict', 'w').write(t.replace('stopAt endTime', 'stopAt writeNow')); print('settled at step', int(R[-1][0]), flush=True); return
def run(kmh, deg, h=0, n=300):
    rho, a = air(h); V = kmh / 3.6; nu = 1.79e-5 * ((288.15 - .0065 * h) / 288.15)**.76 / rho; c = f'{W}/v{kmh:g}_a{deg:g}_h{h:g}'; shutil.rmtree(c, ignore_errors=True); os.makedirs(c); shutil.copytree(f'{W}/mesh/constant', c + '/constant'); shutil.copytree(f'{W}/mesh/system', c + '/system')
    U = (V * math.cos(math.radians(deg)), V * math.sin(math.radians(deg))); k = 1.5 * (.003 * V)**2; om = k / (5 * nu); w = 'craft.*'
    put(c, 'constant/transportProperties', 'dictionary', f'transportModel Newtonian;nu {nu:.4e};\n'); put(c, 'constant/turbulenceProperties', 'dictionary', 'simulationType RAS;RAS{RASModel kOmegaSST;turbulence on;printCoeffs off;}\n'); put(c, 'system/controlDict', 'dictionary', control(int(n), rho))
    f = lambda nm, dim, v, far, wall, cls='volScalarField': put(c, '0/' + nm, cls, f'dimensions {dim};internalField uniform {v};boundaryField{{far{{{far}}} "{w}"{{{wall}}} mirror{{type symmetryPlane;}}}}\n')
    uv = f'({U[0]:.5f} 0 {U[1]:.5f})'; f('U', '[0 1 -1 0 0 0 0]', uv, f'type freestreamVelocity;freestreamValue uniform {uv};', 'type noSlip;', 'volVectorField'); f('p', '[0 2 -2 0 0 0 0]', 0, 'type freestreamPressure;freestreamValue uniform 0;', 'type zeroGradient;')
    f('k', '[0 2 -2 0 0 0 0]', f'{k:.4e}', f'type inletOutlet;inletValue uniform {k:.4e};value uniform {k:.4e};', f'type kqRWallFunction;value uniform {k:.4e};'); f('omega', '[0 0 -1 0 0 0 0]', f'{om:.4e}', f'type inletOutlet;inletValue uniform {om:.4e};value uniform {om:.4e};', f'type omegaWallFunction;value uniform {om:.4e};')
    f('nut', '[0 2 -1 0 0 0 0]', f'{5 * nu:.4e}', f'type calculated;value uniform {5 * nu:.4e};', 'type nutUSpaldingWallFunction;value uniform 0;')
    put(c, 'system/decomposeParDict', 'dictionary', f'numberOfSubdomains {NP};method hierarchical;coeffs{{n ({NP // 2} 1 2);order xyz;}}\n')
    mp = f'mpirun --use-hwthread-cpus --oversubscribe -np {NP}'
    for cmd, l in (('decomposePar -force', 'd.log'), (f'{mp} potentialFoam -parallel', 'pot.log'), (f'{mp} simpleFoam -parallel', 'solve.log')):
        if l == 'solve.log': threading.Thread(target=stop_when_settled, args=(c,), daemon=True).start()
        if sh(c, cmd, l) and l != 'pot.log': sys.exit(open(f'{c}/{l}').read()[-1500:])
    def last(name, tail=50):
        F = []; d = f'{c}/postProcessing/{name}'; f_ = os.path.join(d, sorted(os.listdir(d), key=float)[0])
        for kind in ('force.dat', 'moment.dat'): L = [list(map(float, re.sub('[()]', ' ', l).split())) for l in open(os.path.join(f_, kind)) if l.strip() and l[0] != '#']; F.append(L)
        q = [[sum(r[i] for r in L[-tail:]) / min(tail, len(L)) for i in range(1, 10)] for L in F]; s = [max(r[i] for r in F[0][-tail:]) - min(r[i] for r in F[0][-tail:]) for i in (1, 3)]; return q, s, len(F[0])
    q = .5 * rho * V * V; o = dict(kmh=kmh, deg=deg, h=h, rho=rho, cg_x=CG); ca, sa = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    for nm, key in [('F', 'all')] + [(f'F_{x}', x) for x in PARTS]:
        (fo, mo), sp, it = last(nm); X, Zf = 2 * fo[0], 2 * fo[2]; o[key] = dict(axial_N=X, normal_N=Zf, drag_N=X * ca + Zf * sa, lift_N=Zf * ca - X * sa, cda=(X * ca + Zf * sa) / q, cla=(Zf * ca - X * sa) / q, friction_N=2 * fo[6], my_Nm=2 * mo[1], swing_N=sp)
    o['iterations'] = it; y = re.findall(r'patch (craft\w+) y\+ : min = ([\d.e+-]+), max = ([\d.e+-]+), average = ([\d.e+-]+)', open(c + '/solve.log').read()); o['yplus'] = {a_: float(d_) for a_, _, _, d_ in y}
    A = json.load(open(RES)) if os.path.exists(RES) else {}; A[f'v{kmh:g}_a{deg:g}_h{h:g}'] = o; json.dump(A, open(RES, 'w'), indent=1); print(json.dumps(o['all']), o['yplus'], flush=True)
    for p in range(NP): shutil.rmtree(f'{c}/processor{p}', ignore_errors=True)
if __name__ == '__main__':
    if sys.argv[1] == 'mesh': mesh()
    elif sys.argv[1] == 'run': run(*[float(x) for x in sys.argv[2:6]])
    else: [print(k, {a: round(b, 5) for a, b in v['all'].items() if not isinstance(b, list)}) for k, v in json.load(open(RES)).items()]
