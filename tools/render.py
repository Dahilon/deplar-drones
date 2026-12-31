"""Studio pictures of all three designs, made in Blender (Cycles) straight from the CAD. They are pictures of computer models, not photos.

    python3 tools/step_to_mesh.py guardian                     # tail-sitter-t1 and guardian: meshes from the STEP file
    python3 highland-vtol/build.py -x -q                       # highland-vtol: meshes from its own build script
    blender -b -P tools/render.py -- guardian hero nose        # -> guardian/renders/hero.jpg, nose.jpg
    options: --samples 128 --width 2000
"""
import bpy, bmesh, json, math, os, sys
from mathutils import Matrix, Vector
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); A = sys.argv[sys.argv.index('--') + 1:]
opt = lambda k, d: int(A[A.index(k) + 1]) if k in A else d
SAMPLES, WIDTH = opt('--samples', 128), opt('--width', 2000); words = [a for i, a in enumerate(A) if not a.startswith('--') and (i == 0 or not A[i - 1].startswith('--'))]
DESIGN, SHOTS = words[0], words[1:] or ['hero']
bpy.ops.wm.read_factory_settings(use_empty=True); S = bpy.context.scene


def mat(name, color, rough=.5, metal=0., coat=0., trans=0., alpha=1., emit=0., bump=0.):
    m = bpy.data.materials.new(name); m.use_nodes = True; nt = m.node_tree; b = nt.nodes['Principled BSDF']
    for k, v in (('Base Color', (*color, 1)), ('Roughness', rough), ('Metallic', metal), ('Coat Weight', coat), ('Coat Roughness', .12), ('Transmission Weight', trans), ('Alpha', alpha)): b.inputs[k].default_value = v
    if emit: b.inputs['Emission Color'].default_value = (*color, 1); b.inputs['Emission Strength'].default_value = emit
    if bump:
        tc = nt.nodes.new('ShaderNodeTexCoord'); n = nt.nodes.new('ShaderNodeTexNoise'); n.inputs['Scale'].default_value = 1800; bp = nt.nodes.new('ShaderNodeBump'); bp.inputs['Strength'].default_value = bump; bp.inputs['Distance'].default_value = .0002
        nt.links.new(tc.outputs['Object'], n.inputs['Vector']); nt.links.new(n.outputs['Fac'], bp.inputs['Height']); nt.links.new(bp.outputs['Normal'], b.inputs['Normal'])
    return m


M = dict(black=mat('black skin', (.014, .014, .015), .38, coat=.25, bump=.1), grey=mat('light grey print', (.27, .28, .29), .5, bump=.12), paint=mat('light paint', (.56, .58, .59), .34, coat=.3),
         rubber=mat('rubber', (.03, .03, .032), .8), metal=mat('dark metal', (.05, .05, .055), .28, 1), copper=mat('copper', (.85, .33, .14), .35, 1), alu=mat('aluminium', (.72, .73, .75), .32, 1),
         steel=mat('steel', (.55, .55, .57), .22, 1), prop=mat('propeller', (.02, .02, .022), .24, coat=.5), carbon=mat('carbon', (.018, .018, .02), .3, coat=.6), glass=mat('glass', (.02, .03, .06), .03, coat=1, trans=.8),
         cell=mat('battery', (.85, .24, .04), .45, coat=.2), pcb=mat('circuit board', (.01, .16, .06), .45), dark=mat('dark plastic', (.03, .03, .034), .5), white=mat('white plastic', (.8, .8, .8), .5), wire=mat('wiring', (.45, .07, .05), .6),
         accent=mat('orange', (1, .14, .01), .4, coat=.3), ply=mat('plywood', (.55, .36, .19), .65), foam=mat('foam', (.80, .80, .78), .8), ghost=mat('ghost', (.6, .65, .7), .25, alpha=.10),
         red=mat('red light', (1, .05, .03), .3, emit=6), green=mat('green light', (.05, 1, .15), .3, emit=6))
CFG = {
    'tail-sitter-t1': dict(src='step', skin='grey', mats=dict(Spar_FB='carbon', Spar_LR='carbon', Motor='metal', Prop='prop', RingBay='dark', Ring1='dark', Ring2='dark', Ring3='dark', Rod='carbon', BatteryModule1='cell', BatteryModule2='cell', BatterySled1='white', BatterySled2='white',
                           BottomDoor='dark', PayloadRails='white', PayloadCartridge='accent', ESC='dark', FlightController='pcb', RadioVideoTelemetry='pcb', GPS='white', Camera='dark', WiringAllowance='wire', NoseCap='black'),
                           shell=('Skirt', 'CylinderHalfA', 'CylinderHalfB', 'BatteryHatch', 'Nose', 'NoseCap'), hidden=('WiringAllowance',)),
    'guardian': dict(src='step', skin='black', mats=dict(FinFoot='rubber', MotorMount='alu', Prop='prop', Spar='carbon', Bulkheads='carbon', BatteryLiIon='cell', BatteryStraps='dark', ESC='dark', FlightController='pcb', Receiver='dark', RemoteID='white', AirspeedSensor='pcb', GPS='white',
                     VideoLink='dark', Lidar='dark', Camera='dark', CameraGlass='glass', CameraBracket='alu', PitotTube='steel', Antennas='rubber', WiringAllowance='wire', HatchScrews='steel', LidarWindow='glass', ArmPlug='accent', NamePlate='alu', Motor='metal', MotorTrim='accent', PropNut='steel'),
                     shell=('Fuselage', 'NoseCone', 'HatchCover', 'AirScoop'), hidden=()),
    'highland-vtol': dict(src='build', shell=(), hidden=(), mats=dict(eps='paint', glass='paint', ply='ply', alu='alu', alu_strip='alu', asa='dark', rubber='rubber', motor='metal', carbon='carbon', nylon='prop', servo='dark', esc='dark', elec='pcb', cells='cell', steel='steel'))}[DESIGN]

if CFG['src'] == 'step': D = os.path.join(ROOT, 'build', DESIGN); LIST = json.load(open(os.path.join(D, 'scene.json')))
else: D = os.path.join(ROOT, DESIGN, 'cad', 'stl'); LIST = [dict(part=p['name'], name=p['name'], file=p['name'] + '.stl', mat=p['mat'], grp=p['grp']) for p in json.load(open(os.path.join(ROOT, DESIGN, 'cad', 'model.json')))['parts']]
CRAFT = bpy.data.objects.new('craft', None); S.collection.objects.link(CRAFT); OB = {}
for p in LIST:
    bpy.ops.wm.stl_import(filepath=os.path.join(D, p['file']), global_scale=.001); o = bpy.context.selected_objects[0]; bpy.context.view_layer.objects.active = o
    bpy.ops.object.mode_set(mode='EDIT'); bpy.ops.mesh.select_all(action='SELECT'); bpy.ops.mesh.remove_doubles(threshold=2e-6); bpy.ops.object.mode_set(mode='OBJECT'); bpy.ops.object.shade_auto_smooth(angle=math.radians(30))
    key = CFG['mats'].get(p.get('mat') or p['part'], CFG.get('skin', 'paint')); c = sum((Vector(q) for q in o.bound_box), Vector()) / 8
    if p['part'] == 'NavLight': key = 'green' if c.y < 0 else 'red'
    o.data.materials.clear(); o.data.materials.append(M[key]); o.parent = CRAFT; o['part'] = p['part']; o['key'] = key; o['grp'] = p.get('grp', ''); o.select_set(False); OB[p['name']] = o
pick = lambda *k: [o for n, o in OB.items() if n.startswith(k)]
def setm(obs, k):
    for o in obs: o.data.materials.clear(); o.data.materials.append(M[k])


# ------------------------------------------------------------------------------------------------ studio
W = bpy.data.worlds.new('w'); S.world = W; W.use_nodes = True; W.node_tree.nodes['Background'].inputs[0].default_value = (.55, .6, .7, 1); W.node_tree.nodes['Background'].inputs[1].default_value = .035
STAGE = []
def clear():
    for o in STAGE: bpy.data.objects.remove(o, do_unlink=True)
    STAGE.clear()
def area(loc, size, power, look, color=(1, 1, 1), size_y=None):
    l = bpy.data.lights.new('l', 'AREA'); l.energy = power; l.color = color; l.size = size
    if size_y: l.shape = 'RECTANGLE'; l.size_y = size_y
    o = bpy.data.objects.new('l', l); S.collection.objects.link(o); o.location = loc; o.rotation_euler = (Vector(look) - Vector(loc)).to_track_quat('-Z', 'Y').to_euler(); o.visible_camera = False; STAGE.append(o)
def stage(cam, look, k, floor, power=1.0, sweep=True):
    """dark seamless studio seen from cam; k = size of the aircraft compared with a 1 m one; floor = height of the ground."""
    L = Vector(look); d = (L - Vector(cam)); d.z = 0; d.normalize(); side = Vector((-d.y, d.x, 0)); at = lambda f, s, z: L + d * f * k + side * s * k + Vector((0, 0, z * k)); q = power * k * k
    if sweep:
        bm = bmesh.new(); n = 24; prof = [(-9, 0), (3, 0)] + [(3 + 2.5 * math.sin(math.pi / 2 * i / n), 2.5 - 2.5 * math.cos(math.pi / 2 * i / n)) for i in range(1, n + 1)] + [(5.5, 12)]
        base = Vector((L.x, L.y, floor)); rows = [[bm.verts.new(base + d * x * k + side * y * k + Vector((0, 0, z * k))) for x, z in prof] for y in (-16, 16)]
        for i in range(len(prof) - 1): bm.faces.new((rows[0][i], rows[0][i + 1], rows[1][i + 1], rows[1][i]))
        me = bpy.data.meshes.new('sweep'); bm.to_mesh(me); [setattr(p, 'use_smooth', True) for p in me.polygons]; me.materials.append(mat('backdrop', (.011, .012, .014), .45)); o = bpy.data.objects.new('sweep', me); S.collection.objects.link(o); STAGE.append(o)
    area(at(-1.9, 1.9, 2.0), 1.8 * k, 85 * q, look, (1, .97, .93)); area(at(1.9, -1.9, 1.6), 1.3 * k, 150 * q, look, (.82, .9, 1)); area(at(1.8, 2.0, 1.3), 1.2 * k, 120 * q, look, (.9, .95, 1))
    area(at(-2.6, -1.8, .3), 2.6 * k, 16 * q, look); area(at(0, 0, 2.8), 1.8 * k, 34 * q, look); area(at(-.9, -2.0, .6), .2 * k, 45 * q, look, size_y=2.2 * k)
CAM = bpy.data.objects.new('cam', bpy.data.cameras.new('cam')); S.collection.objects.link(CAM); S.camera = CAM; CAM.data.sensor_width = 36
def aim(cam, look, lens, fstop=None):
    CAM.location = cam; CAM.rotation_euler = (Vector(look) - Vector(cam)).to_track_quat('-Z', 'Y').to_euler(); CAM.data.lens = lens; CAM.data.clip_start = .01
    CAM.data.dof.use_dof = bool(fstop); CAM.data.dof.aperture_fstop = fstop or 8; CAM.data.dof.focus_distance = (Vector(look) - Vector(cam)).length
S.render.engine = 'CYCLES'; S.cycles.samples = SAMPLES; S.cycles.use_denoising = True; S.cycles.transparent_max_bounces = 24
try:
    pr = bpy.context.preferences.addons['cycles'].preferences; pr.compute_device_type = 'METAL' if sys.platform == 'darwin' else 'CUDA'; pr.get_devices(); [setattr(d, 'use', True) for d in pr.devices]; S.cycles.device = 'GPU'
except Exception as e: print('no GPU, using the processor:', e)
S.view_settings.view_transform = 'AgX'
try: S.view_settings.look = 'AgX - Medium High Contrast'
except TypeError: pass
S.render.image_settings.file_format = 'JPEG'; S.render.image_settings.quality = 90


def shoot(name, cam, look=(0, 0, .25), lens=70, k=1., floor=0., turn=0., ratio=9 / 16, fstop=None, hide=(), ghost=(), power=1., tilt=None, blur=False):
    CRAFT.rotation_euler = (0, 0, math.radians(turn)); CRAFT.location = (0, 0, 0)
    if tilt: CRAFT.matrix_world = tilt
    off = pick(*(tuple(hide) + tuple(CFG['hidden']))) if hide or CFG['hidden'] else []
    for o in off: o.hide_render = True
    gh = pick(*ghost) if ghost else []; setm(gh, 'ghost'); stage(cam, look, k, floor, power); aim(cam, look, lens, fstop)
    S.render.resolution_x = WIDTH; S.render.resolution_y = int(WIDTH * ratio) // 2 * 2; out = os.path.join(ROOT, DESIGN, 'renders'); os.makedirs(out, exist_ok=True)
    S.render.filepath = os.path.join(out, name + '.jpg'); bpy.ops.render.render(write_still=True); print('WROTE', S.render.filepath)
    for o in off: o.hide_render = False
    for o in gh: setm([o], o['key'])
    clear()


LYING = lambda bank, nose, z: Matrix.Translation((0, 0, z)) @ Matrix.Rotation(math.radians(bank), 4, 'X') @ Matrix.Rotation(math.radians(-90 + nose), 4, 'Y') @ Matrix.Translation((0, 0, -.25))     # nose toward -X, nose-up by `nose` degrees
def tail_sitter(shot, h):
    c = h / 2
    if shot == 'hero': shoot(shot, (-1.45, -2.05, .52), (0, 0, c - .015), 80, turn=HERO, fstop=9)
    if shot == 'top': shoot(shot, (-.45, -.8, 1.75), (0, 0, .2), 58, turn=HERO, ratio=3 / 4)
    if shot == 'flight': shoot(shot, (-1.35, -1.55, .72), (.03, 0, .775), 56, floor=-1.2, tilt=LYING(-16, 8, .8))
    if shot == 'inside': shoot(shot, (-1.1, -1.5, .5), (0, 0, c - .01), 74, turn=INSIDE, ghost=CFG['shell'], ratio=3 / 4)
if DESIGN == 'tail-sitter-t1':
    HERO, INSIDE = 20, 20
    for s in SHOTS:
        tail_sitter(s, .5)
        if s == 'nose': shoot(s, (-.55, -.62, .62), (0, 0, .40), 78, turn=20, fstop=5.6)
        if s == 'below': shoot(s, (-.9, -1.1, -.55), (0, 0, .2), 62, floor=-3, turn=20, ratio=3 / 4)
if DESIGN == 'guardian':
    HERO, INSIDE = -108, 200
    for s in SHOTS:
        tail_sitter(s, .5)
        if s == 'nose': shoot(s, (-.36, -.43, .58), (0, 0, .44), 90, turn=-145, fstop=5.6)
        if s == 'motor': shoot(s, (-.30, -.80, .10), (.07, -.12, .17), 80, turn=-90, fstop=5.6)
        if s == 'feet': shoot(s, (-.62, -.80, .10), (0, 0, .10), 62, turn=-35, fstop=5.6)
if DESIGN == 'highland-vtol':
    Z0 = min((o.matrix_world @ Vector(q)).z for o in OB.values() for q in o.bound_box); EXT = pick('Rib_', 'Tailplane_rib', 'Fin_root', 'Wing_bolt_pad', 'Boom_plate', 'Firewall'); FOAM = [o for o in OB.values() if any(q in o.name for q in ('foam', 'Aileron', 'Elevator', 'Wing_tip'))]
    kw = dict(k=1.9, floor=Z0, power=.8); setm(EXT, 'paint')
    for s in SHOTS:
        if s == 'hero': shoot(s, (-3.6, -3.1, 1.35), (.20, 0, -.03), 60, **kw)
        if s == 'rear': shoot(s, (3.9, -2.9, 1.5), (.22, 0, -.03), 60, **kw)
        if s == 'top': shoot(s, (-.6, -.2, 5.2), (.24, 0, 0), 58, ratio=3 / 4, **kw)
        if s == 'camera': shoot(s, (-1.45, -.85, -.12), (-.30, 0, -.10), 62, fstop=6.3, **kw)
        if s in ('inside', 'skeleton', 'exploded'): setm(EXT, 'ply'); setm(FOAM, 'foam')
        if s == 'inside': shoot(s, (-1.75, -1.5, .95), (-.05, 0, -.06), 62, ghost=('Body_shell', 'Hatch'), **kw)
        if s == 'skeleton': shoot(s, (-3.4, -2.9, 2.0), (.20, 0, -.05), 60, ghost=('Body_shell', 'Hatch'), hide=('Wing_centre_foam', 'Wing_outer_foam'), **kw)
        if s == 'exploded':
            old = {n: o.location.copy() for n, o in OB.items()}
            def mv(o, *d): o.location = o.location + Vector(d)
            for n, o in OB.items():
                side = -1 if n.endswith('_L') else 1; g = o['grp']; has = lambda *q: any(x in n for x in q)
                if g == 'boom' or has('Lift', 'ESC_lift'): mv(o, 0, 0, -.22)
                if has('Lift_motor'): mv(o, 0, 0, .10)
                if has('Lift_prop'): mv(o, 0, 0, .16)
                if g == 'tail' or has('Servo_elev', 'GPS'): mv(o, .30, 0, 0)
                if has('Fin_'): mv(o, 0, 0, .15)
                if g in ('body', 'gear', 'payload') or has('Autopilot', 'Power_module', 'Radio_video_link', 'ESC_cruise', 'Airspeed_sensor', 'Rangefinder', 'Pitot_tube', 'Battery', 'Cruise', 'nut'): mv(o, -.12, 0, -.50)
                if has('shell_lower'): mv(o, 0, 0, -.20)
                if g in ('gear', 'payload'): mv(o, 0, 0, -.30)
                if has('Hatch'): mv(o, 0, 0, .22)
                if has('shell_upper'): mv(o, 0, 0, .12)
                if has('Cruise', 'nut'): mv(o, .12, 0, 0)
                if has('Wing_outer', 'Rib_O', 'Aileron', 'Wing_tip', 'Servo_aileron', 'Wing_pin'): mv(o, 0, side * .32, 0)
                if has('Aileron', 'Elevator'): mv(o, .08, 0, 0)
            shoot(s, (-4.6, -4.3, 2.6), (.25, 0, -.35), 58, k=2.4, floor=-1.9, power=.8)
            for n, o in OB.items(): o.location = old[n]
