#!/usr/bin/env python3
"""Flight physics of the tail-sitter for the ArduPilot simulator (its JSON interface, UDP 9002). Runs inside the Linux machine.

    python3 physics.py [--plane plane.json] [--alt 2500] [--log truth.csv] [--wind wind.json]
wind.json may be rewritten during a flight: {"n": 5, "e": 0, "gust": 2}  = steady wind blowing toward north/east in m/s, gust strength in m/s.
SIMULATION ONLY. Everything here is modelled, nothing is measured. Features: air density follows height, each battery has its own
voltage curve and sag, motor-out, and ground that stays put at any field height.
"""
import argparse, json, math, os, random, socket, struct, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from model import Aircraft as _T1, G
from fin_model import Aircraft as _Fins
from guardian_model import Aircraft as _GD
Aircraft = lambda p: _GD(p) if p.get('guardian') else _Fins(p) if p.get('fins') else _T1(p)          # Guardian: fins between the wings, pusher propellers
DT = 1 / 800


class World:
    def __init__(s, plane, windfile=None, log=None, seed=1, alt=0, pose=0):
        s.pose = pose; s.cam = 0.0; s.sky = 0.0; s.ps = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.a = Aircraft(json.load(open(plane))); s.field = alt; s.a.alt(alt); s.bat = s.a.p['batt']; s.windfile = windfile; s.seed = seed; s.logf = open(log, 'w') if log else None
        if s.logf: s.logf.write('t,n,e,d,vn,ve,vd,tilt,roll,u,alpha,airspeed,thrust,watts,mah,volts,m1,m2,m3,m4,on_ground,wn,we,wd,p,q,r,cam\n')
        s.reset()

    def reset(s):
        a = s.a; s.rnd = random.Random(s.seed); s.t = 0.0; s.pos = [0.0, 0.0, -a.cg]; s.vel = [0.0, 0.0, 0.0]; h = math.sqrt(.5); s.q = [h, 0.0, h, 0.0]; s.w = [0.0, 0.0, 0.0]
        s.n = [0.0] * 4; s.mah = 0.0; s.gust = [0.0] * 3; s.wind = dict(n=0, e=0, gust=0); s.k = 0; s.mtime = 0; s.ground = True; s.lastT = [0.0] * 4; s.maxs = 0; s.crashed = False; s.air_time = 0; s.volts = s.bat['full']; s.mah = s.a.p.get('start_used', 0) * s.a.p['batt_mah']; s.sf = [G, 0, 0]

    def R(s):
        w, x, y, z = s.q
        return ((1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)), (2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)), (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)))

    def held(s):
        """bench test: a person holds the aircraft, propellers off. bench = {h: height of the feet, lean: degrees, rate: m/s}"""
        b = s.wind['bench']; dt = DT; h0 = -s.pos[2] - s.a.cg; want = max(-1, min(1, (b['h'] - h0) * 3)) * b.get('rate', .5); v = -s.vel[2]; v2 = v + max(-2 * dt, min(2 * dt, want - v)); s.vel = [0.0, 0.0, -v2]; s.pos[2] -= v2 * dt
        th = math.radians(90 - b.get('lean', 0)); R0 = 2 * math.asin(max(-1, min(1, s.q[2]))); d = max(-.5 * dt, min(.5 * dt, th - R0)); R0 += d; s.q = [math.cos(R0 / 2), 0.0, math.sin(R0 / 2), 0.0]; s.w = [0.0, d / dt, 0.0]
        up = G + (v2 - v) / dt; s.sf = (up * math.sin(R0), 0.0, -up * math.cos(R0)); s.u = v2; s.t += dt; s.k += 1; s.amps = 1; s.ground = True
        if s.logf and s.k % 16 == 0: s.logf.write(','.join(['%.3f' % x for x in (s.t, *s.pos, *s.vel, math.degrees(R0))] + ['0'] * 20) + '\n')

    def step(s, pwm):
        if s.wind.get('bench'):
            s.wfile(); return s.held() if s.wind.get('bench') else None
        a, dt, R = s.a, DT, s.R(); v, w = s.vel, s.w
        s.wfile()
        # gusts: wind that wanders with about a 1.5 s memory, plus a fast ripple; less of it close to the ground is NOT assumed
        g = s.wind['gust']; c = dt / 1.5; sc = g * math.sqrt(2 * c)
        for i in range(3): s.gust[i] += -s.gust[i] * c + sc * (.5 if i == 2 else 1) * s.rnd.gauss(0, 1)
        h = max(-s.pos[2] - a.cg, 0); shear = min(1, .45 + .55 * (h / 10) ** .3) if h > 0 else .45
        W = (s.wind['n'] * shear + s.gust[0], s.wind['e'] * shear + s.gust[1], s.gust[2] * min(1, h / 5))
        vr = (v[0] - W[0], v[1] - W[1], v[2] - W[2]); u, vy, vz = (sum(R[j][i] * vr[j] for j in range(3)) for i in range(3))
        # battery and motors
        Ah = a.p['batt_mah']; b = s.bat; soc = max(0, 1 - s.mah / Ah); voc = b['mid'] + (b['full'] - b['mid']) * (soc - .5) / .5 if soc > .5 else b['low'] + (b['mid'] - b['low']) * (soc - .15) / .35 if soc > .15 else b['low'] * (.82 + .18 * soc / .15)
        if s.k % 80 == 0: a.alt(s.field + max(0, h))
        amps = s.a.p['avionics_w'] / s.volts; P = a.prop; T = []; dead = s.wind.get('dead', [])
        n2 = []
        for i in range(4):
            duty = min(1, max(0, (pwm[i] - 1000) / 1000)) if 900 < pwm[i] < 2100 and i + 1 not in dead else 0; vm = duty * s.volts; I = (vm - s.n[i] * 60 / P.kv) / P.r if duty > .01 else 0; I = max(-25, min(110, I)); amps += duty * I * (P.loss(vm) if I > 0 else 1)
            Tq = P.loads(s.n[i], u)[1]; n = max(0, s.n[i] + dt * ((I - math.copysign(P.i0, s.n[i])) * P.kt - Tq) / a.p['rotor_j'] / (2 * math.pi)); n2.append(n)
        s.n = n2; s.volts += (voc - b['r'] * amps - s.volts) * .05; s.mah += amps * dt / 3.6; s.amps = amps
        Xt, Yt, Zt, Lt, Mt, Nt, T = a.thrust(s.n, u); X, Y, Z, L, M, N = a.air(u, vy, vz, w[0], w[1], w[2], T); X += Xt; Y += Yt; Z += Zt; L += Lt; M += Mt; N += Nt
        # rotor gyroscopic torque
        hs = sum(-sg * n for (_, _, sg), n in zip(a.mot, s.n)) * 2 * math.pi * a.p['rotor_j']; M -= w[2] * hs; N += w[1] * hs
        # feet, body ends and propeller tips against the ground
        touch = False; pts = a.feet if h < 1 else ()
        low = -s.pos[2] < .5
        for (x, y, z) in (list(pts) + ([(a.p['nose_z'] - a.cg, 0, 0)] if low else [])):
            d = s.pos[2] + R[2][0] * x + R[2][1] * y + R[2][2] * z
            if d > 0:
                cb = (w[1] * z - w[2] * y, w[2] * x - w[0] * z, w[0] * y - w[1] * x); pv = [v[i] + sum(R[i][j] * cb[j] for j in range(3)) for i in range(3)]
                if not touch and not s.ground and x < 0: s.hit(pv[2])
                touch = True; Fn = max(0, 1500 * d + 28 * pv[2]); vt = math.hypot(pv[0], pv[1]); ft = min(.6 * Fn, 60 * vt) / vt if vt > 1e-6 else 0; F = (-ft * pv[0], -ft * pv[1], -Fn)
                fb = [sum(R[j][i] * F[j] for j in range(3)) for i in range(3)]; X += fb[0]; Y += fb[1]; Z += fb[2]; L += y * fb[2] - z * fb[1]; M += z * fb[0] - x * fb[2]; N += x * fb[1] - y * fb[0]
        if touch: s.ground = True; s.air_time = 0
        else:
            s.air_time += dt
            if s.air_time > 1: s.ground = False
        m = a.m; sf = (X / m, Y / m, Z / m); acc = [sum(R[i][j] * sf[j] for j in range(3)) for i in range(3)]; acc[2] += G
        Ix, Iy, Iz = a.I; wd = ((L - (Iz - Iy) * w[1] * w[2]) / Ix, (M - (Ix - Iz) * w[2] * w[0]) / Iy, (N - (Iy - Ix) * w[0] * w[1]) / Iz)
        s.w = [w[i] + wd[i] * dt for i in range(3)]; s.vel = [v[i] + acc[i] * dt for i in range(3)]; s.pos = [s.pos[i] + s.vel[i] * dt for i in range(3)]
        q0, q1, q2, q3 = s.q; p, q, r = (x * dt / 2 for x in s.w); s.q = [q0 - q1 * p - q2 * q - q3 * r, q1 + q0 * p + q2 * r - q3 * q, q2 + q0 * q + q3 * p - q1 * r, q3 + q0 * r + q1 * q - q2 * p]; nn = math.sqrt(sum(x * x for x in s.q)); s.q = [x / nn for x in s.q]
        s.sf, s.u, s.T, s.W = sf, u, T, W; s.alpha = math.degrees(math.atan2(math.hypot(vy, vz), u)); s.t += dt; s.k += 1; tilt = math.degrees(math.asin(max(-1, min(1, -R[2][0]))))
        if low and tilt < 25 and not s.crashed: s.crashed = True; print(f'CRASH t={s.t:.2f} fell over or hit the ground at {tilt:.0f} deg nose-up, {v[2]:.1f} m/s down', flush=True)
        if s.pose and s.k % 20 == 0:                                                                          # true position and attitude for the pretend camera, 40 times a second
            want = -25 + ((pwm[4] if len(pwm) > 4 and pwm[4] > 900 else 1179) - 1000) * .14; s.cam += max(-7.5, min(7.5, want - s.cam))          # tilt servo: 300 degrees a second
            up = ((pwm[5] if len(pwm) > 5 and pwm[5] > 900 else 1000) - 1000) * .08; s.sky += max(-7.5, min(7.5, up - s.sky))                           # sky camera: 0 = along the nose, 80 = toward the back
            s.ps.sendto(json.dumps(dict(t=s.t, pos=s.pos, q=s.q, cam=s.cam, sky=s.sky, vel=s.vel)).encode(), ('127.0.0.1', s.pose))
        if s.logf and s.k % 16 == 0:
            roll = math.degrees(math.atan2(R[2][1], R[2][2])); s.logf.write(','.join(f'{x:.3f}' for x in (s.t, *s.pos, *s.vel, tilt, roll, u, s.alpha, math.sqrt(u * u + vy * vy + vz * vz), sum(T), amps * s.volts, s.mah, s.volts, *[(x - 1000) / 10 for x in pwm[:4]], float(s.ground), *W, *s.w, pwm[4] if len(pwm) > 4 else 0)) + '\n')
            if s.k % 800 == 0: s.logf.flush()

    def wfile(s):
        if s.k % 200 == 0 and s.windfile and os.path.exists(s.windfile):
            m = os.path.getmtime(s.windfile)
            if m != s.mtime:
                try: s.wind = dict(dict(n=0, e=0, gust=0), **json.load(open(s.windfile))); s.mtime = m
                except ValueError: pass

    def hit(s, vz): print(f'TOUCHDOWN t={s.t:.2f} at {vz:.2f} m/s down, sideways {math.hypot(s.vel[0], s.vel[1]):.2f} m/s, {math.hypot(s.pos[0], s.pos[1]):.2f} m from the takeoff point', flush=True)

    def packet(s):
        R = s.R(); h = -(s.pos[2] + R[2][0] * (.15 - s.a.cg)); down = max(.05, -R[2][0] * 1.0); rng = h / down if down > .5 else 100                        # lidar 150 mm above the feet, looking out of the tail
        blind = s.wind.get('near', 'low'); rng = 100 if rng > 8 or (rng < .2 and blind == 'far') else max(rng, .02); rng = s.wind['lidar'] if s.wind.get('lidar') and h < s.wind.get('lidar_below', 99) + s.a.cg else rng                       # fault test: a lidar stuck at one reading
        # ArduPlane 4.7.3 SIM_JSON copies rng_1 into rangefinder 1 only when 'attitude' was received too (its loop counts from the
        # wrong table slot), so send the Euler angles as well. The quaternion still wins for the attitude itself.
        w_, x_, y_, z_ = s.q; att = [math.atan2(2 * (w_ * x_ + y_ * z_), 1 - 2 * (x_ * x_ + y_ * y_)), math.asin(max(-1, min(1, 2 * (w_ * y_ - z_ * x_)))), math.atan2(2 * (w_ * z_ + x_ * y_), 1 - 2 * (y_ * y_ + z_ * z_))]
        return ('\n' + json.dumps(dict(timestamp=s.t, imu=dict(gyro=s.w, accel_body=list(s.sf)), position=[s.pos[0], s.pos[1], s.pos[2] + s.a.cg], attitude=att, quaternion=s.q, velocity=s.vel, airspeed=max(0, s.u), rng_1=rng, battery=dict(voltage=s.volts, current=max(0, s.amps)))) + '\n').encode()


def main():
    ap = argparse.ArgumentParser(); here = os.path.dirname(os.path.abspath(__file__)); ap.add_argument('--plane', default=os.path.join(here, 'guardian_plane_liion.json')); ap.add_argument('--log'); ap.add_argument('--wind'); ap.add_argument('--port', type=int, default=9002); ap.add_argument('--seed', type=int, default=1); ap.add_argument('--alt', type=float, default=0, help='field height above sea level, m'); ap.add_argument('--pose', type=int, default=0, help='send true pose to this UDP port'); o = ap.parse_args()
    W = World(o.plane, o.wind, o.log, o.seed, o.alt, o.pose); S = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); S.bind(('127.0.0.1', o.port)); last = -1; t0 = time.time(); print('physics ready', W.a.m, 'kg', flush=True)
    while True:
        b, who = S.recvfrom(256)
        if len(b) not in (40, 72): continue
        magic, rate, fc = struct.unpack('<HHI', b[:8]); pwm = struct.unpack(f'<{(len(b) - 8) // 2}H', b[8:])
        if fc < last: print('autopilot restarted: aircraft back on the pad', flush=True); W.reset()
        if fc == last: S.sendto(W.out, who); continue
        last = fc; W.step(pwm); W.out = W.packet(); S.sendto(W.out, who)


if __name__ == '__main__': main()
