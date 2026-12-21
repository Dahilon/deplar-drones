#!/usr/bin/env python3
"""Motor and propeller model. ALL CALCULATED, nothing measured by us.


Where the numbers come from
  BENCH  maker thrust tables at 6S. Thrust, volts, amps, rpm at full throttle, plus the whole table for hover.
  SHAPE  how thrust and torque fade with airspeed: University of Illinois wind-tunnel data for APC 8x4, 9x4.5, 8x6, 9x6, 9x7.5 propellers.
         Ours are three-blade propellers with no tunnel data, so the speed where thrust ends is run at three values: 1.10, 1.20, 1.30 x pitch.
  MOTOR  rpm = KV x (volts - amps x R). R is solved from the maker's full-throttle row. Checked on BrotherHobby 2816 1050KV, tested on
         three propellers at 16 V: solving for both gives KV 1051, so the label KV is the right one to use.
"""
from math import pi, sqrt
G = 9.80665
BENCH_RHO = 1.184                                                     # makers test at about 25 C near sea level


def air(h, isa=0):
    """standard atmosphere: density kg/m3, speed of sound m/s."""
    T = 288.15 - .0065 * h; p = 101325 * (T / 288.15)**5.2559; T += isa; return p / (287.05 * T), sqrt(1.4 * 287.05 * T)


# tables: (amps, thrust g, rpm) as published; last row = full throttle. v = volts at full throttle. row with rpm None = maker prints "Max".
MOTORS = {
 # T-Motor 2812 KV900 with C9.5x5x3, maker's table at 6S (uav-en.tmotor.com, FPV motor 1335). 73.4 g motor.
 'T-Motor 2812 900KV + C9.5x5-3': dict(kv=900, i0=0.6, d=9.5, p=5.0, g=73.4 + 4, prop_g=10.7, v=21.3, vt=21.9,
   t=[(1.05, 208, 3684), (2.93, 467, 5323), (6.20, 800, 6880), (10.82, 1168, 8248), (16.99, 1571, 9530), (24.54, 1974, 10641), (33.22, 2347, 11549), (42.13, 2662, 12373), (53.09, 2994, 13011)]),
 'EMAX Pro 2812 930KV + 8060-3': dict(kv=930, i0=1.3, d=8.0, p=6.0, g=71.6 + 12, prop_g=13.8, v=25.2, vt=25.2,
   t=[(2.5, 310, 6180), (4.95, 590, 7940), (8.72, 920, 9710), (13.7, 1280, 11380), (19.8, 1640, 12780), (27.4, 2030, 14160), (36.5, 2450, 15440), (48.3, 2980, None)]),
 'EMAX Pro 2810 950KV + 8060-3': dict(kv=950, i0=1.2, d=8.0, p=6.0, g=63.7 + 12, prop_g=13.8, v=25.2, vt=25.2,
   t=[(2.35, 310, 6110), (4.86, 600, 7920), (8.63, 920, 9630), (13.3, 1260, 11190), (19.5, 1600, 12590), (26.6, 1950, 13880), (35.1, 2330, 15030), (47.2, 2850, None)]),
 'EMAX Pro 2812 1100KV + 8043-3': dict(kv=1100, i0=1.7, d=8.0, p=4.3, g=71.6 + 12, prop_g=13.0, v=25.2, vt=25.2,
   t=[(3.37, 440, 7330), (6.65, 750, 9380), (11.6, 1120, 11370), (18.1, 1500, 13140), (26.6, 1920, 14780), (36.7, 2360, 16290), (49.1, 2630, 17470), (67.5, 3150, None)]),
 'EMAX Pro 2810 1150KV + 8046-3': dict(kv=1150, i0=1.6, d=8.0, p=4.6, g=63.7 + 12, prop_g=13.0, v=25.2, vt=25.2,
   t=[(2.75, 320, 7560), (5.45, 580, 9720), (9.65, 930, 11750), (15, 1280, 13630), (22.1, 1670, 15410), (31, 2120, 17130), (40.8, 2520, 18520), (53.7, 3060, None)]),
 'EMAX Pro 2808 1500KV + 7040-3': dict(kv=1500, i0=1.6, d=7.0, p=4.0, g=50.7 + 12, prop_g=9.0, v=25.2, vt=25.2,
   t=[(2.7, 350, 9850), (7.7, 800, 14590), (10.8, 1030, 16420), (15.4, 1340, 18550), (22.9, 1780, 21140), (31.7, 2170, 23170), (41.4, 2520, 25100), (51.5, 2760, None)]),
 'T-Motor 2814SE 1100KV + C8.5x5-3': dict(kv=1100, i0=1.8, d=8.5, p=5.0, g=86, prop_g=14.8, v=22.8, vt=24.0,
   t=[(1.9, 270, 5159), (4.0, 520, 7010), (7.6, 860, 8790), (13.6, 1320, 10727), (21.8, 1850, 12467), (31.3, 2350, 13922), (41.6, 2830, 15124), (53.5, 3260, 16191), (66.2, 3620, 17090)]),
 'T-Motor V2812 1155KV + T7546-3': dict(kv=1155, i0=1.52, d=7.5, p=4.6, g=78, prop_g=10.5, v=24.3, vt=25.0,
   t=[(2.6, 286, 6707), (8.5, 810, 10408), (17.4, 1433, 13721), (36.1, 2348, 17231), (59.2, 3234, 20050)]),
 'T-Motor 3110 1580KV + C7.5x4.6-3': dict(kv=1580, i0=2.05, d=7.5, p=4.6, g=79.4, prop_g=10.5, v=20.09, vt=21.8,
   t=[(1.83, 257, 5728), (5.05, 562, 8260), (10.57, 942, 10573), (17.46, 1331, 12515), (27.2, 1710, 14136), (38.0, 2107, 15637), (49.89, 2448, 16797), (64.09, 2747, 17768), (78.09, 2975, 18470)]),
 # T-Motor F90 2806.5 1950KV with GemFan 51466-3 (5.1 x 4.66 inch, three blades), maker's 6S bench table as reproduced by LIGPOWER
 # (www.ligpower.com/product/f90-fpv-motor.html, read 2026-12-21; T-Motor's own page gave 404). 16 C air. Motor 46.7 g (1500KV version, 1950KV not listed), prop about 5 g (ESTIMATE)
 'T-Motor F90 1950KV + GF 51466-3': dict(kv=1950, i0=1.5, d=5.1, p=4.66, g=46.7 + 4, prop_g=5.0, v=24.26, vt=25.1,
   t=[(6.19, 511, 17140), (8.01, 605, 18627), (9.95, 694, 19888), (11.86, 792, 21186), (13.85, 889, 22321), (16.02, 968, 23239), (17.38, 1057, 24238), (23.23, 1326, 26896), (31.72, 1625, 29478), (41.93, 1858, 32422), (53.66, 2075, 34173)]),
 # same motor family, 1500KV with T-Motor T6143 (6.1 x 4.3, three blades), 6S, same page. For comparison only: too little pitch for 200 km/h
 'T-Motor F90 1500KV + T6143-3': dict(kv=1500, i0=1.2, d=6.1, p=4.3, g=46.7 + 4, prop_g=5.5, v=23.32, vt=23.9,
   t=[(1.84, 280, 9810), (2.86, 378, 11345), (4.14, 489, 12852), (5.58, 597, 14198), (7.01, 687, 15518), (8.86, 812, 16693), (10.95, 930, 17812), (15.83, 1185, 19986), (21.6, 1452, 21879), (28.24, 1708, 23664), (35.73, 1961, 25185)]),
 # 1300KV with HQ 7040-3, 6S, same page. The larger hover propeller
 'T-Motor F90 1300KV + HQ 7040-3': dict(kv=1300, i0=0.95, d=7.0, p=4.0, g=46.6 + 4, prop_g=9.0, v=23.48, vt=24.1,
   t=[(2.14, 353, 8192), (3.31, 479, 9342), (4.55, 596, 10488), (6.71, 758, 11716), (8.83, 948, 12801), (11.29, 1132, 13891), (14.27, 1290, 14807), (20.64, 1586, 16402), (27.73, 1865, 17739), (36.73, 2210, 18865), (45.11, 2361, 19617)]),
 'Hobbywing 3115 900KV + HQ 9x5-3': dict(kv=900, i0=2.0, d=9.0, p=5.0, g=125, prop_g=17.4, v=24.0, vt=24.0,
   t=[(5.4, 784, 7106), (11.1, 1263, 9016), (18.1, 1736, 10509), (27.0, 2300, 11932), (39.0, 3062, 13400), (54.3, 3910, 14738), (64.0, 4279, 15438)]),
}
# airspeed ratio / ratio where thrust ends -> share of standing-still thrust, torque. From the tunnel data.
X = [0, .1, .2, .3, .4, .5, .6, .7, .8, .9, 1.0]
LOWP = ([1, 1, .987, .906, .783, .634, .497, .386, .265, .134, 0], [1, 1, 1, 1, .96, .865, .752, .652, .53, .39, .235])      # pitch/diameter 0.5
HIGHP = ([1, 1, .985, .93, .86, .768, .627, .44, .285, .146, 0], [1, 1.0, .99, .99, .99, .973, .882, .708, .548, .398, .23])   # pitch/diameter 0.7


def interp(x, ys):
    if x <= 0: return ys[0]
    if x >= 1: return ys[-1] + (x - 1) * (ys[-1] - ys[-2]) * 10
    i = int(x * 10); f = x * 10 - i; return ys[i] * (1 - f) + ys[i + 1] * f


class Drive:
    def __init__(s, name, end=1.20):
        m = s.m = MOTORS[name]; s.name = name; s.D = m['d'] * .0254; s.kv = m['kv']; s.kt = 60 / (2 * pi * s.kv); s.i0 = m['i0']; t = m['t']; amps, thr, rpm = t[-1]
        if rpm is None: rpm = t[-2][2] * sqrt(thr / t[-2][1])                 # thrust goes with rpm squared
        s.full_rpm = rpm; s.full = (amps, thr, m['v']); s.r = (m['v'] - rpm / s.kv) / amps; n = rpm / 60
        s.ct0 = thr / 1000 * G / (BENCH_RHO * n * n * s.D**4); s.cq0 = (amps - s.i0) * s.kt / (BENCH_RHO * n * n * s.D**5)
        s.pd = m['p'] / m['d']; s.j0 = end * s.pd; w = min(1, max(0, (s.pd - .5) / .2)); s.fT = [a * (1 - w) + b * w for a, b in zip(LOWP[0], HIGHP[0])]; s.fQ = [a * (1 - w) + b * w for a, b in zip(LOWP[1], HIGHP[1])]

    def loads(s, n, v, rho, a):
        J = v / (n * s.D); x = J / s.j0; tip = sqrt((pi * n * s.D)**2 + v * v) / a; loss = max(0, tip - .72)     # blade tips near the speed of sound lose thrust and need more torque
        q = rho * n * n * s.D**4; return q * s.ct0 * interp(x, s.fT) * (1 - 1.0 * loss), q * s.D * s.cq0 * max(.05, interp(x, s.fQ)) * (1 + 2.0 * loss), tip

    def at_volts(s, volts, v, rho, a):
        lo, hi = 5, 700
        for _ in range(45):
            n = (lo + hi) / 2; I = (volts - n * 60 / s.kv) / s.r - s.i0
            if I * s.kt > s.loads(n, v, rho, a)[1]: lo = n
            else: hi = n
        T, Q, tip = s.loads(n, v, rho, a); return dict(T=T, I=(volts - n * 60 / s.kv) / s.r, rpm=n * 60, tip=tip, volts=volts)

    def for_thrust(s, T, v, rho, a, pack=23.):
        """electric watts per motor for a wanted thrust. Standing still: straight from the maker's table. Moving: from the model, matched to the table."""
        lo, hi = 1, 30
        for _ in range(40):
            mid = (lo + hi) / 2
            if s.at_volts(mid, v, rho, a)['T'] < T: lo = mid
            else: hi = mid
        o = s.at_volts(mid, v, rho, a); o['W'] = o['volts'] * o['I'] / .95; return o                    # 5 % lost in the speed controller at part throttle

    def hover_w(s, T, rho):
        """watts per motor from the table, thrust scaled to bench air density. Same rpm, thinner air: thrust and power both fall with density."""
        g = T / G * 1000 * BENCH_RHO / rho; t = [(th, a * s.m['vt']) for a, th, _ in s.m['t']]
        if g >= t[-1][0]: return None
        for (g0, w0), (g1, w1) in zip([(0, 0)] + t, t):
            if g <= g1: return (w0 + (w1 - w0) * (g - g0) / (g1 - g0)) * rho / BENCH_RHO


PICK = 'T-Motor 2812 900KV + C9.5x5-3'
