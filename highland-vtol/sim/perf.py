#!/usr/bin/env python3
"""Hover, cruise, flight time, wind, strength of Highland VTOL v1 in thin highland air. MODELLED. -> sim/perf.json
Lift motor model: motor MN501-S KV360 (45 mOhm, 1.4 A idle, 40 A for 180 s); propeller P20x6 from the maker's KV300 test row 100 % (4284 g, 0.85 Nm, 5603 rpm, sea level)."""
import sys, os, json, numpy as np
H = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, H); from design import *
M_ = json.load(open(H+'/cad/model.json')); A = json.load(open(H+'/sim/aero.json')); S = A['S_m2']; m = M_['mass']/1000; W = m*G
n0 = 5603/60; D18 = 20*.0254; CT = 4.284*G/(RHO0*n0**2*D18**4); CQ = .85/(RHO0*n0**2*D18**5)
KV, RM, I0 = 360., .045, 1.4; KQ = 60/(2*np.pi*KV)
def lift_motor(n, rho):                                  # rev/s -> thrust N, volts, amps, watts
    T = CT*rho*n**2*D18**4; Q = CQ*rho*n**2*D18**5; I = Q/KQ+I0; U = n*60/KV+I*RM; return T, U, I, U*I/.96
def at_thrust(T, rho): n = np.sqrt(T/(CT*rho*D18**4)); return lift_motor(n, rho)
def max_thrust(rho, volts, amps): ns = np.linspace(20, 180, 3000); r = np.array([lift_motor(n, rho) for n in ns]); ok = (r[:, 1] < volts) & (r[:, 2] < amps); return r[ok][-1]
out = {}; chk = [round(float(q), 2) for q in at_thrust(1.944*G, RHO0)]
Eb = CELLS*CELL_WH; use = .80; DOWN = 1.06               # keep 20 % in the pack; 6 % extra for airframe under the propellers
def hover(mass, rho=RHO): r = at_thrust(mass*G*DOWN/4, rho); return 4*r[3]+25, r
Ph, rh = hover(m); mt = max_thrust(RHO, 20.4, 40.); mf = max_thrust(RHO, 23.4, 40.); ml = max_thrust(1.10, 23.4, 40.); out['hover'] = dict(power_W=Ph, amps_each=rh[2], volts=rh[1], max_thrust_each_kg=mt[0]/G, thrust_ratio=4*mt[0]/W, max_amps=mt[2], thrust_ratio_full_pack=4*mf[0]/W, thrust_ratio_lowland_40A=4*ml[0]/W)
# ---- drag: wing + tail from AeroSandbox polar, body and bits by hand (drag area, m2)
pol = np.array(A['polar_wing_tail']); p = pol[pol[:, 0] == 20.]; bits = dict(body=.0033*1.35*.46*2, booms=2*.0025, stopped_lift_props=4*.0011, motors_blocks=4*.0014, gear=.0050, camera=.0045, saddles_gaps=.0030)
CDA = sum(bits.values())*1.10
def drag(V, mass, rho=RHO): q = .5*rho*V*V; CL = mass*G/(q*S); return (float(np.interp(CL, p[:, 2], p[:, 3]))*S+CDA)*q if CL < 1.35 else np.inf, CL
ETA = .72*.86*.95; AV = 28.                              # propeller x motor x controller; electronics + camera + servos + radio
def cruise(mass, V, rho=RHO): return drag(V, mass, rho)[0]*V/ETA+AV
CLMAX = A['foil_CLmax_Re'][1]*.92; Vs = np.sqrt(2*W/(RHO*S*CLMAX)); Vv = np.arange(np.ceil(Vs*1.2), 31, .5); pw = np.array([cruise(m, v) for v in Vv]); 
def mission(mass, V, hov_min=2.5, E=Eb*use, climb=120., rho=RHO): e = E-hover(mass, rho)[0]*hov_min/60-mass*G*climb/ETA/3600-hover(mass, rho)[0]*.4*.5/60; t = e/cruise(mass, V, rho); return t*60
i = int(np.argmin(pw)); j = int(np.argmin(pw/Vv)); Vc = 19/np.sqrt(RHO/RHO0)   # 19 m/s indicated, set by the stall margin in turns
out.update(mass_kg=m, wing_loading=m/S, stall_ms=float(Vs), stall_indicated=float(Vs*np.sqrt(RHO/RHO0)), stall_indicated_bank30=float(Vs*np.sqrt(RHO/RHO0/np.cos(np.radians(30)))), stall_indicated_bank40=float(Vs*np.sqrt(RHO/RHO0/np.cos(np.radians(40)))), best_range_ms=float(Vv[j]), best_time_ms=float(Vv[i]), cruise_ms=Vc, cruise_W=float(cruise(m, Vc)), L_over_D=float(W/drag(Vc, m)[0]), CL_cruise=float(drag(Vc, m)[1]), drag_bits=bits, battery_Wh=Eb,
  minutes=mission(m, Vc), minutes_low=mission(m, Vc)*.75, km=mission(m, Vc)*60*Vc/1000, km_low=mission(m, Vc)*60*Vc/1000*.75, minutes_one_pack=mission(m-M_['groups']['power']*0-CELLS*71*PACK_EXTRA/2/1000, Vc, E=Eb/2*use), hover_only_min=Eb*use/Ph*60)
c = .8*(2*(.4327-.0)*(1-.40)+.4934*(1-.40)+0); out['carbon_tube_option'] = dict(saves_kg=2*.4327*.6+.4934*.6, minutes=mission(m-(2*.4327*.6+.4934*.6), Vc))
for nm, dm in (('plus_500g', .5),): out[nm] = dict(minutes=mission(m+dm, Vc), thrust_ratio=4*mt[0]/((m+dm)*G))
# ---- climb on the wing: AT4120 KV500 at 700 W electrical
out['climb_ms_700W'] = float((700*.62-drag(Vc, m)[0]*Vc)/W)
# ---- hover in wind: side area at Cd 1.0, lean limited to 15 deg
out['hover_wind_ms_15deg'] = float(np.sqrt(2*W*np.tan(np.radians(15))/(RHO*(.16+.05+.06)*1.1)))
# ---- balance under lift motors
xc = M_['cg'][0]; out['balance'] = dict(cg=xc, lift_mid=(X_FM+X_RM)/2, front_share=(X_RM-xc)/(X_RM-X_FM), neutral=A['neutral_x'], margin=(A['neutral_x']-xc)/A['mac'])
# ---- strength
def tubeZ(d, t): return np.pi/32*(d**4-(d-2*t)**4)/d
def tubeI(d, t): return np.pi/64*(d**4-(d-2*t)**4)
Z, I = tubeZ(TUBE_D, TUBE_T), tubeI(TUBE_D, TUBE_T); N = 3.8; y = np.linspace(0, SPAN/2/1000, 2001); l = np.sqrt(1-(y/(SPAN/2000))**2)*.5+.5*np.array([chord(q*1000) for q in y])/C0; l *= N*W/2/np.trapezoid(l, y)
wg = np.array([chord(q*1000) for q in y])/C0; ms = (M_['groups']['wing']/1000)/2; wg *= N*ms*G/np.trapezoid(wg, y); boomm = (M_['groups']['boom']/2+M_['groups']['tail']/2+2*(175+36+48))/1000
Mb = lambda y0: float(np.trapezoid(np.where(y > y0, (l-wg)*(y-y0), 0), y)-(N*boomm*G*(YB/1000-y0) if y0 < YB/1000 else 0))
YLD = dict(alloy_6063_T5=145., alloy_6063_T6=215., alloy_6061_T6=275.); st = {}
Ms = max(Mb(0), Mb(YB/1000), Mb(.45)); st['wing_3.8g'] = dict(moment_Nm=[Mb(0), Mb(.4), Mb(.45)], stress=Ms*1000/Z)
Mh = 2*mt[0]*YB/1000; st['hover_full_thrust_spar'] = dict(moment_Nm=Mh, stress=Mh*1000/Z)
a = (SAD_ := 55.-20)-X_FM; Mf = mt[0]*a/1000; st['front_boom_full_thrust'] = dict(moment_Nm=Mf, stress=Mf*1000/Z, sag_mm=mt[0]*a**3/(3*69000*I)); a2 = X_RM-270.; st['rear_boom_full_thrust'] = dict(moment_Nm=mt[0]*a2/1000, stress=mt[0]*a2/Z)
ft = A['Cm_per_deg_elevator']; Lt = .144*.5*RHO*28**2*.9; Mt = (Lt/2+3*.226*G)*(.905-.27); st['tail_load_boom'] = dict(tail_load_N=Lt, moment_Nm=Mt, stress=Mt*1000/Z)
leg = (GEAR_Y-66)/1000; F = 3*W/4; Zg = GEAR_W*GEAR_T**2/6; st['gear_3g'] = dict(moment_Nm=F*leg, stress=F*leg*1000/Zg)
for k, v in st.items(): v['safety'] = {q: round(s/v['stress'], 2) for q, s in YLD.items()}
EI = 69e9*I*1e-12; st['boom_front_Hz'] = float(np.sqrt(3*EI/((-X_FM+35)/1000)**3/(.175+.036+.09+.05))/2/np.pi); st['boom_tail_Hz'] = float(np.sqrt(3*EI/.66**3/.32)/2/np.pi); st['lift_prop_rev_Hz'] = float(np.sqrt(W/4*DOWN/(CT*RHO*D18**4))); out['strength'] = st
h = -Z_GND+M_['cg'][2]; out['tip_angle_deg'] = dict(side=float(np.degrees(np.arctan(GEAR_Y/h))), back=float(np.degrees(np.arctan((GEAR_X[1]-xc)/h))), front=float(np.degrees(np.arctan((xc-GEAR_X[0])/h))))
out['check_motor_model'] = dict(model=chk, note='thrust N, V, A, W at 1944 g sea level; the maker measured 211 W with the KV300 motor'); json.dump(out, open(H+'/sim/perf.json', 'w'), indent=1, default=float); print(json.dumps(out, indent=1, default=lambda q: float(q)))
