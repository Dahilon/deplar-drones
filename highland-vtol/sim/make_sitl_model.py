#!/usr/bin/env python3
"""This design as ArduPilot's simulator wants it -> sim/sitl_model.json. Wing and tail numbers from sim/aero.json, weight and inertia from cad/model.json; damping terms are handbook estimates."""
import json, os, sys, numpy as np
H = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, H); from design import *
M_ = json.load(open(H+'/cad/model.json')); A = json.load(open(H+'/sim/aero.json')); P_ = json.load(open(H+'/sim/perf.json')); m = M_['mass']/1000; r2 = 180/np.pi; I = M_['inertia_kgm2']
rat = P_['hover']['thrust_ratio_full_pack']*1.5; e = .7; x = (-(1-e)+np.sqrt((1-e)**2+4*e/rat))/(2*e); cla = A['CLa_per_deg']*r2
j = dict(mass=m/1.5, diagonal_size=2*float(np.hypot((X_RM-X_FM)/2, YB))/1000, refSpd=15., refAngle=15., refVoltage=22., refCurrent=P_['hover']['power_W']/22/1.5, refAlt=3440., refTempC=15.-.0065*3440, maxVoltage=25.2, battCapacityAh=30., refBatRes=.01, propExpo=e, refRotRate=70., hoverThrOut=float(x), pwmMin=1000., pwmMax=2000., spin_min=.12, spin_max=.95, disc_area=4*np.pi*(LPROP_R/1000)**2, mdrag_coef=.1,
  moment_of_inertia=[I[0][0]*1.15, I[1][1]*1.1, I[2][2]*1.1], num_motors=4., s=A['S_m2'], b=SPAN/1000, c=A['mac']/1000, c_lift_0=.33, c_lift_a=cla, mcoeff=50., oswald=.8, alpha_stall=.24, c_drag_p=.018+sum(P_['drag_bits'].values())*1.1/A['S_m2'], c_y_b=-.35, c_y_deltar=0., c_l_p=-.48, c_l_b=A['Cl_beta_per_deg']*r2, c_l_r=.18, c_l_deltaa=.09, c_l_deltar=0.,
  c_m_0=.07, c_m_a=-P_['balance']['margin']*cla, c_m_q=-12., c_m_deltae=-A['Cm_per_deg_elevator']*22, c_n_b=A['Cn_beta_per_deg']*r2*.75, c_n_p=-.05, c_n_r=-.10, c_n_deltaa=-.004, c_n_deltar=0., CGOffset=[0., 0., 0.])
json.dump({k: ([float(q) for q in v] if isinstance(v, list) else float(v)) for k, v in j.items()}, open(H+'/sim/sitl_model.json', 'w'), indent=1); print(j)
