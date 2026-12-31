#!/usr/bin/env python3
"""Autopilot software test: does ArduPlane take these settings and complete takeoff -> wing flight -> square -> vertical landing at 2,400 m?
Physics: ArduPilot's own quadplane model fed with this design's weight, wing and tail numbers (sim/sitl_model.json, from sim/make_sitl_model.py). A software test: it proves nothing about the real aircraft.
  fly_test.py settings.param model.json result.json [wind m/s] [instance]"""
import subprocess, time, json, sys, math, os, tempfile
from pymavlink import mavutil, mavwp
PF, MJ, OUT = sys.argv[1:4]; WIND = float(sys.argv[4]) if len(sys.argv) > 4 else 0; AP = os.path.expanduser(os.environ.get('AP_DIR', '~/ardupilot-4.7.3')); LAT, LON, ALT0 = 9.05, 38.75, 3440; SPD = 10; I = int(sys.argv[5]) if len(sys.argv) > 5 else 7   # 3,440 m standard air = 2,400 m at 30 C
d = tempfile.mkdtemp(); import shutil; shutil.copy(MJ, d+'/m.json'); base = AP+'/Tools/autotest/default_params/quadplane.parm'; ours = d+'/ours.parm'
open(ours, 'w').write('\n'.join(l.strip().replace(',', ' ') for l in open(PF) if l.strip() and not l.startswith('#'))+'\n'); sm = d+'/sim.parm'; open(sm, 'w').write(f'SERVO4_FUNCTION 21\nSIM_WIND_SPD {WIND}\nSIM_WIND_DIR 60\nSIM_WIND_TURB {WIND/6}\nSIM_BATT_CAP_AH 30\n')
p = subprocess.Popen([AP+'/build/sitl/bin/arduplane', '--model', 'quadplane:m.json', '--speedup', str(SPD), '-I', str(I), '--wipe', '--home', f'{LAT},{LON},{ALT0},90', '--defaults', base+','+ours+','+sm], cwd=d, stdout=open(d+'/log', 'w'), stderr=subprocess.STDOUT)
R = dict(ok=False, events=[]); t0 = time.time()
try:
    time.sleep(2); m = mavutil.mavlink_connection(f'tcp:127.0.0.1:{5760+10*I}', source_system=250); m.wait_heartbeat(timeout=30); m.mav.request_data_stream_send(1, 1, 0, 5, 1); bad = []
    for l in open(ours):
        k, v = l.split(); m.mav.param_request_read_send(1, 1, k.encode(), -1); e = time.time()+2; got = None
        while time.time() < e:
            q = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=.5)
            if q and q.param_id == k: got = q.param_value; break
        if k == 'SERVO4_FUNCTION': continue
        if got is None or abs(got-float(v)) > 1e-3*max(1, abs(float(v))): bad.append([k, v, got])
    R['settings'] = sum(1 for _ in open(ours)); R['settings_not_accepted'] = bad
    w = []; L = 900/111320; Lo = L/math.cos(math.radians(LAT)); C = mavutil.mavlink
    w = [(16, 0, LAT, LON, 0), (C.MAV_CMD_NAV_VTOL_TAKEOFF, 0, LAT, LON, 40), (16, 0, LAT, LON+Lo, 100), (16, 0, LAT+L, LON+Lo, 100), (16, 0, LAT+L, LON, 100), (16, 0, LAT, LON-Lo/2, 80), (C.MAV_CMD_NAV_VTOL_LAND, 0, LAT, LON, 0)]
    done = False; m.mav.mission_count_send(1, 1, len(w), 0); e = time.time()+20
    while time.time() < e:
        q = m.recv_match(type=['MISSION_REQUEST', 'MISSION_REQUEST_INT', 'MISSION_ACK'], blocking=True, timeout=2)
        if q is None: m.mav.mission_count_send(1, 1, len(w), 0); continue
        if q.get_type() == 'MISSION_ACK': break
        c, a, la, lo, al = w[q.seq]; m.mav.mission_item_int_send(1, 1, q.seq, 3 if q.seq else 0, c, 0, 1, 0, 0, 0, 0, int(la*1e7), int(lo*1e7), al, 0)
    e = time.time()+40; armed = False
    while time.time() < e and not armed: m.set_mode('AUTO'); m.mav.command_long_send(1, 1, 400, 0, 1, 0, 0, 0, 0, 0, 0); h = m.recv_match(type='HEARTBEAT', blocking=True, timeout=1); armed = bool(h and h.get_srcSystem() == 1 and h.base_mode & 128)
    R['armed'] = armed; hi = 0; v = []; roll = 0; tr = []; S_ = {}; end = time.time()+70
    while armed and time.time() < end:
        q = m.recv_match(type=['HEARTBEAT', 'VFR_HUD', 'STATUSTEXT', 'ATTITUDE', 'GLOBAL_POSITION_INT', 'NAV_CONTROLLER_OUTPUT', 'SERVO_OUTPUT_RAW'], blocking=True, timeout=2)
        if q is None: continue
        t = q.get_type()
        S_[t] = q
        if t == 'VFR_HUD' and all(k in S_ for k in ('ATTITUDE', 'GLOBAL_POSITION_INT', 'NAV_CONTROLLER_OUTPUT', 'SERVO_OUTPUT_RAW')): a, g_, n, o = (S_[k] for k in ('ATTITUDE', 'GLOBAL_POSITION_INT', 'NAV_CONTROLLER_OUTPUT', 'SERVO_OUTPUT_RAW')); tr.append([round(x, 1) for x in (g_.time_boot_ms/1000, g_.relative_alt/1000, q.airspeed, q.groundspeed, math.degrees(a.roll), n.nav_roll, math.degrees(a.pitch), n.nav_pitch, q.throttle, o.servo1_raw, o.servo2_raw, o.servo5_raw)])
        if t == 'STATUSTEXT': R['events'].append(q.text)
        if t == 'GLOBAL_POSITION_INT': hi = max(hi, q.relative_alt/1000); R['last_pos_error_m'] = math.hypot((q.lat/1e7-LAT)*111320, (q.lon/1e7-LON)*111320*math.cos(math.radians(LAT)))
        if t == 'VFR_HUD': v.append(q.airspeed)
        if t == 'ATTITUDE': roll = max(roll, abs(math.degrees(q.roll)))
        if t == 'HEARTBEAT' and q.get_srcSystem() == 1 and not q.base_mode & 128 and hi > 20: R['ok'] = R['last_pos_error_m'] < 5 and not any('Hit ground' in x and float(x.split()[4]) > 1.5 for x in R['events']); break
    json.dump(tr, open(OUT.replace('.json', '_track.json'), 'w')); wf = [r for r in tr if r[2] > 14 and r[11] < 1100]; R['lowest_in_wing_flight_m'] = min([r[1] for r in wf] or [0]); R.update(wind=WIND, max_height_m=hi, max_airspeed=max(v or [0]), max_roll=roll)
finally: p.terminate(); p.wait(10)
R['seconds'] = time.time()-t0; json.dump(R, open(OUT, 'w'), indent=1); print(json.dumps(R, indent=1))
