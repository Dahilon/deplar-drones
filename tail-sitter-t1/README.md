# Tail-sitter T1

![Tail-sitter T1, computer render](renders/hero.jpg)

**Status: computer model. Never built, never flown.**

## Purpose

T1 is a drone you can print at home. It stands on its tail, takes off straight up, tips over and flies forward on four short wings, then stands up again to land on the same feet. It has no moving wing surfaces: the four motors do all the steering.

It is made for hovering and short trips with a small camera or sensor in thin mountain air. It is not a fast or long-range aircraft, and the numbers below show why.

## Specs

<!-- specs -->
| | Modelled |
| --- | --- |
| Take-off weight | 2.58 kg with a 250 g sensor or ballast |
| Size standing | 490 mm high, 701 mm across the propellers |
| Battery | 6S2P Li-ion, 12 Molicel P50B cells, 216 Wh |
| Motors and propellers | 4 x T-Motor 2812 KV900, 9.5 x 5 in, three blades |
| Thrust / weight | 2.29 at sea level, 2.07 at 3,500 m on a hot day |
| Hover time | 25 min at sea level, 23 min at 2,400 m, 21 min at 3,500 m hot |
| Longest forward flight | 22 min at 2,400 m, slow and nose-high |
| At 100 km/h | 14 min at 2,400 m |
| Top speed | 129 km/h in the simulator at 2,400 m; 119 km/h calculated at sea level |
| Wings carry the weight from | 94 km/h at sea level, 108 km/h at 2,400 m |
| Steady wind that tips it over, parked | 28 m/s at 2,400 m |
| Simulator flights | 16 of 17 ended well |
<!-- /specs -->

Everything above is calculated from the CAD or flown in a simulator. Nothing is measured.

## Pictures

<!-- gallery -->
| ![Inside: two battery modules above the wings, sensor bay low](renders/inside.jpg) | ![Forward flight](renders/flight.jpg) |
| --- | --- |
| Inside: two battery modules above the wings, sensor bay low | Forward flight |

| ![From below: bottom door with the sensor window](renders/below.jpg) | ![From above](renders/top.jpg) |
| --- | --- |
| From below: bottom door with the sensor window | From above |
<!-- /gallery -->

## Run it

All commands start from the top folder, after the [setup](../README.md#try-it).

```
.venv/bin/python run.py study tail-sitter-t1      # flight time, wind, balance, strength -> sim/results/
.venv/bin/python run.py fly tail-sitter-t1        # 17 simulator flights (Linux with ArduPlane 4.7.3 SITL)
.venv/bin/python run.py render tail-sitter-t1     # pictures (Blender)
```

**The CAD.** Open [cad/step/tailsitter.step](cad/step/tailsitter.step) in any CAD program. To rebuild it from the script, in Autodesk Fusion:

1. Go to **Utilities > Add-ins > Scripts and Add-Ins**, click **+** and pick the folder [cad/fusion/tailsitter_build](cad/fusion/tailsitter_build).
2. Run **tailsitter_build**. It draws the aircraft in a new document in a few minutes and rewrites `cad/model.json`, the STEP file and the STL files.
3. To change the aircraft, edit the values under **Modify > Change Parameters**, keep that document open and run the script again.

**Printing.** All parts fit a 220 x 220 x 250 mm printer. The files are in [cad/stl](cad/stl). Use ASA, in light grey: black skin reaches about 74 C in 40 C sun. The wings are 2 walls with 8 % infill, the pods 3 walls with 25 %.

## Simulator flights

ArduPlane 4.7.3 flying this design's own physics model ([sim/physics.py](sim/physics.py)). It tests the settings and the software, not the aircraft.

<!-- flights -->
| Flight | Conditions | Result |
| --- | --- | --- |
| Hover, calm, 3,500 m | calm | **Ended well.** Motors up to 42 % in hover; held its place; landed at 0.3 m/s, 0.04 m from the takeoff point; 1 min 11 s in the air, 409 mAh used |
| Hover in wind, 2,400 m | 8 m/s, gusts 3 | **Ended well.** Motors up to 50 % in hover; held its place; landed at 0.27 m/s, 0.88 m from the takeoff point; 1 min 41 s in the air, 556 mAh used |
| Hover in strong wind, 2,400 m | 12 m/s, gusts 4 | **Ended well.** Motors up to 49 % in hover; drifted 33 m downwind; landed at 0.26 m/s, 32.8 m from the takeoff point; 1 min 41 s in the air, 587 mAh used |
| Hover past the limit, 2,400 m | 15 m/s, gusts 5 | **Ended well.** Motors up to 50 % in hover; drifted 160 m downwind; landed at 0.25 m/s, 160.36 m from the takeoff point; 1 min 40 s in the air, 627 mAh used |
| Hover in wind, 3,500 m | 10 m/s, gusts 4 | **Ended well.** Motors up to 75 % in hover; held its place; landed at 0.3 m/s, 4.01 m from the takeoff point; 1 min 41 s in the air, 734 mAh used |
| Low hover 1 m over the ground | 8 m/s, gusts 4 | **Ended well.** Held its place; moved at most 1.79 m while 1 m up; landed at 0.21 m/s, 0.94 m from the takeoff point; 0 min 35 s in the air, 201 mAh used |
| Fast flight and back to hover | calm | **Ended well.** Motors up to 63 % in hover; back to hover from 112 km/h (rose 0.3 m); landed at 0.3 m/s, 622.62 m from the takeoff point; 1 min 48 s in the air, 789 mAh used |
| Fast flight and back to hover | 10 m/s, gusts 3 | **Ended well.** Motors up to 67 % in hover; back to hover from 125 km/h (rose 1.0 m); landed at 0.22 m/s, 865.98 m from the takeoff point; 1 min 56 s in the air, 863 mAh used |
| Square with four turns | 6 m/s, gusts 2 | **Ended well.** Motors up to 70 % in hover; back to hover from 116 km/h (rose 0.0 m); landed at 0.26 m/s, 439.61 m from the takeoff point; 2 min 8 s in the air, 1277 mAh used |
| Level at 100 km/h | calm | **Ended well.** Motors up to 63 % in hover; 100.1 km/h, 745 W, climbing 0.0 m/s; back to hover from 100 km/h (rose 0.2 m); landed at 0.29 m/s, 1746.5 m from the takeoff point; 2 min 39 s in the air, 1177 mAh used |
| Top speed, full power | calm | **Ended well.** Motors up to 63 % in hover; 128.9 km/h, 1358 W, climbing -0.2 m/s; back to hover from 120 km/h (rose 1.2 m); landed at 0.3 m/s, 2587.86 m from the takeoff point; 2 min 52 s in the air, 1882 mAh used |
| Straight climb | calm | **Ended well.** Motors up to 82 % in hover; 91.0 km/h, 1684 W, climbing 25.3 m/s; landed at 0.3 m/s, 0.02 m from the takeoff point; 4 min 18 s in the air, 1633 mAh used |
| Search circle at 110 km/h | calm | **Ended well.** Motors up to 63 % in hover; 112.3 km/h, 995 W, climbing -0.0 m/s; back to hover from 111 km/h (rose 0.5 m); landed at 0.3 m/s, 261.07 m from the takeoff point; 3 min 30 s in the air, 2093 mAh used |
| Waypoint mission, auto takeoff and landing | 5 m/s, gusts 2 | **Ended well.** Motors up to 65 % in hover; back to hover from 119 km/h (rose 2.1 m); landed at 0.28 m/s, 0.66 m from the takeoff point; 3 min 7 s in the air, 2045 mAh used |
| Landing lidar stuck (mud) high up | 6 m/s, gusts 3 | **Ended well.** Motors up to 50 % in hover; held its place; landed at 0.28 m/s, 1.21 m from the takeoff point; 0 min 44 s in the air, 257 mAh used |
| One motor stops in hover | calm | **Failed.** Crashed: fell over or hit the ground at 25 deg nose-up, 0.5 m/s down; motors up to 95 % in hover; landed at 8.09 m/s, 18.45 m from the takeoff point; 0 min 14 s in the air, 100 mAh used |
| Battery runs down, comes home by itself | calm | **Ended well.** Motors up to 63 % in hover; 101.9 km/h, 792 W, climbing 0.0 m/s; back to hover from 111 km/h (rose 0.0 m); landed at 0.3 m/s, 0.07 m from the takeoff point; 12 min 38 s in the air, 7981 mAh used |
<!-- /flights -->

## Parts

[parts.csv](parts.csv) lists every printed and bought part. The sensor bay takes a cartridge of up to 90 x 130 mm and 500 g.

## Known issues

1. **If one motor stops, it falls.** In the simulator it hit the ground within seconds. Four motors with no spare thrust to steer cannot do better. A parachute is not drawn.
2. **It is slow, and forward flight saves little energy.** The wings are so short that they carry the weight only above roughly 95 to 115 km/h. The first goals were 200 km/h and 30 to 40 minutes of forward flight. It reaches neither.
3. **It is overweight.** The goal was 2.5 kg at most.
4. **Strong wind carries it away.** At 12 m/s with gusts it drifted in the hover test, at 15 m/s much further. It still landed softly.
5. **The drag figure is borrowed.** Drag and body lift come from an airflow simulation of an earlier Deplar aircraft of similar size, not from this shape. Speed and forward flight time can be well off.
6. **Some things are not drawn:** the quarter-turn latches behind the hatch holes, seals against rain and dust, the contact board in the nose cap, and rounded joints where pods meet wings.
7. **Weights of printed parts are estimates** from an assumed fill, not from a slicer or a scale.
8. **The strength figures are hand calculations** for the carbon spars only. No joint, drop or vibration has been checked in detail.

## Roadmap

1. Print three small fit tests: the body joint, a spar hole and a motor mount.
2. Print one wing with its pod, weigh it and bend it.
3. Run an airflow simulation of this shape and replace the borrowed drag figure.
4. Draw the latches and the seals.
5. Measure one motor and propeller on a thrust stand.
