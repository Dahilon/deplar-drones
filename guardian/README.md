# Guardian

![Guardian, computer render](renders/hero.jpg)

**Status: computer model. Never built, never flown.**

## Purpose

Guardian is a small tail-sitter with a camera in its nose. It stands on four tail fins, takes off straight up, tips over to fly forward, and lands on the same fins. Four propellers push from behind the wings, so the camera never sees them, and the four motors do all the steering.

It is made for carrying a camera to a place quickly, looking around, and coming back to be used again. Compared with [T1](../tail-sitter-t1/README.md) it is lighter and smoother, but it needs molds and more skill to build.

## Specs

<!-- specs -->
| | Modelled |
| --- | --- |
| Take-off weight | 1.39 kg with the Li-ion pack, 1.40 kg with the LiPo |
| Size standing | 500 mm high, 558 mm across the propellers, body 110 mm |
| Battery | Li-ion 6S1P Molicel P50B 5 Ah (108 Wh) or LiPo 6S 3,000 mAh (67 Wh) |
| Motors and propellers | 4 x T-Motor F90 1300KV, HQ 7 x 4 in, three blades, pushing from behind |
| Thrust / weight | 2.6 Li-ion, 4.4 LiPo, at sea level |
| Hover time | 24 min Li-ion, 14 min LiPo; 20 min Li-ion at 3,500 m hot |
| Flight time at its speed limit | 13 min at 95 km/h Li-ion, 6 min at 105 km/h LiPo, using 85 % and 80 % of the battery |
| Speed limit in the settings | 95 km/h Li-ion, 104 km/h LiPo. The motors could push it to 120 and 160, but it wobbles and crashes well before that, see known issues |
| Balance margin | -35 mm (unsteady: the autopilot must hold it) |
| Steady wind that tips it over, parked | 8 m/s at sea level |
| Simulator flights | 23 of 38 ended well |
<!-- /specs -->

Everything above is calculated from the CAD or flown in a simulator. Nothing is measured.

## Pictures

<!-- gallery -->
| ![Inside: battery, electronics stack and camera](renders/inside.jpg) | ![Forward flight](renders/flight.jpg) |
| --- | --- |
| Inside: battery, electronics stack and camera | Forward flight |

| ![The camera tilts inside the nose slot](renders/nose.jpg) | ![Pusher motor under a pod](renders/motor.jpg) |
| --- | --- |
| The camera tilts inside the nose slot | Pusher motor under a pod |

![Tail fins with rubber feet](renders/feet.jpg)

*Tail fins with rubber feet*
<!-- /gallery -->

## Run it

All commands start from the top folder, after the [setup](../README.md#try-it).

```
.venv/bin/python run.py study guardian      # flight time, balance, wind, landing -> sim/results/
.venv/bin/python run.py fly guardian        # simulator flights (Linux with ArduPlane 4.7.3 SITL)
.venv/bin/python run.py render guardian     # pictures (Blender)
sh guardian/sim/cfd/run_all.sh              # airflow simulation (Linux with OpenFOAM, about an hour)
```

**The CAD.** Open [cad/step/guardian.step](cad/step/guardian.step) in any CAD program. To rebuild it from the script, in Autodesk Fusion:

1. Go to **Utilities > Add-ins > Scripts and Add-Ins**, click **+** and pick the folder [cad/fusion/guardian_build](cad/fusion/guardian_build).
2. Run **guardian_build**. It draws the aircraft in a new document in a few minutes and rewrites `cad/model.json`, the STEP file and the mesh files.
3. To change the aircraft, edit the values at the top of [guardian_builder.py](cad/fusion/guardian_build/guardian_builder.py) and run the script again.

The reasons behind the shape are in the [design notes](docs/DESIGN_NOTES.md).

## Simulator flights

ArduPlane 4.7.3 flying this design's own physics model ([sim/physics.py](sim/physics.py)). It tests the settings and the software, not the aircraft.

<!-- flights -->
| Flight | Conditions | Result |
| --- | --- | --- |
| Hover, calm, sea level | Li-ion | **Ended well.** Motors up to 56 % in hover; held its place; landed at 0.31 m/s, 0.04 m from the takeoff point; 1 min 11 s in the air, 319 mAh used |
| Hover, calm, sea level | LiPo | **Ended well.** Motors up to 61 % in hover; held its place; landed at 0.36 m/s, 0.06 m from the takeoff point; 1 min 11 s in the air, 332 mAh used |
| Hover, calm, 3,500 m +20 C | Li-ion | **Ended well.** Motors up to 77 % in hover; held its place; landed at 0.29 m/s, 0.07 m from the takeoff point; 1 min 11 s in the air, 481 mAh used |
| Hover in wind, sea level | Li-ion, 6 m/s, gusts 2 | **Failed.** Landed softly, then the wind blew it over; motors up to 61 % in hover; held its place; landed at 0.29 m/s, 0.61 m from the takeoff point; 1 min 41 s in the air, 425 mAh used |
| Hover in wind, sea level | Li-ion, 8 m/s, gusts 3 | **Ended well.** Motors up to 60 % in hover; held its place; landed at 0.31 m/s, 1.1 m from the takeoff point; 1 min 41 s in the air, 416 mAh used |
| Hover in strong wind, sea level | Li-ion, 10 m/s, gusts 4 | **Failed.** Landed softly, then the wind blew it over; motors up to 63 % in hover; drifted 24 m downwind; landed at 0.34 m/s, 24.18 m from the takeoff point; 1 min 41 s in the air, 417 mAh used |
| Hover in strong wind, sea level | LiPo, 12 m/s, gusts 4 | **Failed.** Landed softly, then the wind blew it over; motors up to 63 % in hover; drifted 58 m downwind; landed at 0.45 m/s, 58.29 m from the takeoff point; 1 min 41 s in the air, 463 mAh used |
| Hover in wind, 3,500 m +20 C | Li-ion, 8 m/s, gusts 3 | **Ended well.** Motors up to 78 % in hover; held its place; landed at 0.34 m/s, 0.87 m from the takeoff point; 1 min 41 s in the air, 596 mAh used |
| Standing on the ground in wind, then takeoff | Li-ion, 8 m/s, gusts 3, nobody holding it | **Failed.** The wind blew it over before takeoff |
| Low hover 1 m over the ground | Li-ion, 8 m/s, gusts 4, held until takeoff | **Ended well.** Held its place; moved at most 2.19 m while 1 m up; landed at 0.35 m/s, 1.71 m from the takeoff point; 0 min 36 s in the air, 155 mAh used |
| Fast flight and back to hover | Li-ion, calm | **Ended well.** Motors up to 57 % in hover; back to hover from 93 km/h (rose 0.3 m); landed at 0.34 m/s, 488.94 m from the takeoff point; 1 min 46 s in the air, 517 mAh used |
| Fast flight and back to hover | LiPo, 8 m/s, gusts 3, held until takeoff | **Failed.** Landed softly, then the wind blew it over; motors up to 66 % in hover; back to hover from 92 km/h (rose 0.0 m); landed at 0.26 m/s, 668.72 m from the takeoff point; 1 min 51 s in the air, 552 mAh used |
| Fast flight and back to hover, 3,500 m +20 C | Li-ion, 8 m/s, gusts 3, held until takeoff | **Failed.** Landed softly, then the wind blew it over; motors up to 93 % in hover; back to hover from 104 km/h (rose 0.0 m); landed at 0.38 m/s, 782.85 m from the takeoff point; 1 min 45 s in the air, 687 mAh used |
| Square with four turns | Li-ion, 6 m/s, gusts 2, held until takeoff | **Ended well.** Motors up to 65 % in hover; back to hover from 101 km/h (rose 0.0 m); landed at 0.34 m/s, 394.82 m from the takeoff point; 2 min 9 s in the air, 766 mAh used |
| Level at 95 km/h | Li-ion, calm | **Ended well.** Motors up to 61 % in hover; 103.3 km/h, 642 W; wobbled by 22 degrees; back to hover from 107 km/h (rose 0.0 m); landed at 0.3 m/s, 2480.83 m from the takeoff point; 3 min 6 s in the air, 1240 mAh used |
| Level at 105 km/h, over the speed limit in the settings | Li-ion, calm | **Failed.** Lost control and crashed; motors up to 51 % in hover; 0 min 59 s in the air, 663 mAh used |
| Level at 104 km/h | LiPo, calm | **Ended well.** Motors up to 67 % in hover; 103.2 km/h, 509 W; back to hover from 103 km/h (rose 1.4 m); landed at 0.34 m/s, 2595.85 m from the takeoff point; 3 min 7 s in the air, 1010 mAh used |
| Level at 120 km/h, over the speed limit in the settings | LiPo, calm | **Failed.** Timed out after 60 s waiting for standing still; motors up to 74 % in hover; 132.3 km/h, 1408 W, climbing -0.1 m/s; wobbled by 25 degrees; back to hover from 122 km/h (rose 35.3 m); 2 min 52 s in the air, 2025 mAh used |
| Level at 130 km/h, over the speed limit in the settings | LiPo, calm | **Failed.** Lost control and crashed; motors up to 67 % in hover; 0 min 53 s in the air, 697 mAh used |
| Stick fully forward, held at the speed limit, sea level | LiPo, calm | **Ended well.** Motors up to 68 % in hover; 106.9 km/h, 555 W; back to hover from 99 km/h (rose 1.5 m); landed at 0.27 m/s, 1704.62 m from the takeoff point; 2 min 36 s in the air, 832 mAh used |
| Stick fully forward, held at the speed limit, sea level | Li-ion, calm | **Ended well.** Motors up to 56 % in hover; 96.6 km/h, 435 W; back to hover from 93 km/h (rose 0.3 m); landed at 0.35 m/s, 1591.94 m from the takeoff point; 2 min 36 s in the air, 783 mAh used |
| Stick fully forward, held at the speed limit, 2,500 m | LiPo, calm | **Ended well.** Motors up to 83 % in hover; 121.1 km/h, 618 W; back to hover from 111 km/h (rose 1.8 m); landed at 0.38 m/s, 1943.94 m from the takeoff point; 2 min 40 s in the air, 1040 mAh used |
| Straight climb | LiPo, calm | **Ended well.** Motors up to 71 % in hover; 135.1 km/h, 2005 W, climbing 37.5 m/s; landed at 0.31 m/s, 0.09 m from the takeoff point; 5 min 30 s in the air, 2230 mAh used |
| Straight climb, 3,500 m +20 C | Li-ion, calm | **Ended well.** Motors up to 83 % in hover; 109.3 km/h, 1114 W, climbing 30.4 m/s; landed at 0.36 m/s, 0.05 m from the takeoff point; 4 min 47 s in the air, 2356 mAh used |
| Circle at 95 km/h | Li-ion, calm | **Ended well.** Motors up to 60 % in hover; 96.8 km/h, 443 W; back to hover from 97 km/h (rose 0.4 m); landed at 0.34 m/s, 334.62 m from the takeoff point; 3 min 29 s in the air, 1107 mAh used |
| Waypoint flight, auto takeoff and landing | Li-ion, 5 m/s, gusts 2 | **Ended well.** Motors up to 67 % in hover; back to hover from 94 km/h (rose 0.0 m); landed at 0.36 m/s, 0.21 m from the takeoff point; 3 min 32 s in the air, 1440 mAh used |
| One motor stops in hover | LiPo, calm | **Failed.** Fell to the ground; motors up to 95 % in hover; 0 min 17 s in the air, 92 mAh used |
| One motor stops in hover | Li-ion, calm | **Failed.** Fell to the ground; motors up to 95 % in hover; 0 min 16 s in the air, 81 mAh used |
| Long flight at 95 km/h until it comes home | Li-ion, calm | **Ended well.** Motors up to 71 % in hover; 96.7 km/h, 438 W; back to hover from 95 km/h (rose 0.0 m); landed at 0.29 m/s, 0.06 m from the takeoff point; 10 min 58 s in the air, 3904 mAh used |
| Long flight at 100 km/h until it comes home, over the speed limit in the settings | Li-ion, calm | **Ended well.** Motors up to 69 % in hover; 110.0 km/h, 830 W; wobbled by 21 degrees; back to hover from 110 km/h (rose 0.0 m); landed at 0.27 m/s, 0.05 m from the takeoff point; 5 min 8 s in the air, 3344 mAh used |
| Long flight at 104 km/h until it comes home | LiPo, calm | **Ended well.** Motors up to 70 % in hover; 106.2 km/h, 550 W; back to hover from 100 km/h (rose 0.0 m); landed at 0.24 m/s, 0.06 m from the takeoff point; 6 min 14 s in the air, 2404 mAh used |
| Long flight at 110 km/h until it comes home, over the speed limit in the settings | LiPo, calm | **Ended well.** Motors up to 71 % in hover; 116.8 km/h, 880 W; wobbled by 20 degrees; back to hover from 118 km/h (rose 0.0 m); landed at 0.33 m/s, 0.1 m from the takeoff point; 4 min 37 s in the air, 2644 mAh used |
| Landing in gusty wind, try 1 | Li-ion, 8 m/s, gusts 4 | **Failed.** Landed softly, then the wind blew it over; motors up to 57 % in hover; held its place; landed at 0.34 m/s, 1.94 m from the takeoff point; 0 min 47 s in the air, 183 mAh used |
| Landing in gusty wind, try 2 | Li-ion, 8 m/s, gusts 4 | **Ended well.** Motors up to 56 % in hover; held its place; landed at 0.35 m/s, 0.19 m from the takeoff point; 0 min 47 s in the air, 190 mAh used |
| Landing in gusty wind, try 3 | Li-ion, 8 m/s, gusts 4 | **Failed.** Landed softly, then the wind blew it over; motors up to 56 % in hover; drifted 6 m downwind; landed at 0.19 m/s, 5.58 m from the takeoff point; 0 min 47 s in the air, 188 mAh used |
| Landing in gusty wind, try 4 | Li-ion, 8 m/s, gusts 4 | **Failed.** Landed softly, then the wind blew it over; motors up to 56 % in hover; held its place; landed at 0.29 m/s, 0.71 m from the takeoff point; 0 min 47 s in the air, 192 mAh used |
| Landing in gusty wind, try 5 | Li-ion, 8 m/s, gusts 4 | **Failed.** Landed softly, then the wind blew it over; motors up to 61 % in hover; held its place; landed at 0.3 m/s, 1.18 m from the takeoff point; 0 min 47 s in the air, 201 mAh used |
| Landing in gusty wind, try 6 | Li-ion, 8 m/s, gusts 4 | **Ended well.** Motors up to 59 % in hover; held its place; landed at 0.32 m/s, 3.97 m from the takeoff point; 0 min 47 s in the air, 187 mAh used |
<!-- /flights -->

## Parts

[parts.csv](parts.csv) lists every made and bought part. The aircraft flies with one of the two batteries, not both.

## Known issues

1. **It can start to wobble in forward flight, and above its speed limit it crashes.** This is the biggest fault of the design. The balance point sits behind the total lift, so the motors must correct all the time. Something sets off a wobble, the motors run out of power to correct it, and it loses height. In the simulator the Li-ion version wobbled at 100 km/h and crashed at 105; the LiPo version wobbled at 110 and crashed at 130. The settings stop at 95 and 104 km/h. That lowers the risk but does not remove it: at 95 km/h the Li-ion version still wobbled by 22 degrees in one of four flights. Do not build it for forward flight before the balance is fixed.
2. **If one motor stops, it falls.** The other three cannot hold it level. A parachute is not drawn.
3. **Wind blows it over on the ground.** The fins stand close together: about 8 m/s of steady wind is enough on flat ground, about 4 m/s on a 10 degree slope. This is the most common failure in the simulator: with wind of 8 m/s and gusts it landed softly and then usually fell over, and it could not stand there before takeoff. It also fell over once at 6 m/s with gusts. Until the feet are wider, treat it as a calm-weather aircraft. Never hold it or catch it by hand with the motors armed.
4. **A hard landing squashes the feet flat.** They take a 0.5 m drop. At 1 m the rubber runs out of travel and the shock goes into the fins and electronics.
5. **Hovering in wind is limited to about 11 m/s at sea level.** Beyond that it must lean over more than 35 degrees to hold its place.
6. **The airflow simulation is simplified:** smooth skin, no propellers, no camera slot or antennas, and one mesh size. A fixed amount is added for what is missing. It also shows a small sideways force in straight flight that a symmetric shape cannot have, about as much as 1 degree of tilt. That is an error of the simulation. The flight model's lift matches it to about 10 %.
7. **The propellers sit behind the pods and wings, and no loss is counted for that.** Thrust comes from the motor maker's bench table, with free air in front of the propeller. Real thrust and hover time will be lower.
8. **Black skin gets hot:** about 74 C in 40 C sun. Use a resin that is cured for 100 C, or paint it light.
9. **The molds, the wiring and the camera cable are not drawn,** and shell weight is an assumption about how well it is laid up.

## Roadmap

1. Make the balance steady: move weight forward, or give it larger fins further back. This also raises the speed limit.
2. Widen the feet, so that wind does not push it over on the ground.
3. Make one wing and one fin, weigh them and bend them.
4. Measure one motor and propeller on a thrust stand, with the propeller behind a pod.
5. Draw the molds.
