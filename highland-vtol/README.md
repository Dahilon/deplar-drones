# Highland VTOL

![Highland VTOL, computer render](renders/hero.jpg)

**Status: computer model. Never built, never flown.**

## Purpose

Highland takes off and lands like a helicopter and cruises like a plane. Four motors lift it, a fifth pushes it forward, and a 2.6 m wing does the work in between. It carries a camera for mapping, inspection and looking after land.

It is drawn for two hard conditions: thin air at 2,400 m, and a country where most aircraft parts must be imported. The airframe is foam, glass cloth, plywood and one size of aluminium tube, made with hand tools, a laser or CNC shop and a 3D printer. The motors, electronics and battery cells are bought.

## Specs

<!-- specs -->
| | Modelled |
| --- | --- |
| Take-off weight | 11.4 kg |
| Wingspan / length | 2.64 m / 1.57 m; packs to 1.65 m |
| Design air | 2,400 m, 30 C |
| Battery | 6S6P Li-ion, 36 Molicel P50B cells, 648 Wh |
| Lift | 4 x T-Motor MN501-S KV360, 20 x 6 in |
| Forward flight | 1 x T-Motor AT4120 KV500, 15 x 8 in, pusher |
| Cruise | 81 km/h, 521 W |
| Flight time | 50 min calculated; plan on 38. Ends with 20 % left in the battery |
| Distance | 68 km calculated; plan on 51 |
| Lift thrust / weight | 1.8 on a full battery, 1.56 nearly empty |
| Wing stall | 13.6 m/s on the airspeed sensor |
| Wing spar in a 3.8 g pull-up | safety 1.7 in 6063-T6, 1.1 in T5 |
| Simulator flights | 3 of 3 ended well (still air, 7 and 10 m/s wind) |
<!-- /specs -->

Everything above is calculated or simulated. Nothing is measured.

## Pictures

<!-- gallery -->
| ![From behind: the pusher sits between the booms](renders/rear.jpg) | ![From above](renders/top.jpg) |
| --- | --- |
| From behind: the pusher sits between the booms | From above |

| ![Gimbal camera under the nose](renders/camera.jpg) | ![Body shell made see-through: two battery packs and the tray](renders/inside.jpg) |
| --- | --- |
| Gimbal camera under the nose | Body shell made see-through: two battery packs and the tray |

| ![Foam and shell hidden: spar, booms, ribs and frames](renders/skeleton.jpg) | ![Exploded view](renders/exploded.jpg) |
| --- | --- |
| Foam and shell hidden: spar, booms, ribs and frames | Exploded view |
<!-- /gallery -->

## Run it

All commands start from the top folder, after the [setup](../README.md#try-it).

```
.venv/bin/python run.py cad highland-vtol        # build all 132 parts, weigh them, check overlaps, export everything
.venv/bin/python run.py study highland-vtol      # wing and tail aerodynamics, flight time, strength
.venv/bin/python run.py fly highland-vtol        # three simulator flights (Linux with ArduPlane 4.7.3 SITL)
.venv/bin/python run.py render highland-vtol     # pictures (Blender)
```

[design.py](design.py) holds every dimension and [build.py](build.py) turns it into solid parts with CadQuery. No other CAD program is needed. To see the result without running anything, open [cad/highland_vtol_v1.step](cad/highland_vtol_v1.step).

`cad/step/` and `cad/stl/` (one file per part) are not stored here because they are large. `run.py cad highland-vtol` makes them.

## Build it

[docs/BUILD_GUIDE.md](docs/BUILD_GUIDE.md) walks a workshop through it. [cad/shop](cad/shop) has the A3 drawings, cutting files, full-size foam templates, sections for the body mould and print files. [parts.csv](parts.csv) lists what to buy and which material to get.

## Checks done

- 132 parts, each one solid piece. The only overlap is 23 mm3 at a glued hatch rail.
- Every propeller was turned through a full circle: no part is in the way.
- Wing spar, booms and landing gear: hand calculations in `sim/perf.json`.
- ArduPilot's own quadplane simulator with this design's weight, wing and tail numbers: takeoff, wing flight, a square course and a vertical landing in still air and in 7 and 10 m/s wind, one flight each. This tests the software and the settings, not the aircraft.

## Known issues

1. **Flight time is a hand estimate.** Body and gear drag are guessed from handbook values. A real flight can easily be a quarter worse, so plan with the lower numbers.
2. **It does not recover from a stall in the simulator.** Earlier settings crashed: 40 degrees of bank at 17 m/s, and 30 degrees at 18 m/s in 10 m/s wind. The limits in the settings file come from that. Do not loosen them.
3. **The propellers sit close together.** The pusher and the rear lift propellers clear each other by about 28 mm in the model. With 8 mm of safety space around each one, their circles touch. Boom flex and loose joints could use up that gap. Check it by hand, and consider moving the rear motors.
4. **The wing spar has little reserve in soft aluminium.** At a 3.8 g pull-up the safety factor is 1.7 in 6063-T6 but only 1.1 in T5. Know which one you bought.
5. **The lift propeller and motor pair is not a maker-tested pair.** Thrust is worked out from the motor data and a table for a slightly slower motor. Below about 1,500 m this pair can overload the motor: use 18 in propellers there.
6. **The motor screw circle is not confirmed.** It is drawn at 25 mm. Measure your motor first.
7. **Not drawn:** hinges, hatch latches, wiring, the mould itself and the camera adapter plate.
8. **No study of flutter, fatigue or heat, and no rain protection.** Do not fly it in rain.
9. **The CAD script gives slightly different weights on Linux and macOS.** Five thin curved parts differ by up to 3 %, the whole aircraft by 6 g. The published numbers are from macOS.

## Roadmap

1. Build and break a 300 mm piece of wing. Weigh the skin.
2. Measure one lift motor and propeller on a thrust stand.
3. Open the gap between the pusher and the rear lift propellers.
4. Draw the hinges, latches and camera plate.
5. Run an airflow simulation of the body, booms and gear to replace the drag guess.
