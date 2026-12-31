# Guardian: design notes

Why Guardian looks the way it does. All numbers are calculated or simulated.

| Choice | Reason |
| --- | --- |
| Propellers push from behind the pods | The wings and body sit in calm air, and the camera never sees a propeller |
| Fins between the wings | They stay out of the propeller discs, steady it in forward flight, and carry the feet |
| Molded shell and foam-core wings | About half the weight of a printed body of this size, and smooth |
| Thick wings, 22 % | Room for the spar and the motor wires, and they stay stiff with thin skins |
| Camera on a tilt bracket behind a slot | It can look ahead in forward flight and level in hover without a gimbal ball outside |
| Two batteries to choose from | Both weigh nearly the same. The Li-ion holds 60 % more energy but gives at most 60 A; the LiPo gives nearly twice the power |

## How the numbers are made

1. The Fusion script draws every part, gives it a weight and writes weight, balance and inertia to `cad/model.json`.
2. `sim/cfd/` puts the smooth outside shape in an airflow simulation (OpenFOAM, half model, no propellers) at two speeds, straight and at an angle. Results: `sim/results/cfd.json`.
3. `sim/study.py` takes drag from that, adds an allowance for what the simulation leaves out (camera slot, antennas, gaps, screws, paint), and calculates hover, forward flight, balance, wind and landing.
4. The lift of the nose and tail in the flight model is chosen with `sim/study.py --fit`, so that lift and pitching moment change with angle as they do in the airflow simulation. They agree to about 10 % (`cfd_check` in `sim/results/study.json`). Only the change is matched: in straight flight the simulation shows 1.2 N of lift at 120 km/h, which a symmetric shape cannot have.
5. Each airflow case runs until its forces move less than 1.5 % over 80 steps, or for 300 steps.
6. `sim/fly.py` flies the same model with the real ArduPilot software. Flights in the same wind do not always end the same way, so one flight that ends well proves little.

## Speed limit

Guardian is unsteady in forward flight and steers only with its motors. Above a certain speed the correction starts to swing back and forth, the motors reach their limit, and it loses height until it crashes. The wobble works like a shimmy: something sets it off, and then it can keep going. A short test on a full battery is not enough to find the limit, because motor power falls as the battery empties.

`AIRSPEED_MAX` is set to 26.5 m/s (95 km/h) with the Li-ion pack and 29 m/s (104 km/h) with the LiPo. Both held for a whole battery in the simulator, in calm air. These are speeds on the airspeed sensor: at 3,500 m on a hot day the true speed is 22 % higher.

| Pack | At the limit | Wobbled | Crashed |
| --- | --- | --- | --- |
| Li-ion | 95 km/h: steady in 3 flights, wobbled by 22 degrees in 1 | 100 km/h | 105 km/h |
| LiPo | 104 km/h: steady in 3 flights | 110 and 120 km/h | 130 km/h |

So a lower speed limit is not a cure. The cure is a steady airframe: weight further forward, or larger fins further back.

## Fusion model

Every size is a user parameter at the top of `guardian_builder.py`. To change the aircraft, change the value there and run the script again. It checks every pair of parts and reports overlaps larger than 1 mm3. There are none.
