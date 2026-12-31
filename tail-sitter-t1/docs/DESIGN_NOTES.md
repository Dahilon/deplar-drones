# Tail-sitter T1: design notes

Why T1 looks the way it does. All numbers are calculated or simulated.

## How it is put together

```
Airframe
  Fuselage       Skirt, CylinderHalfA, CylinderHalfB, BatteryHatch, Nose, NoseCap
  Wings          Wing_FB x2, Wing_LR x2, Spar_FB, Spar_LR
  Pods           Pod_FB x2, Pod_LR x2
  Propulsion     Motor x4, Prop x4              (simple shapes with the real weights)
  InternalFrame  RingBay, Ring1, Ring2, Ring3, Rod x4
  Battery        BatteryModule1/2, BatterySled1/2
  PayloadBay     PayloadRails, PayloadCartridge, BottomDoor
  Electronics    ESC, FlightController, RadioVideoTelemetry, GPS, Camera, WiringAllowance
LaunchCradle     Enclosure, Lid                 (a plywood stand and wind shelter; in the Fusion model only)
```

## Choices

| Choice | Reason |
| --- | --- |
| Wings low, near the tail | The long nose also makes lift. With the wings lower, the balance point sits ahead of the total lift, so forward flight is steady |
| Battery above the wings, sensor bay below | Weight forward steadies it, and a sensor in the tail looks straight down in hover. Changing the sensor moves the balance less |
| 216 Wh Li-ion pack | A small racing pack gave less than a third of the hover time |
| 2812 motors with 9.5 in propellers | The maker publishes a thrust table for exactly this pair, and smaller motors are too weak at 3,500 m |
| It stands on the four pods | The feet are 460 mm apart. On the 180 mm skirt alone the simulator showed it blowing over after landing |
| ASA plastic | Holds its shape to about 94 C. PETG-CF softens near 70 C, and black skin in the sun gets that hot |

## Wing size

`sim/optimise.py` tries 18 combinations of wing chord, wing height and skirt size. A 160 mm chord instead of 120 mm lets the wings carry the weight about 4 km/h sooner, and costs about 65 g and most of a minute of hover. The gain is too small to change the design.

## Fusion model

- Every size is a user parameter with a comment. Many follow others: moving `WingLE_Z` moves the spars, rings and batteries with it.
- The shape is calculated when the script runs. Editing a parameter alone does not move parts: run the script again.
- Each propeller turns on a joint, and each battery sled slides out through the hatch.
- The script checks every pair of parts and reports overlaps larger than 1 mm3. There are none.
