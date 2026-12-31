# Highland VTOL v1: how to build one

For the workshop: a fibreglass worker, a CNC or laser shop, a metal shop and one person who solders. **This aircraft is designed and modelled only. Nobody has built or flown it.** Treat the first one as a test piece.

You need: `cad/shop/HIGHLAND_VTOL_v1_DRAWINGS_A3.pdf` (5 sheets), `cad/shop/hotwire/HOTWIRE_TEMPLATES_1to1_A3.pdf`, the cutting files in `cad/shop/flat_dxf/`, the print files in `cad/shop/print_stl/`, and the parts list `parts.csv`.

## Four rules that save the aircraft

1. **Epoxy only on the white foam.** Polyester resin, the normal fibreglass-shop resin, melts it. Polyester is fine for the body mould only.
2. **Never drill the two long boom tubes** at the motors or under the wing. The blocks clamp them.
3. **Measure every bought part before cutting for it.** The motor screw circle (drawn at 25 mm) is not confirmed.
4. **Do not make it heavier without weighing.** Finished weight in the model is 11.4 kg. Above 12 kg, stop and find out why.

## 1. Before you buy everything

Make one test piece first: 300 mm of wing, with foam, two ribs, a piece of spar tube and the glass skin. It shows whether the foam, the epoxy and the cloth you found work together. Weigh it. The finished skin should be near 400 g per square metre; at 600 g the resin is too thick or too much.

Bend-test the tube: rest a 1 m piece of 25 x 1.5 tube on two supports 900 mm apart and hang 35 kg in the middle for a minute. That loads it as hard as a 3.8 g pull-up. It must spring back straight. If it stays bent, the alloy is too soft: use 2 mm wall.

## 2. Cut the flat parts (CNC or laser)

`cad/shop/flat_parts.csv` lists each file, thickness and quantity. Red layer = cut. Try one frame in the tray slot before cutting the rest: plywood sold as 4 mm is often 3.6 or 4.2.

## 3. Wing and tail

1. Print the templates at 100 % and measure the 100 mm check line. Glue them on 3 mm plywood or aluminium, cut and sand the edges smooth.
2. Hot-wire the foam. Two people, one at each end, call the red numbers aloud. On the outer panels the inside end is 330 and the outside end is 210, so the inside hand moves faster.
3. Bore the spar hole along the blue line with a sharpened piece of the same 25 mm tube, by hand.
4. Slice the centre panel at the ribs and glue foam and ribs together **on the spar tube**, so everything stays straight. Wrap the tube in tape and wax where the outer panels must slide off.
5. Glue in the plywood plates over the booms and at the four wing bolts. Pull a string through the cable channel.
6. Skin: two layers of 100 g cloth on the wing, one on the tail, plus a 25 mm glass strip over the spar line, top and bottom. Wet out, then wipe off all the resin you can. Cure flat, weighted, 24 hours, warm.
7. Cut the ailerons and elevators free after curing. Hinge them on the top surface with strong fabric tape or a peel strip. The gap is 1.5 mm.
8. Lay both outer panels on a flat table and check that they are not twisted. More than 1 degree of twist between left and right makes it roll.

## 4. Body

1. Build the plug (the solid form) from foam blocks, using the card templates in `cad/shop/body_plug/`, one every 50 mm. Fill, sand and wax it.
2. Take a mould in two halves, split along the widest line. Any fibreglass shop knows this step.
3. Lay up three layers of 200 g cloth in each half. Cut out the wing seat, the battery hatch, the four air holes and the camera hole.
4. Assemble the tray and frames F1 to F5 with epoxy. Check that they are square before the glue sets. Glue them into the lower half, then the firewall and the hatch rails, then the upper half.
5. The hatch needs two latches and the wing root cover needs four small screws. **These are not drawn: choose them in the shop.**

## 5. Booms, motors, landing gear

1. Mark the boom tubes with tape at the numbers on sheet 2.
2. Clamp the saddles, motor blocks and tail blocks with coarse sandpaper between block and tube, rough side to the tube. The motor plates must be level with the wing and with each other. Half a degree matters; use a phone level.
3. Bend the two landing gear bars cold round a 10 mm bar, once.
4. Bolt the booms under the wing, slide in the tail tube and tail, then bolt the wing on the body with four M5.

## 6. Electronics

| Autopilot output | Goes to |
| --- | --- |
| 1 and 9 | left and right aileron servo |
| 2 and 10 | left and right elevator servo |
| 3 | cruise motor controller |
| 5, 6, 7, 8 | lift motors: front right, rear left, front left, rear right |

- The two battery packs are joined in parallel. **Connect them only when both show the same voltage, within 0.1 V.** Otherwise one pack dumps into the other.
- Keep the GPS and compass on the tailplane, away from the motor cables.
- Load `params/highland_vtol_v1.param`, then calibrate compass, level, radio, airspeed and battery.
- Do not raise the bank limit (25 degrees) or lower the speeds. In the simulator, steeper turns at lower speed stalled the wing and hit the ground, and it did not recover by itself.

## 7. Check before the first flight

- [ ] Weight 11.4 kg, not above 12
- [ ] Balance: hangs level when lifted **104 mm behind the wing nose**, give or take 8 mm. Slide the batteries to correct it
- [ ] Elevators go **up** when you tilt the nose down by hand in a stabilised mode
- [ ] The aileron on the low wing goes **down** when you roll the aircraft by hand
- [ ] Each lift motor turns the right way, **propellers off**
- [ ] Every screw has a lock nut or thread glue
- [ ] Full-power test with the aircraft tied to the ground, 30 seconds. Motors and controllers warm, not too hot to touch

## 8. First flights, in this order

Permits come first: see SAFETY.md at the top of this repository. Then: open field, nobody within 100 m, wind under 5 m/s, morning air.

1. Hover at 2 m on a long loose rope, 1 minute. Land. Feel every motor.
2. Free hover at 10 m. Autotune in hover mode. Measure the current: the model says about 76 A in total. Above 95 A, stop.
3. First switch to wing flight at 100 m height, straight into the wind, and straight back to hover.
4. Wide circles at 100 m. Then stall tests at 150 m or more, with the lift motors ready to catch it.
5. Only after that: missions, longer range, camera work.
