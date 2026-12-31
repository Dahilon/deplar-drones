# Deplar open drones

Three camera drone designs, open to download, check, change and build on: CAD, flight models, simulator flights, settings, parts lists and a plain list of what is still wrong with each.

> **These are computer models. None of them has been built or flown.** Read [SAFETY.md](SAFETY.md) before you make anything.

[Deplar Industries](https://deplarindustries.com) is a defense technology company founded in Ethiopia. These three are plain camera aircraft. We design for places that are high, hot and far from a parts shop, and we publish them so that students, workshops and engineers anywhere can learn from them and improve them.

## The designs

<!-- designs -->
### [Highland VTOL](highland-vtol/README.md)

[![Highland VTOL, computer render](highland-vtol/renders/hero.jpg)](highland-vtol/README.md)

A 2.6 m camera and survey aircraft with four lift motors and one pusher, designed for thin highland air and an ordinary workshop.

| 50 min | 68 km | 11.4 kg | 3 of 3 |
| --- | --- | --- | --- |
| flight time at 2,400 m; plan on 38 | distance; plan on 51 | take-off weight | simulator flights ended well |

Status: Computer model. Never built, never flown.

### [Guardian](guardian/README.md)

[![Guardian, computer render](guardian/renders/hero.jpg)](guardian/README.md)

A smaller, smoother tail-sitter with a molded shell, pusher propellers and a tilting nose camera.

| 1.39 kg | 24 min | 95 km/h | 23 of 38 |
| --- | --- | --- | --- |
| take-off weight, Li-ion pack | hover at sea level, Li-ion | speed limit, Li-ion pack; 104 with LiPo | simulator flights ended well |

Status: Computer model. Never built, never flown.

### [Tail-sitter T1](tail-sitter-t1/README.md)

[![Tail-sitter T1, computer render](tail-sitter-t1/renders/hero.jpg)](tail-sitter-t1/README.md)

A 3D-printed drone that stands on its tail, takes off straight up and flies forward on four short wings.

| 2.58 kg | 25 min | 21 min | 22 parts |
| --- | --- | --- | --- |
| take-off weight, with a 250 g sensor | hover at sea level | hover at 3,500 m on a hot day | printed, all fit a 220 mm bed |

Status: Computer model. Never built, never flown.
<!-- /designs -->

## Try it

You need Python 3.12 and git. On Linux, macOS or Windows:

```
git clone https://github.com/Dahilon/deplar-drones.git
cd deplar-drones
python3.12 -m venv .venv
.venv/bin/pip install -r requirements.txt
.venv/bin/python run.py check
```

(On Windows the last two start with `.venv\Scripts\` instead of `.venv/bin/`.)

`check` rebuilds the Highland VTOL from its source, reruns the flight models of all three designs and compares every number with the published ones. It takes a few minutes.

| Command | What it does | Needs |
| --- | --- | --- |
| `run.py check` | Rebuild, rerun, compare | Python only |
| `run.py cad highland-vtol` | Build all 132 parts, export STEP, STL and workshop files | Python only |
| `run.py study [design]` | Flight time, speed, balance, strength | Python only |
| `run.py fly <design>` | Fly it in the ArduPilot simulator | [ArduPlane 4.7.3 SITL](https://ardupilot.org/dev/docs/building-setup-linux.html), Linux |
| `run.py render <design>` | Remake the pictures | [Blender](https://www.blender.org) 4.2 or newer |
| `run.py docs` | Refill the tables here and rebuild the web pages | Python only |

The two tail-sitters are drawn in Autodesk Fusion. Their STEP files open in any CAD program; to rebuild them from the script you need Fusion (steps in each README).

## What is in each folder

```
<design>/
  README.md     purpose, specs, pictures, how to run it, known issues, roadmap
  parts.csv     every part to buy or make
  cad/          STEP, print and cutting files, and the source that made them
  sim/          flight model, studies, simulator flights and their results
  params/       ArduPilot settings (tuned in the simulator only)
  docs/         extra documents for that design
  renders/      pictures
```

## Help us

The best thing you can give is a measurement: a printed part on a scale, a motor on a thrust stand, a wing section bent until it breaks. See [CONTRIBUTING.md](CONTRIBUTING.md) and our [code of conduct](CODE_OF_CONDUCT.md).

## Licences

Hardware: CERN-OHL-S-2.0. Code: Apache-2.0. Documents and pictures: CC BY 4.0. Details and reasons in [LICENSE.md](LICENSE.md).
