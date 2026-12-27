# CAD

Fabrication model for the college-lab robot. It is **not** a laser scan of one particular print. Dimensions that have been measured on the built robot are called out; the rest are the same nominals as `uno_bot.urdf.xacro`.

| | |
|---|---|
| Units | millimetres |
| Frame | REP-103: +X forward, +Y left, +Z up, origin at `base_link` |
| Editable source | [`uno_bot.scad`](uno_bot.scad) |
| Meshes | [`stl/`](stl) written by [`export_stl.py`](export_stl.py) |
| Wheel diameter | **73 mm measured** |
| Track | **112.5 mm measured**, centre to centre of the contact patches |

## Parts

| File | What to do with it |
|---|---|
| `stl/base_plate.stl` | 200 × 150 × 4 mm plate. Motor pockets and the caster hole are in the OpenSCAD `base` part; the STL is the solid plate (a slicer can drill the holes from the drawing below). |
| `stl/sonar_plate.stl` | 3 × 46 × 22 mm front plate for the HC-SR04. Open the two 16.4 mm bores in OpenSCAD (`part="sonar"`) before printing if you need the eyes. |
| `stl/encoder_disc_20.stl` | 20-tooth disc, 32 mm diameter, 1.6 mm thick, 4.4 mm bore. One revolution through the IR sensor must count **20** rising edges. |
| `stl/wheel_reference.stl` | Reference solid of the measured tyre (Ø73 × 26). Buy the tyre; do not expect this STL to be rubber. |
| `stl/caster_reference.stl` | 24 mm tall stand-in for a 12 mm radius ball. Buy a caster. |

Regenerate the STL files:

```bash
python hardware/cad/export_stl.py
```

Or, with OpenSCAD, for the boolean version (pockets and sonar bores):

```bash
openscad -o hardware/cad/stl/base_plate.stl -D 'part="base"' hardware/cad/uno_bot.scad
openscad -o hardware/cad/stl/sonar_plate.stl -D 'part="sonar"' hardware/cad/uno_bot.scad
openscad -o hardware/cad/stl/encoder_disc_20.stl -D 'part="disc"' hardware/cad/uno_bot.scad
```

## Why the URDF does not load these meshes

Gazebo uses sphere collisions on the wheels. A cylinder contacts on the inner edge and shortens the track by about the tyre width, which silently breaks the measured 112.5 mm. Keep `uno_bot.urdf.xacro` as the simulation model. Use this folder to print and to check a new chassis against the same numbers.

Top view with the measured dimensions: [`../drawings/top_view.svg`](../drawings/top_view.svg).
