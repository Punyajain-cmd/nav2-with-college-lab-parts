# Bill of materials

**Navigation under Partial Proprioception.** Differential-drive robot for ROS 2 Jazzy, `ros2_control` and Nav2. New spend is **₹0** when a college lab already has these parts. The table is the same list as [`BOM.csv`](BOM.csv).

Indicative rupee figures are **hobby-shop ranges, not a quotation**. Check the price before you buy a replacement. They are not part of the experimental results.

| Qty | Part | Role | Lab status | Indicative ₹ each |
|---|---|---|---|---|
| 1 | Arduino Uno R3 or clone | PWM, encoder ISRs, sonar, 115200 serial | typical lab drawer | 450 |
| 1 | L298N module | Drives two TT motors. Remove ENA and ENB jumpers | typical lab drawer | 100 |
| 2 | TT gear motor | Left and right drive | typical lab drawer | 120 |
| 2 | Wheel, 73 mm diameter | Measured tyre diameter → URDF radius 0.0365 m | often with the motor | — |
| 2 | 20-slot disc + IR slot sensor | Ticks only. No direction channel | typical lab drawer | 40 |
| 1 | HC-SR04 | One forward range | typical lab drawer | 60 |
| 1 | Ball caster | Third support | typical lab drawer | 30 |
| 2 | Battery holder | Motor supply through the L298N | typical lab drawer | 40 |
| 1 | Chassis | Print [`cad/stl/`](cad/stl) or use the plates you already have | print | ~80 filament |
| 1 | Jumper set + USB-A to USB-B | Signals, and USB power/serial for the Uno | typical lab drawer | 50 + 50 |
| 1 | Laptop | ROS 2 Jazzy (see `docker/`) | typical lab | — |
| 0–1 | MPU6050 | Optional yaw. Not on the default robot | optional | 150 |

Wheel separation used in the URDF and in `controllers.yaml` is the **measured 112.5 mm**. If you reprint the chassis, measure again and change both files together.

## What this BOM does not include

- A lidar, quadrature encoders, or an onboard computer. Those are what Nav2 tutorials usually assume, and this project is the case where you do not have them.
- A claimed real-robot navigation score. Simulation numbers are in [`docs/TECHNICAL.md`](../docs/TECHNICAL.md). Hardware goal counts are still to be measured.

## Related

- Pinout: [`WIRING.md`](WIRING.md)
- Models: [`cad/README.md`](cad/README.md)
- Photographs of the built robot: [`photos/README.md`](photos/README.md)
