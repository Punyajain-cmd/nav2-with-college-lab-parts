# Technical note

**Navigation under Partial Proprioception** — closing the loop when sensing is incomplete.

ROS 2 Jazzy, `ros2_control` and Nav2 on an Arduino Uno, an L298N, two TT motors, two 20-slot single-channel encoders and one HC-SR04. The laptop is the computer. No lidar, no quadrature encoder, no onboard SBC.

This note describes the graph that is actually in the repository. Simulation numbers come from `experiments/results/summary.json` (tag `sim-results-v2`). Real-robot goal counts have not been measured.

Repository: <https://github.com/Punyajain-cmd/nav2-with-college-lab-parts>

## 1. What is partial

A single-channel slot sensor emits the same pulse train forward and backward. The firmware therefore publishes a tick count that only increases. With 20 slots and the measured wheel radius 0.0365 m, one tick is

```
2 π × 0.0365 / 20 ≈ 11.5 mm
```

and 18° of wheel rotation. At the Nav2 cruise speed of 0.15 m/s that is about 13 ticks/s, so a 50 Hz read often sees zero or one tick. Velocity is a coarse, filtered quantity. Direction has to be inferred, or every tick is counted forward and the odometry walks off.

## 2. Packages

| Package | Type | Job |
|---|---|---|
| `uno_nav2_hardware` | `ament_cmake` | `hardware_interface::SystemInterface` plugin `uno_nav2_hardware/UnoSystem` |
| `uno_nav2_description` | `ament_cmake` | URDF/xacro, Gazebo world, occupancy map |
| `uno_nav2_bringup` | `ament_python` | One launch file, controller/EKF/Nav2 YAML, Uno emulator, UMBmark and Nav2 trial nodes |

Firmware is not a ROS package. It is `firmware/uno_nav2/uno_nav2.ino`, Apache-2.0, same line protocol as the plugin and the emulator.

## 3. Process graph

`bringup.launch.py` is the only launch file. `mode` changes who sits on the serial port. `config` changes how ticks become wheel position. The controllers, the EKF YAML and the Nav2 YAML do not change between simulation and the robot.

```
                        mode:=sim                         mode:=real
                        Gazebo Harmonic                   Arduino Uno
                        room.sdf + ros_gz                 uno_nav2.ino
                              |                                |
                        uno_emulator (pty)                     |  USB 115200
                              |                                |
                              +---- V,/E, lines ---- UnoSystem (ros2_control)
                                                          |  position, velocity, range
                                              controller_manager @ 50 Hz
                                                 joint_state_broadcaster
                                                 diff_drive_controller
                                                 range_sensor_broadcaster
                                                          |
                                    ekf_node (robot_localization)   if ekf:=true
                                    publishes odom -> base_link and /odometry/filtered
                                                          |
                                    map -> odom is a static transform at (x0, y0)
                                                          |
                                    Nav2: map_server, planner (NavFn),
                                    controller (regulated pure pursuit),
                                    behavior_server, bt_navigator
```

Bring-up delays in the launch file: controllers start after 4 s in `sim` (1 s otherwise) so the pty exists; Nav2 starts after 8 s in `sim` (4 s otherwise).

### Launch arguments

| Argument | Values | Effect |
|---|---|---|
| `mode` | `sim`, `emulator`, `real` | Gazebo twin, kinematic emulator, or `/dev/ttyACM0` |
| `config` | `ideal`, `naive`, `inferred`, `inferred_v1` | Encoder model, below |
| `ekf` | `true` / `false` | `ekf_node` owns `odom→base_link`; `diff_drive_controller` `enable_odom_tf` is forced off |
| `imu` | `true` / `false` | `ekf_imu.yaml` instead of `ekf.yaml`. Gyro is optional and not fitted by default |
| `nav` | `true` / `false` | Start Nav2 |
| `port` | `/dev/ttyACM0` | Ignored unless `mode:=real` |
| `x0`, `y0` | metres | Spawn and the static `map→odom` |
| `map` | yaml path | Empty uses the bundled 5 × 4 m room |
| `seed` | int | Emulator RNG (sonar noise and dropouts) |
| `latency_log` | csv path | UnoSystem writes `t_s,seq,rtt_ms` |

`config` mapping inside the launch file:

| config | signed | ticks/rev | direction inference | model | EKF in `experiments/run_all.sh` |
|---|---|---|---|---|---|
| `ideal` | yes | 4096 | no | — | off |
| `naive` | no | 20 | no | — | off |
| `inferred` | no | 20 | yes | motor lag (v2) | on |
| `inferred_v1` | no | 20 | yes | fixed dead-time | on |

`ideal` exists only in simulation. The real encoders are not quadrature.

## 4. Serial protocol

One exchange per 50 Hz `ros2_control` cycle. Shared by the `.ino`, `protocol.hpp` and `uno_emulator.py`.

```
PC  -> Uno :  V,<seq>,<pwmL>,<pwmR>\n          pwm in [-255, 255]
Uno -> PC  :  E,<seq>,<ticksL>,<ticksR>,<sonar_mm>,<ms>\n
```

- `seq` is echoed so UnoSystem can time the round trip. The send timestamp is stored in a 256-slot table.
- Ticks are cumulative. On the real robot and in `slots20` mode they only increase. `ideal` mode sends a signed 4096-count position (the parser accepts a negative field; the firmware never produces one).
- `sonar_mm = 0` means no echo or timeout, and the plugin publishes `+Inf` on the range state interface so the costmap can clear.
- Both ends stop the motors if no valid `V` line arrives for **300 ms**.
- The sketch also arms the AVR watchdog at 1 s.

Opening the port resets a Uno. `startup_delay_s` is 2.0 only in `mode:=real`, then the plugin flushes the port.

Velocity command to PWM, open loop:

```
pwm = 0                         if |ω| < 1e-3
|pwm| = min_pwm + (255 - min_pwm) * |ω| / max_wheel_speed
```

Defaults: `min_pwm = 60` (still to measure on the bench), `max_wheel_speed = 15` rad/s (still to measure). Sign of PWM is the sign of ω.

## 5. ros2_control

`UnoSystem` exports, for `left_wheel_joint` and `right_wheel_joint`:

- command `velocity`
- state `position`, `velocity`

and, if the URDF has a sensor, state `range` on `sonar`.

`read()` turns the tick delta into a wheel increment. Three branches:

1. `encoder_signed` — delta × 2π / ticks_per_rev. Upper bound used by `config:=ideal`.
2. `direction_inference` — `|delta|` × 2π / N × estimated sign.
3. otherwise — `|delta|` × 2π / N, always forward. This is `config:=naive`.

Velocity is a first-order blend `0.7 v + 0.3 Δθ/Δt` because a 20-slot stream is mostly zeros. `diff_drive_controller` then averages ten cycles (`velocity_rolling_window_size: 10`, 0.2 s).

The plugin is registered in `uno_nav2_hardware.xml` and selected from the URDF:

```xml
<plugin>uno_nav2_hardware/UnoSystem</plugin>
```

`controller_manager` runs at 50 Hz with `joint_state_broadcaster`, `diff_drive_controller` and `range_sensor_broadcaster`. Geometry in `controllers.yaml` must match the URDF: wheel radius **0.0365 m**, separation **0.1125 m**. Odometry pose covariance is deliberately large (`0.01` m² on x/y, `0.05` rad² on yaw) so the EKF does not treat these encoders as a lidar.

`diff_drive_controller` on Jazzy subscribes to `geometry_msgs/TwistStamped` (`enable_stamped_cmd_vel: true` on the Nav2 side). Limits: ±0.30 m/s, ±2.0 rad/s.

## 6. Direction

### v1 — `DirectionEstimator` (`config:=inferred_v1`)

After a commanded sign change, keep the old sign until either no tick has arrived for `stop_timeout_s` (default 0.25 s) or `dead_time_s` (default 0.15 s) has elapsed. A short reversal from the pure-pursuit heading loop flips the sign on the timer while the wheel is still coasting the old way, so those ticks are integrated backwards.

### v2 — `LagDirectionEstimator` (`config:=inferred`, the default fix)

Each wheel has a predicted speed driven by the commanded PWM through the same dead-band and first-order lag the emulator uses:

```
target = 0                                   if |pwm| < min_pwm
target = sign(pwm) * (|pwm| - min_pwm) / (255 - min_pwm)
w     += (target - w) * min(1, dt / tau)     tau default 0.12 s
```

Ticks take the sign of `w`. Below `|w| = 0.02` the last non-zero sign is held, which covers coasting and the dead-band. `tau` and `min_pwm` are marked MEASURE-ME; the published simulation used the defaults above and an earlier nominal geometry (65 mm wheels, 140 mm track). A rerun with 73 mm / 112.5 mm will move the numbers slightly.

The diagram of this model in the talk is an illustration of the rule, not a measured step response.

## 7. Localisation

There is no AMCL and no `slam_toolbox` in the default launch. One sonar is not a laser scan, and the odometry is not yet good enough to build a map on.

- `map → odom` is static, published at the start pose `x0, y0`.
- If `ekf:=true`, `robot_localization` `ekf_node` runs at 30 Hz, `two_d_mode`, world frame `odom`, and publishes `odom → base_link` plus `/odometry/filtered`.
- The EKF fuses wheel odometry **twist only** (`vx, vy, vyaw`), not the pose. `vy` from diff-drive is 0, which is the non-holonomic constraint.
- Nav2 is told `odom_topic: /odometry/filtered` when the EKF is on, otherwise `/diff_drive_controller/odom`.

`ekf_imu.yaml` adds `/imu` yaw rate. The emulator republishes Gazebo's IMU on `/imu` with a small z variance. The default robot has no MPU6050.

### Stall

If `ros2_control_node` stops publishing while `ekf_node` keeps spinning, `robot_localization` dead-reckons the last twist. A reproduced controller stall of 120 s and 60 s gave about **13 m** and **41 m** of odometry error (`experiments/results/freeze_repro/`). A whole-machine freeze of 120 s, where every process stops together, gave about **1.4 m**. An odometry gap over 1 s, or a second publisher on `/diff_drive_controller/odom`, is excluded by `experiments/analyze.py`. `run_all.sh` takes a file lock and gives each run its own `ROS_DOMAIN_ID` and `GZ_PARTITION` so two containers cannot share `/tf` and the Gazebo wheel topics.

## 8. Nav2

`nav2_params.yaml` assumes a slow robot and a single ultrasound cone.

| Piece | Setting |
|---|---|
| Planner | `nav2_navfn_planner/NavfnPlanner`, A*, tolerance 0.2 m, unknown cells forbidden |
| Controller | Regulated pure pursuit, 10 Hz, desired 0.15 m/s, lookahead 0.35 m, `use_rotate_to_heading`, no reverse |
| Goal | xy 0.12 m, yaw unconstrained (`3.14` rad) |
| Progress | 0.15 m inside 15 s |
| Local costmap | 3 × 3 m rolling, frame `odom`, 0.05 m, robot radius 0.12 m |
| Global costmap | static map + range + inflation, frame `map` |
| Range layer | `/range_sensor_broadcaster/range`, `ULTRASOUND`, `clear_on_max_reading` |
| Inflation | radius 0.25 m |
| Behaviours | spin, backup, wait. `cmd_vel` remapped to `/diff_drive_controller/cmd_vel` |

The range broadcaster fills `sensor_msgs/Range` from the hardware `range` state: field of view 0.26 rad, range 0.02–4.0 m. In Gazebo the "sonar" is a 9-ray fan of ±7.5°, 16 Hz; the emulator keeps the minimum finite ray, adds Gaussian noise (5 mm + 1% of range) and drops 5% of pings.

Map and world are generated together by `tools/make_world.py`: interior 5.0 × 4.0 m, resolution 0.05 m, origin `[-0.2, -0.2]`, five boxes. World frame and map frame are the same, which is why ground truth from `/uno/ground_truth` can be compared with `map → base_link` without an extra transform. Gazebo step is 2 ms, real-time factor 1. The launch does **not** set `use_sim_time`; the plugin and the emulator stamp with wall time, and the experiments were run that way.

## 9. Emulator

`uno_emulator` opens a pty and symlinks it to `/tmp/uno_nav2` (or `link:=`). `UnoSystem` opens that path exactly as it opens `/dev/ttyACM0`.

| `backend` | Motion | Sensors |
|---|---|---|
| `gz` (`mode:=sim`) | Publishes wheel speed on `/uno/left_cmd`, `/uno/right_cmd`. Gazebo `JointController` integrates it. Joint angles come back on `/uno/joint_states` | Sonar rays, IMU, ground-truth odometry bridged by `ros_gz_bridge` |
| `internal` (`mode:=emulator`) | Unicycle inside a 5 × 4 m empty room | Three wall rays. Used for CI and the latency log |

Motor model per wheel: dead-band 60 PWM, `tau` 0.12 s, `max_wheel_speed` 15 rad/s, gains 1.00 and 0.95 so the sides do not match. `slots20` integrates absolute angle into a direction-less count. The 300 ms watchdog zeros PWM. Replies are delayed by the 115200 baud byte time plus 1 ms of pretend Uno work, which is why the measured RTT is a few milliseconds rather than zero.

## 10. Frames and topics you will actually see

| Topic / TF | Type | Who |
|---|---|---|
| `/diff_drive_controller/cmd_vel` | `TwistStamped` | Nav2 controller and behaviour server |
| `/diff_drive_controller/odom` | `Odometry` | diff-drive, in the `odom` frame |
| `/odometry/filtered` | `Odometry` | EKF, when enabled |
| `/range_sensor_broadcaster/range` | `Range` | sonar |
| `/joint_states` | `JointState` | joint state broadcaster |
| `map → odom` | static TF | launch, at `x0,y0` |
| `odom → base_link` | TF | EKF, or diff-drive if `ekf:=false` |
| `/uno/ground_truth` | `Odometry` | Gazebo only. Not present on the real robot |
| `/navigate_to_pose` | `NavigateToPose` action | `bt_navigator` |

`base_footprint` is fixed to `base_link` at the identity. Wheel joints are continuous, axis +Y, axle 30 mm ahead of the chassis centre. Sonar link is 100 mm forward and 60 mm up (MEASURE-ME).

## 11. Run it

Simulation, no hardware, from a built `rosproj:jazzy` image (`docker/Dockerfile`, `./ros.sh`):

```bash
docker build -t rosproj:jazzy docker/
./ros.sh "colcon build --symlink-install"
./ros.sh "ros2 launch uno_nav2_bringup bringup.launch.py mode:=sim config:=inferred ekf:=true"
```

A goal in the map frame, metres:

```bash
./ros.sh "ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: map}, pose: {position: {x: 3.2, y: 1.0}, orientation: {w: 1.0}}}}'"
```

On the robot, after the wiring smoke test in the README:

```bash
DOCKER_ARGS="--device /dev/ttyACM0" ./ros.sh \
  "ros2 launch uno_nav2_bringup bringup.launch.py mode:=real config:=inferred ekf:=true \
   port:=/dev/ttyACM0 x0:=1.0 y0:=1.0"
```

The real robot still needs a map yaml of the room you taped out, and a start pose that matches where you put the chassis. Do not copy a simulation success rate onto that run.

Unit checks that do not need Gazebo:

```bash
./ros.sh "colcon test --packages-select uno_nav2_hardware && colcon test-result --verbose"
```

`test_protocol.cpp` covers the line codec, the PWM map, and both direction estimators. `test_emulator.py` checks that reverse PWM still increases the tick count, that a stopped wheel does not tick, and that PWM 40 (under the dead-band) does not move.

## 12. Experiments (simulation only)

`experiments/run_all.sh` runs, per config, five clockwise and five counter-clockwise 1 m UMBmark squares closed on the robot's own odometry, then four sessions of five `NavigateToPose` goals. Ground truth is `/uno/ground_truth`. A trial counts as reached only when Nav2 reports `SUCCEEDED` **and** the true position is inside 0.25 m. Analysis drops any row whose odometry gap exceeds 1 s or whose domain had a second odometry publisher.

Geometry of the logged runs: nominal 65 mm wheels and 140 mm track, fixed seeds, **no wheel slip**. Current defaults are the measured 73 mm and 112.5 mm.

| config | UMBmark n (completed) | median odom error | E_max,syst | Nav2 n | truly < 0.25 m | Nav2 said SUCCEEDED | median true error |
|---|---|---|---|---|---|---|---|
| ideal, signed 4096 | 10 (10) | 0.002 m | 0.002 m | 20 | 20 | 20 | 0.131 m |
| naive, 20-slot, no sign | 7 (0); 2 squares excluded for a machine freeze | 2.874 m | — | 20 | 3 | 3 | 2.306 m |
| inferred v2 + EKF | 10 (10) | 0.104 m | 0.135 m | 20 | 9 | 20 | 0.268 m |
| inferred v1 + EKF | 10 (10) | 0.085 m (max 1.071 m) | 0.427 m | 3, stopped early | 3 | 3 | 0.108 m |

Naive Nav2 statuses in the csv: 3 `SUCCEEDED`, 14 `ABORTED`, 3 `TIMEOUT`. With the v2 fix, Nav2 reported `SUCCEEDED` on all 20 goals. The true-success split across the five goals of a session (4 sessions) is 3, 2, 2, 2, 0. Median drift `|true − believed|` grows from about 0.06 m on the first goal to about 0.24 m on the fifth. There is no relocalisation between goals, so error accumulates, and one sonar never corrects the pose.

Serial round trip against the pty emulator, n = 3250 over ~65 s: mean 4.18 ms, p50 4.14 ms, p95 4.6 ms, p99 4.9 ms, max 8.76 ms. The 50 Hz period is 20 ms, so the link is not the bottleneck in simulation. The same log on a real Uno is still to be taken (`latency_log:=...`).

Phone-video checks of the real chassis (not a Nav2 run, configuration not recorded) are approximate: about 3.6% of distance as peak sideways drift and about +6° of heading over one overhead pass, heading good to roughly ±2°. They are not in `summary.json` and must not be quoted as odometry error in metres.

## 13. What not to claim

- Do not quote a real-robot Nav2 score, a real UMBmark metre error, or a real serial RTT. They have not been measured with this stack.
- Do not say a driving clip used `config:=inferred` unless that launch was the one that moved the robot.
- Do not treat Nav2 `SUCCEEDED` as the ground truth. The v2 row is the counterexample: 20 reported, 9 true.
- Do not add AMCL until the odometry is the thing you trust. The launch leaves `map→odom` fixed for that reason.
- Wheel slip is absent in Gazebo. Expect the floor to be worse.

## 14. Files worth opening first

| Question | File |
|---|---|
| How do I start it? | `src/uno_nav2_bringup/launch/bringup.launch.py` |
| How is a tick signed? | `src/uno_nav2_hardware/include/uno_nav2_hardware/protocol.hpp` |
| What does the Uno do? | `firmware/uno_nav2/uno_nav2.ino` |
| What does Nav2 believe? | `src/uno_nav2_bringup/config/nav2_params.yaml` |
| What are the parts? | `hardware/BOM.md` |
| What are the dimensions? | `hardware/cad/uno_bot.scad` and the URDF |
