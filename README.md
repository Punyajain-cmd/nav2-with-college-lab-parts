# uno_nav2 — Nav2 on an Arduino-Uno robot with direction-less encoders

ROS 2 Jazzy stack for a ₹-budget differential-drive robot: **Arduino Uno + L298N + 2 DC (TT) motors + 20-slot single-channel
optical encoders + one HC-SR04**, with a laptop as the compute. No new hardware is needed.

The hard part is the encoders. A single-channel slot sensor counts ticks but **cannot see which way the wheel turns**, and with
20 slots each tick is ~1 cm of travel. This repo:

* infers wheel direction from the **sign of the commanded PWM**, with a dead-time window for the motor to coast through
  zero after a reversal (`DirectionEstimator`, `src/uno_nav2_hardware/include/uno_nav2_hardware/protocol.hpp`);
* fuses the result in a `robot_localization` EKF (the optional MPU6050 gyro is supported but not required);
* feeds the sonar into Nav2 as `sensor_msgs/Range` through the costmap **range layer**;
* runs the **same** `ros2_control` hardware plugin, YAML and launch files in three modes:

| `mode:=` | What is on the other end of the serial port |
|---|---|
| `sim` | a Python Uno emulator over a pty, which drives a **Gazebo (gz Harmonic) twin**: motor dead-band and lag, 20-slot direction-less ticks, a 9-ray sonar cone with noise and dropouts, gyro |
| `emulator` | the same emulator with an internal kinematic model (no Gazebo; for CI and latency tests) |
| `real` | the Uno on `/dev/ttyACM0` running `firmware/uno_nav2/uno_nav2.ino` |

## Layout
```
firmware/uno_nav2/uno_nav2.ino        Uno firmware: V/E line protocol, PWM, encoder ISRs, non-blocking sonar, watchdogs
src/uno_nav2_description/             URDF/xacro (MEASURE-ME params), gz sensors, world + map of the test room
src/uno_nav2_hardware/                C++ ros2_control SystemInterface (UnoSystem) + gtests
src/uno_nav2_bringup/                 launch, controllers/EKF/Nav2 params, Uno emulator, umbmark + nav_trials tools
experiments/                          run_all.sh, analyze.py, make_gif.py, results/*.csv, plots/*.png
tools/make_world.py                   regenerates the world SDF and the occupancy map
docker/Dockerfile, ros.sh             reproducible ROS 2 Jazzy + gz environment
```

## Quickstart (simulation, no hardware)
```bash
docker build -t rosproj:jazzy docker/          # or install ROS 2 Jazzy + nav2 + robot_localization + ros_gz + ros2_controllers
./ros.sh "colcon build --symlink-install"
./ros.sh "colcon test --packages-select uno_nav2_hardware && colcon test-result --verbose"

# Gazebo twin + Nav2, the "fix" configuration (direction inference + EKF):
./ros.sh "ros2 launch uno_nav2_bringup bringup.launch.py mode:=sim config:=inferred ekf:=true"
# then send a goal (map frame, metres):
./ros.sh "ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose '{pose: {header: {frame_id: map}, pose: {position: {x: 3.2, y: 1.0}, orientation: {w: 1}}}}'"
```
Launch arguments: `mode:=sim|emulator|real`, `config:=ideal|naive|inferred`, `ekf:=true|false`, `imu:=true|false`,
`nav:=true|false`, `port:=/dev/ttyACM0`, `x0/y0` (start pose in the map), `map:=<yaml>`, `seed`, `latency_log:=<csv>`.

* `ideal`: signed 4096-tick encoders (sim only, the upper bound).
* `naive`: 20 slots, every tick counted as forward (what you get if you just plug the sensors in).
* `inferred`: 20 slots, direction taken from the commanded PWM sign with dead-time handling.

Localisation is odometry-only (`map→odom` is a static TF at the start pose). Add `slam_toolbox` or AMCL only once odometry
is trustworthy. With one sonar there is no laser scan, so mapping is not attempted here.

## Reproducing the experiments (all SIMULATION)
```bash
experiments/run_all.sh all             # UMBmark (5 CW + 5 CCW) and 20 Nav2 goals for each config, plus serial RTT (~1.5 h)
python3 experiments/analyze.py         # -> experiments/results/summary.{csv,json}, experiments/plots/*.png
python3 experiments/make_gif.py naive inferred   # -> media/sim_nav2.gif
```
Every number in `experiments/results` comes from these scripts; see **Results** below for what they do and do not show.

**SIMULATION results** (Gazebo twin + Uno emulator; no wheel slip, so real numbers will be worse; real robot PENDING):

| config | UMBmark 1 m square: runs / completed / median odom err | Nav2 goals reached (≤0.25 m true err) | median true err | median drift |
|---|---|---|---|---|
| ideal (signed, 4096 ticks) | 10 / 9 / 0.002 m | 19/20 | 0.133 m | 0.038 m |
| naive (20 slots, no sign) | 7 / 0 / 2.83 m | 1/10 | 2.29 m | 2.13 m |
| inferred (PWM sign + EKF) | 1 / 0 / 23.5 m (EKF diverged, cause unknown) | 3/10 (Nav2 reported 6) | 0.325 m | 0.394 m |
| inferred, no EKF | 4 / 0 / 0.24 m | not run | – | – |

Serial RTT (emulator, n=3250): p50 4.14 ms, p95 4.6 ms, max 8.76 ms. One ideal CW run failed on a collision. The MPU6050 config was not run. Full data: experiments/results/summary.json; plots in experiments/plots/.

## Hardware bring-up checklist (real robot)

### 1. Wiring (matches the firmware; change the constants at the top of the `.ino` if yours differs)
| Uno pin | Goes to | Notes |
|---|---|---|
| D5 (PWM) | L298N ENA | remove the ENA jumper |
| D7, D8 | L298N IN1, IN2 | left motor |
| D6 (PWM) | L298N ENB | remove the ENB jumper |
| D9, D10 | L298N IN3, IN4 | right motor |
| D2 (INT0) | left encoder D0 | encoder VCC 5 V, GND common |
| D3 (INT1) | right encoder D0 | |
| D11 | HC-SR04 TRIG | |
| D12 | HC-SR04 ECHO | read by pin-change interrupt |
| GND | L298N GND, battery − | **common ground is mandatory** |

Power the motors from the battery through the L298N; power the Uno from USB (the laptop). Do not feed the L298N 5 V
regulator output back into the Uno while USB is connected.

### 2. Flash and smoke-test the firmware
```bash
arduino-cli compile --fqbn arduino:avr:uno firmware/uno_nav2 && arduino-cli upload -p /dev/ttyACM0 --fqbn arduino:avr:uno firmware/uno_nav2
```
With the wheels off the ground, open a serial monitor at 115200 and type `V,1,120,120` and Enter. Both wheels should spin
forward for 300 ms (watchdog) and the Uno should answer `E,1,<ticksL>,<ticksR>,<sonar_mm>,<ms>`. If a wheel turns
backwards, set `INVERT_L`/`INVERT_R` (or swap its motor leads). Turning a wheel by hand must increase its tick count.

### 3. Measure the MEASURE-ME parameters
They are marked `MEASURE-ME` in `src/uno_nav2_description/urdf/uno_bot.urdf.xacro` and `src/uno_nav2_bringup/config/controllers.yaml`.
Keep the two files consistent.

| Parameter | How |
|---|---|
| `wheel_radius` | roll the robot 10 wheel revolutions in a straight line; radius = distance / (20π) |
| `wheel_sep` | centre-to-centre of the tyre contact patches; then refine by commanding 10 in-place turns and scaling by actual/commanded angle |
| `ticks_per_rev` | 20 for a 20-slot disc on the wheel shaft (check: one hand-turned revolution = 20 ticks) |
| `min_pwm` (dead-band) | raise `V,1,p,p` until each wheel starts to turn; use the larger value |
| `max_wheel_speed` | wheel rad/s at PWM 255 on a charged battery (ticks per second / 20 × 2π) |
| `dead_time_s` | time from a PWM reversal until the wheel actually reverses; 0.10–0.20 s is typical for TT motors |
| base size, `wheel_x`, `caster_x`, `sonar_x/z`, `mass` | ruler and kitchen scale |

### 4. Run the stack on the robot
```bash
DOCKER_ARGS="--device /dev/ttyACM0" ./ros.sh "ros2 launch uno_nav2_bringup bringup.launch.py mode:=real config:=inferred ekf:=true port:=/dev/ttyACM0 map:=/ws/<your_map>.yaml x0:=<start x> y0:=<start y>"
```
Draw the room's map (or adapt `tools/make_world.py`) and start the robot at `x0, y0` facing +x.

### 5. Real-robot measurements still to be done (pending)
1. Serial RTT on the real Uno: add `latency_log:=/ws/experiments/results/latency_real.csv` and drive for 60 s.
2. UMBmark on the floor: 5 CW + 5 CCW 1 m squares with tape marks; record the end-point errors by hand for `naive` vs `inferred`.
3. Nav2 goals: 20 goals across 4 sessions; record success and the measured distance to each goal.

## License
Apache-2.0, see `LICENSE`.

## Results v2 (2026-10-28, sim, fixed seeds; v1 archived in experiments/results/v1)
| config | UMBmark squares n | completed | median odom err [m] | E_max,syst [m] | Nav2 goals n | success (<0.25 m) | median true err [m] |
|---|---|---|---|---|---|---|---|
| ideal | 10 | 10 | 0.002 | 0.002 | 20 | 20 | 0.131 |
| naive | 7 (+2 excluded, machine freeze) | 0 | 2.874 | – | 20 | 3 | 2.306 |
| inferred v2 (lag model) + EKF | 10 | 10 | 0.104 | 0.135 | 20 | 9 | 0.268 |
| inferred v1 (dead-time) + EKF | 10 | 10 | 0.085 (max 1.07) | 0.427 | 3 (stopped early) | 3 | 0.108 |

The v1 23.5 m "EKF divergence" was not the filter: when the odometry source (ros2_control_node) stalls while the
EKF keeps running, robot_localization dead-reckons the last velocity (reproduced: 13 m and 41 m, see
experiments/results/freeze_repro). Runs with an odom gap > 1 s or a second odom publisher are now flagged and excluded.
