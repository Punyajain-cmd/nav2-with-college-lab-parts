# ROSCon India 2026 — Final Proposal

**Title:** Navigation under Partial Proprioception: Closing the loop when sensing is incomplete
**Length:** 20 min

## Summary (public)
Most Indian college labs have an Arduino Uno, an L298N, an HC-SR04 and 20-slot encoders. Can they run Nav2? We bring up ros2_control, an EKF and Nav2 on exactly these parts, with ₹0 of new hardware. Direction-less encoders reach 3 of 20 simulated goals. Nav2 reports success while the robot misses by 0.25 m or more. A stalled driver makes the EKF drift 13–41 m. We show the fixes (a PWM motor-lag direction model and stall detection), measured sim and real results, and an open repo with a bring-up checklist that student teams can use the next day.

*(98 words)*

## Outline & Goals
**Audience:** students, college robotics clubs (Robocon, e-Yantra, Inter-IIT style teams), educators and low-budget startups who own hobby parts and want to move from Arduino sketches to ROS 2 navigation. Assumes basic ROS 2 knowledge.

**Outline (20 min):**
1. **The ₹0 robot (2 min):** Uno, L298N, two DC motors, 20-slot optical encoders and one HC-SR04, with a laptop as the brain. These are parts most Indian labs already have, and no new hardware is bought.
2. **Bring-up that works the same in sim and real (4 min):** a laptop-side ros2_control SystemInterface talks to the Uno over a plain-text serial protocol with a 300 ms watchdog. diff_drive_controller runs unchanged. A pty Uno emulator lets the Gazebo twin run the same plugin, YAML and launch files, so most debugging happens before the hardware is touched.
3. **Failure story 1 – encoders with no direction (4 min):** 20-slot encoders can't tell forward from reverse. In simulation, with 20 Nav2 goals per condition and fixed seeds:
   - ideal encoders reached 20/20 goals;
   - direction-less encoders reached 3/20;
   - taking the wheel sign from a PWM motor-lag model, plus the EKF, reached 9/20.
   "Reached" means the true position ended within 0.25 m of the goal.
4. **Failure story 2 – Nav2 lies, EKF drifts (4 min):**
   - *Nav2 lies:* Nav2 reported SUCCEEDED on all 20 goals with the fix, but only 9 were truly within 0.25 m. Lesson: Nav2's success is checked against its own pose estimate, not the true position.
   - *EKF drifts:* a run that was off by 23.5 m turned out to be a stall in the odometry source, not a filter bug. robot_localization keeps moving at the last known velocity, and we reproduced 13 m and 41 m of drift. Fix: watch the odom stream for gaps and use a separate ROS domain per experiment.
5. **Sim vs real (4 min):** the same UMBmark squares and the same 20-goal protocol on the real robot, shown next to the sim numbers. *(Real-robot results are pending; they will be measured before the talk.)*
6. **Takeaways (2 min):** a bring-up checklist, a BOM of hobby parts, and the open repo (firmware, ros2_control plugin, emulator, Nav2/EKF configs and test scripts).

**Attendees will learn:**
- How to write a ros2_control hardware interface for a plain Arduino, without micro-ROS.
- How to test that interface against an emulator before touching hardware.
- How to measure navigation honestly: compare against ground truth instead of trusting Nav2's success flag, and use UMBmark for odometry.
- How to spot EKF stall drift.
- How to get usable odometry from direction-less encoders.

**Open-source deliverables:** the GitHub repo (URDF, Uno firmware, UnoSystem plugin, Uno emulator, Gazebo world, Nav2/EKF parameters, the UMBmark and Nav2 trial scripts, analysis and plots), a bring-up checklist and a BOM.

## BOM (parts most college labs already have)
Arduino Uno, L298N motor driver, 2× DC gear motors with wheels, 2× 20-slot optical encoder modules, HC-SR04, a battery pack, a chassis, a laptop running ROS 2 Jazzy (Docker). New spend: ₹0. Optional extras: an MPU6050 for yaw, and a phone camera for ground truth. *(Prices will be listed in the repo once checked; they are not quoted here.)*

## Reviewer-criteria check
| Criterion | Evidence in this proposal |
|---|---|
| **Practical** | Open repo, plus a bring-up checklist and a BOM of hobby parts. One launch file runs sim, emulator or real. The serial protocol and watchdog can be reused, and the test scripts produce reproducible numbers with fixed seeds. |
| **Interesting** | Real failures with measured numbers: direction-less encoders reach 3/20 goals; Nav2 reports success on 20/20 while only 9/20 are truly within 0.25 m; EKF stall drift reproduced at 13 m and 41 m; the sim-vs-real gap. |
| **Valuable to the local community** | Built from parts already in most Indian college labs, with ₹0 of new spend, for Robocon, e-Yantra and Inter-IIT teams, clubs and low-budget startups. It lowers the barrier to ros2_control and Nav2 without a lidar, quadrature encoders or an SBC. |

## Plan
- Oct 30 – Nov 1: real-robot bring-up, plus UMBmark squares and the 20-goal trials on hardware
- Nov 2–7: publish the repo, checklist and BOM; record a robot photo/GIF; fill in the real-robot numbers
- **Nov 8: submit the form** (the user submits)
- Nov 9 – Dec 1: tuning (to improve on 9/20), an optional IMU run, building the talk and a backup video, rehearsal
- **Dec 2–4: ROSCon India**

## Remaining risks to selection
- Real-robot numbers are still pending. Reviewers may weigh a sim-only result lower, so real numbers and a photo/GIF should be in place before submission.
- The fixed configuration reaches only 9/20 goals. We present this honestly as a lesson, but it may read as unfinished.
- The repo isn't public yet. A public link at submission makes the "practical" claim much stronger.
- Overlap with general Nav2 tutorial talks. Keep the emphasis on the failure stories and the low-cost Indian-lab angle.
- Live-demo risk at the venue. Use a pre-recorded video as the backup.
