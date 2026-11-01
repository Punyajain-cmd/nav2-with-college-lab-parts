# Contributing

Issues and pull requests are welcome, especially results from **your** robot built from the same hobby parts.

* Build and test in the provided container: `./ros.sh "colcon build --symlink-install && colcon test && colcon test-result --verbose"`.
* Keep the URDF and `controllers.yaml` geometry consistent; mark unmeasured values `MEASURE-ME`.
* Results go in `experiments/results/` and must come from the scripts in `experiments/` (no hand-entered numbers).
  Say clearly whether a number is from SIMULATION or the real robot.
* If you change the firmware pins, update the wiring table in `README.md`.
* By contributing you agree that your work is licensed under Apache-2.0.
