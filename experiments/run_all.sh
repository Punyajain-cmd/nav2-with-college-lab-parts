#!/usr/bin/env bash
# Runs every SIMULATION experiment in fresh containers. Usage: experiments/run_all.sh [umb|nav|lat|all] [configs...]
set -u; cd "$(dirname "$0")/.."
WHAT=${1:-all}; shift || true
CONFIGS=${*:-"ideal naive inferred inferred_v1"}
R=${R:-/ws/experiments/results}
GOALS=("[3.2,1.0,4.4,2.2,3.0,3.4,0.6,2.4,1.0,1.0]" "[2.0,2.6,4.5,3.6,4.4,0.5,2.2,0.5,1.0,1.0]"
       "[0.5,3.5,2.6,3.4,4.5,2.0,3.2,0.5,1.0,1.0]" "[2.0,1.2,3.3,2.5,1.0,2.4,0.5,0.5,1.0,1.0]")
args() { case $1 in ideal) echo "config:=ideal ekf:=false";; naive) echo "config:=naive ekf:=false";;
         inferred) echo "config:=inferred ekf:=true";; inferred_v1) echo "config:=inferred_v1 ekf:=true";; inferred_noekf) echo "config:=inferred ekf:=false";; inferred_imu) echo "config:=inferred ekf:=true imu:=true";; esac; }
# One experiment at a time, each in its own ROS domain + Gazebo partition: two overlapping runs on the same
# domain/partition (e.g. an interrupted session still running) share /diff_drive_controller/odom, /tf and the gz
# wheel topics, which corrupts both runs. This is the most likely cause of the v1 23.5 m "EKF divergence".
exec 9>/tmp/roscon_exp.lock; flock -n 9 || { echo "another experiment is running"; exit 1; }
RUN_ID=0
run() { # $1 launch args, $2 delay, $3 command
  sudo docker rm -f roscon_exp >/dev/null 2>&1
  RUN_ID=$((RUN_ID+1)); export ROS_DOMAIN_ID=$(( 50 + (RANDOM % 50) )) GZ_PARTITION="roscon_$$_$RUN_ID"
  DOCKER_ARGS="--name roscon_exp -e GZ_PARTITION=$GZ_PARTITION" ./ros.sh "ros2 launch uno_nav2_bringup bringup.launch.py $1 > /tmp/launch.log 2>&1 & sleep $2; $3; kill -INT %1; sleep 4; pkill -9 -f gz; true"
}
for c in $CONFIGS; do
  if [[ $WHAT == umb || $WHAT == all ]]; then
    # same free 1x1 m square for both directions: CCW starts at its SW corner, CW at its NW corner (facing +x)
    for d in "CCW 2.6" "CW 3.6"; do set -- $d
      run "mode:=sim nav:=false $(args $c) x0:=2.2 y0:=$2 seed:=7" 16 \
        "timeout 900 ros2 run uno_nav2_bringup umbmark --ros-args -p config:=$c -p runs:=${RUNS:-5} -p directions:=$1 -p out:=$R/umbmark.csv"
    done
  fi
  if [[ $WHAT == nav || $WHAT == all ]]; then
    for s in ${SESSIONS:-0 1 2 3}; do
      run "mode:=sim $(args $c) seed:=$((s+1))" 22 \
        "timeout 600 ros2 run uno_nav2_bringup nav_trials --ros-args -p config:=$c -p session:=$s -p goals:='${GOALS[$s]}' -p out:=$R/nav_trials.csv -p traj:=$R/nav_traj.csv"
    done
  fi
done
if [[ $WHAT == lat || $WHAT == all ]]; then   # serial RTT measured inside the real UnoSystem plugin, against the pty emulator
  run "mode:=emulator nav:=false config:=inferred ekf:=false latency_log:=$R/latency_emulator.csv" 4 "sleep 60"
fi
