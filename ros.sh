#!/bin/bash
# Run a command inside the ROS 2 Jazzy container with this repo mounted at /ws and sourced.
# Usage: ./ros.sh "colcon build --symlink-install"      IMAGE=rosproj:jazzy by default (build: sudo docker build -t rosproj:jazzy docker/)
# Extra docker args: DOCKER_ARGS="--device /dev/ttyACM0" ./ros.sh "..."   (real robot)
IMAGE=${IMAGE:-rosproj:jazzy}; WS=$(cd "$(dirname "$0")" && pwd)
exec sudo docker run --rm -i --net=host --ipc=host ${DOCKER_ARGS} -e PYTHONUNBUFFERED=1 -e RCUTILS_LOGGING_BUFFERED_STREAM=0 \
  -e ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-43} -v "$WS":/ws -w /ws "$IMAGE" bash -c \
  "source /opt/ros/jazzy/setup.bash; [ -f install/setup.bash ] && source install/setup.bash; $*"
