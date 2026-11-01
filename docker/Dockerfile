# Minimal image for roscon_nav2 (ROS 2 Jazzy + Gazebo Harmonic + Nav2 + ros2_control).
# The packages.ros.org http mirror was blocked where this was developed, so the https OSU mirror is used; revert the sed if not needed.
FROM osrf/ros:jazzy-desktop
ENV DEBIAN_FRONTEND=noninteractive
RUN sed -i "s|http://packages.ros.org/ros2/ubuntu|https://ftp.osuosl.org/pub/ros/packages.ros.org/ros2/ubuntu|" /etc/apt/sources.list.d/ros2.sources \
 && apt-get update && apt-get install -y \
  ros-jazzy-ros-gz ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-xacro \
  ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-robot-localization \
  ros-jazzy-teleop-twist-keyboard python3-serial python3-matplotlib python3-pytest \
 && rm -rf /var/lib/apt/lists/*
