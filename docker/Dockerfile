# UR5e manipulation cell - development and CI image.
#
# Base: official ROS 2 Jazzy image (Ubuntu 24.04).
# Jazzy's officially recommended Gazebo release is Harmonic, which is what the
# ros-jazzy-ros-gz and ros-jazzy-ur-simulation-gz packages pull in.
FROM ros:jazzy-ros-base

ARG DEBIAN_FRONTEND=noninteractive

# Build tooling first: this layer rarely changes, so it stays cached.
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential \
      git \
      python3-colcon-common-extensions \
      python3-pip \
      python3-rosdep \
      python3-vcstool \
    && rm -rf /var/lib/apt/lists/*

# Robot stack.
#   ros-jazzy-ur               metapackage: driver, controllers, moveit config, calibration
#   ros-jazzy-ur-description   the UR5e URDF, meshes, inertias and joint limits
#   ros-jazzy-ur-simulation-gz UR in Gazebo with ros2_control wired up
#   ros-jazzy-moveit           motion planning
#   ros-jazzy-ros-gz           the ROS 2 <-> Gazebo bridge
#   ros-jazzy-gz-ros2-control  runs ros2_control controllers inside Gazebo
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ur \
      ros-jazzy-ur-description \
      ros-jazzy-ur-robot-driver \
      ros-jazzy-ur-simulation-gz \
      ros-jazzy-moveit \
      ros-jazzy-ros-gz \
      ros-jazzy-gz-ros2-control \
      ros-jazzy-ros2-control \
      ros-jazzy-ros2-controllers \
      ros-jazzy-ros2controlcli \
      ros-jazzy-rviz2 \
      ros-jazzy-joint-state-publisher-gui \
    && rm -rf /var/lib/apt/lists/*

# Test tooling. Kept separate so a change here does not rebuild the stack above.
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ament-cmake-pytest \
      ros-jazzy-launch-testing \
      ros-jazzy-launch-testing-ros \
    && rm -rf /var/lib/apt/lists/*

# Source ROS for every interactive shell.
RUN echo 'source /opt/ros/jazzy/setup.bash' >> /etc/bash.bashrc \
 && echo '[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash' >> /etc/bash.bashrc

WORKDIR /ws
