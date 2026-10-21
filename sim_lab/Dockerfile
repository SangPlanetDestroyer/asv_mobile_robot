# Simulation lab image: ROS 2 Jazzy + Gazebo Harmonic + OpenCV.
# Offline fallback: --build-arg BASE_IMAGE=<local image that already contains ROS Jazzy and ros_gz>.
ARG BASE_IMAGE=ros:jazzy-ros-base
FROM ${BASE_IMAGE}
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-ros-gz ros-jazzy-ros2launch ros-jazzy-robot-state-publisher \
        python3-opencv python3-numpy python3-colcon-common-extensions \
        python3-tk python3-pil python3-pil.imagetk xvfb x11-utils \
    && rm -rf /var/lib/apt/lists/*
