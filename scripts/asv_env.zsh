#!/usr/bin/env zsh

asv_configure_environment() {
  emulate -L zsh
  setopt ERR_EXIT PIPE_FAIL

  local repo_dir="$1"
  local ros_setup="$2"

  if [[ ! -f "$ros_setup" ]]; then
    print -u2 "ROS 2 Jazzy setup tidak ditemukan: $ros_setup"
    return 1
  fi

  unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH COLCON_CURRENT_PREFIX
  source "$ros_setup"

  # Keep ROS and Gazebo discovery local so WARP cannot divert multicast traffic.
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
  export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
  unset ROS_LOCALHOST_ONLY
  export GZ_IP="${GZ_IP:-127.0.0.1}"
  export GZ_PARTITION="${GZ_PARTITION:-asv_debug}"
  export GZ_SIM_RESOURCE_PATH="$repo_dir${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
}