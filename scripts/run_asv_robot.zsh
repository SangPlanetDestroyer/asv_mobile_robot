#!/usr/bin/env zsh

emulate -L zsh
setopt ERR_EXIT PIPE_FAIL

script_dir=${0:A:h}
repo_dir=${script_dir:h}
ros_setup="/opt/ros/jazzy/setup.zsh"
ros_workspace="$repo_dir/ros2_ws"
package_dir="$ros_workspace/src/my_robot"

if [[ ! -d "$package_dir" ]]; then
  print -u2 "Package my_robot tidak ditemukan: $package_dir"
  exit 1
fi

source "$script_dir/asv_env.zsh"
asv_configure_environment "$repo_dir" "$ros_setup"

cd "$ros_workspace"
print "Membangun package my_robot..."
colcon build --packages-select my_robot
source install/setup.zsh

print "Menjalankan robot ASV di Gazebo Harmonic"
print "GZ_IP=$GZ_IP"
print "GZ_PARTITION=$GZ_PARTITION"
print "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
print "ROS_AUTOMATIC_DISCOVERY_RANGE=$ROS_AUTOMATIC_DISCOVERY_RANGE"

exec ros2 launch my_robot asv_gazebo.launch.py "$@"