#!/usr/bin/env zsh

emulate -L zsh
setopt ERR_EXIT PIPE_FAIL

script_dir=${0:A:h}
repo_dir=${script_dir:h}
world_file="$repo_dir/worlds/asv_field.world"
ros_setup="/opt/ros/jazzy/setup.zsh"

if [[ ! -f "$world_file" ]]; then
  print -u2 "World tidak ditemukan: $world_file"
  exit 1
fi

source "$script_dir/asv_env.zsh"
asv_configure_environment "$repo_dir" "$ros_setup"

print "Menjalankan Gazebo Harmonic world: $world_file"
print "GZ_IP=$GZ_IP"
print "GZ_PARTITION=$GZ_PARTITION"

exec gz sim -r "$world_file" "$@"
