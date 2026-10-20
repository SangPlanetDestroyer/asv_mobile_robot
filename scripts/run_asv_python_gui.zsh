#!/usr/bin/env zsh

emulate -L zsh
setopt ERR_EXIT PIPE_FAIL

script_dir=${0:A:h}
repo_dir=${script_dir:h}
ros_setup="/opt/ros/jazzy/setup.zsh"
ros_workspace="$repo_dir/ros2_ws"

source "$script_dir/asv_env.zsh"
asv_configure_environment "$repo_dir" "$ros_setup"

if [[ ! -f "$ros_workspace/install/setup.zsh" ]]; then
  print -u2 "Workspace belum dibuild. Jalankan: make build"
  exit 1
fi

source "$ros_workspace/install/setup.zsh"
gui_executable="$ros_workspace/install/my_robot/lib/my_robot/asv_monitor_gui"
if [[ ! -x "$gui_executable" ]]; then
  print -u2 "Executable dashboard tidak ditemukan: $gui_executable"
  print -u2 "Jalankan: make build"
  exit 1
fi

exec "$gui_executable" "$@"
