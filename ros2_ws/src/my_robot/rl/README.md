# Reinforcement Learning

The initial RL contract is a camera-based target-approach task. It deliberately
uses no LiDAR and does not depend on simulator-only world coordinates.

`asv_rl_core.py` converts the existing color detections and robot motion into a
fixed six-value observation:

1. Target visible flag.
2. Normalized horizontal target position in the image.
3. Normalized apparent blob area.
4. Change in apparent area since the previous observation.
5. Normalized forward velocity.
6. Normalized yaw rate.

The reward helper encourages increasing apparent target size and centering the
target while applying small time and control-effort penalties. The apparent
area is only a relative distance cue; it is not a calibrated range measurement.

The Gymnasium adapter uses Gazebo's `ControlWorld` service and `/clock` to run
each action for a fixed simulated duration, then pauses and waits for fresh
odometry and camera detections. Paused multi-step control advances physics but
does not reliably produce the sensor snapshots this task needs. Reset restores
model state and places the robot near a green ball, facing it. No simulator-only
pose is passed to the policy. The task currently ends when the target's apparent
area crosses a threshold or the episode reaches its step limit; collision
termination is not implemented.

Install the training dependencies in the Python environment used by ROS 2:

```bash
python3 -m pip install -r ros2_ws/src/my_robot/rl/requirements.txt
```

Build the package, then start the simulator with the waypoint controller
disabled. The backend pauses the world after connecting to its control service:

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select my_robot
source install/setup.bash
ros2 launch my_robot asv_gazebo.launch.py enable_mission_controller:=false
```

In another sourced terminal, run training:

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 -m asv_rl.train_ppo --total-timesteps 100000
```

The robot publishes `/cmd_vel` exclusively from the policy during this launch.
Gymnasium and Stable-Baselines3 are optional training dependencies and are not
installed automatically by the ROS package build.
