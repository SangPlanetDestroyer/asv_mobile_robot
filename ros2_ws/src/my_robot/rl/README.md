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

## Reset / Pose Contract Note

The main reset bug was not a timing race in the RL backend alone. In Gazebo
Harmonic, a successful `/world/asv_field/set_pose` call can return `success=True`
while the robot model is moved in the world but the diff-drive odometry topic
still reports an almost-zero pose and quaternion close to identity. In practice,
this meant the backend was mistakenly trusting `/odom` as the source of truth,
which is stale after teleport/reset operations.

The validated fix is to treat Gazebo's world pose stream as the authoritative
state source. The backend now subscribes to `/world/asv_field/pose/info`, waits
for the model pose to match the requested reset location, and only then continues
with the episode. This is important because `gz model -m asv_mobile_robot -p`
shows the actual world pose while `/odom` can remain frozen near `(0, 0)` even
after the reset request succeeds.

This reset contract was verified live with a smoke test and then re-checked in a
10-episode reset loop: the backend returned valid observations from each
requested pose with heading errors below $10^{-14}$ and position errors below
$10^{-14}$ in the test run, confirming the actor state is synchronized with the
simulator world state before the next action.

## Roadmap Checklist

Current checkpoint: the ROS-Gazebo backend has passed repeated reset validation
in the live simulator, and the model pose now matches the requested episode
start reliably across multiple resets. The remaining work is to extend the
simulation checks to collision/geofence termination and begin PPO training.

### Simulation Contract

- [x] Define camera-based observation, `/cmd_vel` action, and initial reward.
- [x] Isolate Gazebo and ROS discovery from external interfaces in the runner.
- [x] Expose Gazebo world-control and set-pose services through ROS-Gazebo.
- [x] Advance actions by simulation-clock duration and collect fresh vision.
- [x] Verify reset pose and robot velocity against requested episode start.
- [x] Test multiple consecutive resets and episodes without stale observations.
- [ ] Add and verify collision, geofence, and sensor-timeout termination.
- [ ] Run Gymnasium environment checks and tests with a fake backend.

### Training and Evaluation

- [x] Add a PPO training entry point and dependency list.
- [ ] Install training dependencies in an isolated Python environment.
- [ ] Run a short PPO training job and save/load a policy checkpoint.
- [ ] Evaluate success rate across varied starts and target visibility.
- [ ] Add observation noise and camera/lighting variation for robustness.

### Robot Deployment

- [ ] Add a policy inference node with exclusive, configurable `/cmd_vel` routing.
- [ ] Add command limits, stale-sensor stop, watchdog, teleop override, and E-stop.
- [ ] Validate sensor and motor scaling against the physical robot.
- [ ] Run shadow-mode evaluation, then low-speed supervised field trials.
