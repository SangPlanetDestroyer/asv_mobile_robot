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
each action for a fixed simulated duration. It waits for fresh world-pose,
odometry, and camera samples before pausing. Reset restores model state, sets the
robot near a green ball, advances one simulation interval, and verifies a fresh
world-pose sample before returning the observation. No simulator-only pose is
passed to the policy. The task ends on target capture, geofence violation, stale
sensors, or the episode step limit. Physical contact detection is not
implemented.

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

The backend treats Gazebo's `/world/asv_field/pose/info` stream as authoritative
for world position, rather than `/odom`, which can remain frozen near `(0, 0)`
after a reset. It records the pose-sample sequence before reset, advances the
world, then requires a newer sample to match the requested position and heading.
Action steps likewise require new pose, odometry, and vision samples before
returning. A successful service response alone is not treated as proof that the
model moved.

The reset was revalidated live on 2026-10-11 through
`scripts/run_asv_robot.zsh`, which applies the local ROS/Gazebo discovery settings
needed when Cloudflare WARP is active. Ten consecutive resets to varied poses
all matched their requested starts; the maximum position error was `0.00385 m`
and the maximum heading error was `3.3e-8 rad`. Each reset also received fresh
pose, odometry, and vision samples before returning. The earlier apparent
no-op was caused by checking the pose before advancing the paused world and by
testing with a launch environment that did not expose Gazebo Transport services.

The randomized reset heading includes a camera-centering bias of `-0.5 rad`.
Across ten seeded starts, the target was visible in all ten, with normalized
initial bearings between `-0.273` and `0.316`. A five-step forward-action
rollout kept the target visible while its apparent area and reward increased.

## Validated Achievements

The RL stack has now passed the key end-to-end checks needed before longer PPO
training runs:

- Reset stability: ten consecutive live resets through the standardized runner
  matched the requested pose within `0.00385 m` and `3.3e-8 rad` maximum errors.
- Initial visibility: ten seeded reset starts all detected the target after
  calibrating the initial heading; a short forward rollout retained visibility.
- PPO smoke test: a short PPO training loop completed successfully in the live
  simulator environment without runtime crashes.
- Reward and stability check: the short evaluation loop produced a mean reward of
  roughly `0.111` with a standard deviation of about `0.116`, confirming the
  environment remains numerically stable for early policy rollouts.
- Termination logic: the Gymnasium environment terminates on geofence violation
  and stale-sensor timeout, with safety checks taking precedence over target
  capture. Physical contact detection is not implemented; `collision` currently
  labels a geofence violation.

These checks were performed against the real Gazebo backend and the RL wrapper,
so the environment contract is now consistent enough for the next training
iterations.

## Roadmap Checklist

Current checkpoint: live reset stability is verified across ten varied starts
through the WARP-safe runner; ten seeded starts see the target, and action steps
wait for fresh pose, odometry, and vision data. A short forward rollout is stable.
PPO has passed a smoke test; robustness variation and longer training/evaluation
remain.

### Simulation Contract

- [x] Define camera-based observation, `/cmd_vel` action, and initial reward.
- [x] Isolate Gazebo and ROS discovery from external interfaces in the runner.
- [x] Expose Gazebo world-control and set-pose services through ROS-Gazebo.
- [x] Advance actions by simulation-clock duration and collect fresh vision.
- [x] Verify reset pose and robot velocity against requested episode start
  using fresh world-pose samples in the live simulator.
- [x] Test multiple consecutive resets and episodes without stale observations.
- [x] Calibrate reset heading and verify initial target visibility across seeded
  starts.
- [x] Add and verify geofence and sensor-timeout termination. Physical collision
  detection is not implemented.
- [x] Run Gymnasium environment checks and tests with a fake backend.

### Training and Evaluation

- [x] Add a PPO training entry point and dependency list.
- [x] Install training dependencies in an isolated Python environment.
- [x] Run a short PPO training job and save/load a policy checkpoint.
- [x] Evaluate reward and stability across a short policy rollout.
- [ ] Add observation noise and camera/lighting variation for robustness.

### Robot Deployment

- [ ] Add a policy inference node with exclusive, configurable `/cmd_vel` routing.
- [ ] Add command limits, stale-sensor stop, watchdog, teleop override, and E-stop.
- [ ] Validate sensor and motor scaling against the physical robot.
- [ ] Run shadow-mode evaluation, then low-speed supervised field trials.
