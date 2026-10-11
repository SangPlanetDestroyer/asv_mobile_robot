# Reinforcement Learning

The RL contract is a camera-based approach to the three blue balls. Its default
start matches the Gazebo launch pose at `(-4.47, -11.00)`, heading `1.5708 rad`.
It deliberately uses no LiDAR and does not depend on simulator-only world
coordinates.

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
odometry, and camera samples before pausing. Reset restores model state, returns
the robot to the Gazebo launch pose, advances one simulation interval, and
verifies a fresh world-pose sample before returning the observation. No
simulator-only pose is passed to the policy. The task ends on target capture,
geofence violation, stale sensors, or the episode step limit. Physical contact
detection is not implemented.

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

Evaluate a saved checkpoint on deterministic, sequential seeds and save the
per-episode results plus aggregate metrics:

```bash
python3 -m asv_rl.evaluate_ppo --model models/asv_approach --episodes 20 --seed 1000 --output results/asv_approach_seed1000.json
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
The default RL start matches the launch pose `(-4.47, -11.00, 1.5708)`. Action
steps require new pose, odometry, and vision samples before returning. A
successful service response alone is not treated as proof that the model moved.

The reset was revalidated live on 2026-10-11 through
`scripts/run_asv_robot.zsh`, which applies the local ROS/Gazebo discovery settings
needed when Cloudflare WARP is active. Ten consecutive resets to varied poses
all matched their requested starts; the maximum position error was `0.00385 m`
and the maximum heading error was `3.3e-8 rad`. Each reset also received fresh
pose, odometry, and vision samples before returning. The earlier apparent
no-op was caused by checking the pose before advancing the paused world and by
testing with a launch environment that did not expose Gazebo Transport services.

The earlier randomized green-ball starts and their camera-centering calibration
are historical checks for the previous task layout. They do not validate initial
visibility or policy performance for the blue-ball finish task.

## Validated Achievements

The simulator and environment contracts pass their current checks. The PPO
policy has not yet met the success-rate gate for longer training or deployment.

- Earlier reset and reactive reference at the track arrow are superseded. The
  user confirmed the correct start is the launch pose shown in the first GUI
  image; the arrow teleport was a mistaken map interpretation.
- Earlier blue-task reset/reference: the isolated live reset and 10/10 reactive
  episodes used the incorrect spawn beside the blue balls. Those runs are
  superseded and do not validate the track-arrow start below.
- Historical green-task reset: ten consecutive resets matched requested poses
  within `0.00385 m` and `3.3e-8 rad`; these measurements predate the current
  spawn/goal layout.
- PPO smoke test: a short PPO training loop completed successfully in the live
  simulator environment without runtime crashes.
- Reward and stability check: the short evaluation loop produced a mean reward of
  roughly `0.111` with a standard deviation of about `0.116`, confirming the
  environment remains numerically stable for early policy rollouts.
- Historical green-task PPO evaluation: a 512-timestep checkpoint achieved
  `0/20` successes and all episodes reached the time limit. It was trained and
  evaluated before the target changed from green to blue, so it is not a valid
  baseline for the current task and must not be reused for deployment.
- Training device: the PPO MLP defaults to CPU because the installed PyTorch
  CUDA build does not support the local GTX 1070 (compute capability 6.1).
- Termination logic: the Gymnasium environment terminates on geofence violation
  and stale-sensor timeout, with safety checks taking precedence over target
  capture. Physical contact detection is not implemented; `collision` currently
  labels a geofence violation.

The RL default now matches the launch pose confirmed by the user. PPO has not
yet been evaluated from this confirmed start configuration.

## Roadmap Checklist

Current checkpoint: use the launch pose shown in the user's first GUI image,
`(-4.47, -11.00, yaw=1.5708)`. The manually teleported arrow pose was far from
this spawn and is no longer used. PPO performance from the confirmed start has
not been evaluated yet.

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
- [x] Evaluate the old green-task smoke checkpoint on 20 unseen seeds: 0/20
      successes and 20 time-limit truncations; result does not transfer to the
      corrected blue-ball task.
- [ ] Re-evaluate camera-only reference and PPO from the launch pose confirmed
      in the GUI; prior arrow and dock-adjacent runs used incorrect starts.
- [ ] Train and evaluate a new PPO checkpoint on the corrected blue-ball task.
- [ ] Add observation noise and camera/lighting variation for robustness.

### Robot Deployment

- [ ] Add a policy inference node with exclusive, configurable `/cmd_vel` routing.
- [ ] Add command limits, stale-sensor stop, watchdog, teleop override, and E-stop.
- [ ] Validate sensor and motor scaling against the physical robot.
- [ ] Run shadow-mode evaluation, then low-speed supervised field trials.

## Experiment Log

### 2026-10-11: Task layout aligned to field reference

> Superseded: this experiment put the robot beside the blue finish balls rather
> than at the forward arrow on the track. Its live reset and baseline metrics
> below do not validate the intended route.

- World audit found the brown box at `(-4.47, -12.82)` and its three blue balls
  at `(-5.34, -11.95)`, `(-5.34, -12.75)`, and `(-5.34, -13.70)` in both the
  source world and package world. Their approximate center is `(-5.34, -12.80)`.
- Set the fixed default spawn to `(-4.47, -11.00)`, the existing launch start
  in front of the brown box, facing toward the blue-ball cluster. Changed the
  camera target color from green to blue; explicit reset pose options remain
  available for tests and evaluation.
- First unit-test attempt did not import `gz.transport13` because the test
  command replaced ROS's `PYTHONPATH`. Retried while preserving the ROS vendor
  paths. The strengthened assertion initially exposed normal `float32` rounding
  in the observed target area; changed it to an approximate comparison. Final
  run passed all 8 RL core tests, including exact spawn and visible-blue
  observation checks.
- Live reset at the new default pose measured `(-4.47009, -11.00019)` with
  heading `-2.0210 rad`, no geofence violation, and a visible blue target of
  area `0.05965`; however, image bearing was `+0.8655`, so the geometric heading
  did not center the camera.
- A seven-pose yaw sweep from `-1.2` to `+1.2 rad` around the geometric heading
  found the best centered visible sample at offset `-0.4 rad`: bearing `+0.0802`,
  area `0.05174`. Offset `-0.8` yielded bearing `-0.7187`; larger positive
  offsets lost target visibility. Applied `-0.4 rad` as the default camera
  calibration and added it to the reset test.
- The first live backend startup timed out while waiting for clock/pose during
  simulator startup. A direct Gazebo Transport probe then received a fresh
  78-pose sample including `asv_mobile_robot`; retrying after startup completed
  passed reset and blue-target visibility. No PPO training or policy evaluation
  was run after changing the task. Do not reuse the old green-task checkpoint.
- A first baseline rollout completed but its result printer failed on a NumPy
  boolean; its outcome was not counted because output and clean shutdown were
  incomplete. The safe retry reset to `(-4.48161, -11.00652)`, saw the blue
  target at bearing `+0.0416`, and reached success in 11 steps with target area
  `0.13321`, reward `10.8079`, and no safety termination.
- Repeated the same camera-only reference on seeds 0-9. All ten episodes
  succeeded in 15-16 steps; initial bearing ranged `0.0395` to `0.0879`, final
  target area ranged `0.12205` to `0.12858`, and there were no geofence
  violations or sensor timeouts.
- Outcome: spawn point, calibrated target visibility, and task reachability now
  pass live checks. PPO learning for this corrected task remains untested.

### 2026-10-11: Correct start at forward track arrow

> Superseded: the user confirmed the initial launch pose in the first GUI image
> was correct. Teleporting to the mapped arrow moved the robot far from that
> intended starting position.

- Re-read the reference as a course diagram: the large forward arrow is on the
  lower lane, well before the blue finish dock. Mapped it against the green and
  brown box coordinates in the SDF; the arrow is approximately `(-17.7, -12.8)`.
- Set the default start to that arrow, yaw `0 rad` (forward/right along the
  lower track toward the blue finish at `(-5.34, -12.8)`). Removed the prior
  camera-to-goal yaw offset. Updated the reset test to assert this pose and
  forward heading.
- Unit tests passed 8/8. Fresh isolated Gazebo reset measured
  `(-17.66760, -12.80052)`, heading `-0.0099 rad`, and target bearing `0.1087`.
- A first baseline capped at 120 steps moved to `(-12.80686, -12.80727)` with
  no safety termination but had not reached the dock; this was a test cap, not
  the environment's episode limit.
- Full rollout with normalized forward action `0.9` and steering
  `clip(-0.8 * bearing, -1, 1)` succeeded in 204 steps. Final position was
  `(-6.94288, -12.83576)`, target area `0.12639`, reward `13.4850`; there was
  no geofence violation, sensor timeout, or time-limit truncation.
- Outcome: arrow position, forward heading, blue visibility, and route
  reachability pass live checks. Earlier results from `(-4.47, -11.00)` are
  explicitly superseded; PPO training on this route remains untested.

### 2026-10-11: Restore confirmed launch spawn

- User verified that the robot's initial pose in GUI image 1 is correct and
  asked to use that pose, including its heading. The launch file defines it as
  `x=-4.47`, `y=-11.00`, yaw `1.5708 rad`.
- Restored the RL reset defaults to exactly match the launch pose and updated
  the reset test. The GUI/simulator was not moved by this code change.
- Outcome: automated reset test and current simulator launch configuration
  agree. Live RL reset/evaluation from this confirmed pose remains pending.

### 2026-10-11: Fresh-launch and control-service check

- Started `scripts/run_asv_robot.zsh enable_mission_controller:=false`; the
  package built and a fresh launch reported successful robot spawn and active
  vision/bridge startup.
- A process check then revealed an older Gazebo launch was already running.
  The fresh launch briefly created a second simulator in the same ROS domain
  and Gazebo partition, so its own launch was stopped and its remaining Gazebo
  child process was terminated. The older launch was left untouched.
- The remaining ROS graph lists `/world_control_bridge`, but
  `/world/asv_field/control` is absent while `/world/asv_field/set_pose` is
  present. No motion command or RL step was sent because the control path could
  not be validated with this graph.
- Follow-up: `gz service -l` confirms Gazebo provides `/world/asv_field/control`,
  and the old `parameter_bridge` process is alive, but ROS still does not list
  the control service and `ros2 node info /world_control_bridge` cannot resolve
  the node. The discrepancy is in ROS discovery/bridge visibility, not a missing
  Gazebo world-control endpoint.
- Isolated follow-up (`ROS_DOMAIN_ID=42`, `GZ_PARTITION=asv_rl_probe`): reset
  through `AsvRosGazeboBackend` to `(-17.35, 5.8, pi/2 - 0.5)`, then command
  `0.2 m/s` forward for `1.0 s` of simulation. Position changed from
  `(-17.34971, 5.80052)` to `(-17.25760, 5.97306)`, a displacement of
  `0.19559 m`; measured forward velocity was `0.20000 m/s`, the target remained
  visible, and detection age was `0.113 s`.
- Outcome: motion, control, pose freshness, and camera freshness all passed on
  the isolated instance. The original launch remains untouched; its ROS control
  service visibility discrepancy is separate from this verified RL path.

### 2026-10-11: Camera-baseline interpreter preflight

- Checked `.venv/bin/python` for Gymnasium, Stable-Baselines3, ROS 2, and Gazebo
  Transport imports before the baseline rollout.
- The RL dependencies imported, but `rclpy` failed with
  `ModuleNotFoundError: No module named 'yaml'` from the virtual environment.
- Outcome: no baseline policy or motion command was run. This is a Python
  environment compatibility issue, not a simulator or policy result.
- Follow-up: adding `/usr/lib/python3/dist-packages` to `PYTHONPATH` made all
  Gymnasium, Stable-Baselines3, `rclpy`, and Gazebo Transport imports succeed;
  the baseline rollout can now use the intended training environment.

### 2026-10-11: Reactive visual baseline, seed 42

- Policy: when the target is visible, command normalized forward speed `0.7`
  and steer with `clip(-0.8 * bearing, -1, 1)`; otherwise stop and turn toward
  the last observed target side. This policy uses only the camera observation.
- Result: success in 31 steps; target area increased from `0.03367` to
  `0.12110`, cumulative reward was `10.9389`, and final position was
  `(-16.99606, 6.98815)`. There was no geofence violation or sensor timeout.
- Interpretation: the camera observation, action path, capture threshold, and
  reward permit a successful rollout. This single-seed heuristic is a reference
  baseline, not evidence that PPO has learned the task.

### 2026-10-11: Reactive visual baseline, seeds 0-9

- Repeated the same camera-only policy for ten seeded episodes on the isolated
  simulator. Per-seed steps-to-success: `36, 54, 43, 76, 33, 41, 44, 30, 56,
39` (seeds 0 through 9 respectively).
- Result: `10/10` successes, 30-76 steps, target area at capture `0.12002` to
  `0.12498`, cumulative reward `10.9882` to `11.8678`; no geofence violations,
  sensor timeouts, or time-limit truncations.
- Interpretation: the environment's reward and camera-only action interface
  support consistent target capture. The previous 512-step PPO smoke run is
  insufficient evidence about achievable PPO performance; evaluate a longer
  run against this reference before redesigning reward or considering deploy.
