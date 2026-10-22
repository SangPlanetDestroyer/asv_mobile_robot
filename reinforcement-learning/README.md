# Reinforcement Learning

The RL task starts at the Gazebo launch pose `(-4.47, -11.00, yaw=1.5708)` and
traverses three red-green buoy gates in order, passing through each pair's gap
before finishing beyond the third gate. Pair color order may mirror between
lanes; the policy uses the image-space gap midpoint rather than assuming a fixed
red/green side. It uses camera detections and robot motion, no LiDAR or
simulator-only coordinates as policy input.

`asv_rl_core.py` converts the red/green camera detections and robot motion into
a fixed nine-value observation:

1. Current gate visible flag.
2. Horizontal image bearing of the red/green pair midpoint.
3. Vertical image position of the pair midpoint.
4. Mean apparent area of the two buoy blobs.
5. Change in mean gate area since the previous observation.
6. Normalized horizontal separation of the pair.
7. Normalized forward velocity.
8. Normalized yaw rate.
9. Fraction of gates already completed.

The vision node now proposes circle candidates from color-mask edges. Hough
circle fitting can recover multiple same-color balls from one merged contour or
fit a ball from a visible arc. Each candidate includes radius, visible-edge
fraction, confidence, bearing, and an approximate range. Range uses the camera
horizontal FOV and the known sphere diameter (`0.70 m` for red/green buoys,
`0.60 m` for blue docking balls): `range ~= focal_length_px * diameter_m /
diameter_px`. This is a pinhole-camera estimate and should be treated as rough
when a ball is heavily occluded or near the image edge.

The reward encourages centering the current gap, approaching it, and steering
toward its midpoint. A checkpoint bonus is awarded once when the pair is
centered and reaches the bottom region of the image; the environment waits for
that pair to clear before counting another. Success is awarded only after all
three gates. Apparent area is a relative distance cue, not a calibrated range
measurement.

The Gymnasium adapter uses Gazebo's `ControlWorld` service and `/clock` to run
each action for a fixed simulated duration. It waits for fresh world-pose,
odometry, and camera samples before pausing. Reset restores model state, returns
the robot to the Gazebo launch pose, advances one simulation interval, and
verifies a fresh world-pose sample before returning the observation. No
simulator-only pose is passed to the policy. The task ends after the third gate,
geofence violation, stale sensors, or the episode step limit. Gate passage is a
camera-image heuristic; physical buoy contact detection is not implemented.

Install the training dependencies in the Python environment used by ROS 2:

```bash
python3 -m pip install -r reinforcement-learning/requirements.txt
python3 -m pip install -e reinforcement-learning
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
are historical checks for the previous task layout. They do not validate gate
visibility or policy performance for ordered red-green gate traversal.

## Validated Achievements

The gate observation and checkpoint logic pass unit tests. PPO has not yet been
trained or evaluated with the new nine-value observation.

- Earlier reset and reactive reference at the track arrow are superseded. The
  user confirmed the correct start is the launch pose shown in the first GUI
  image; the arrow teleport was a mistaken map interpretation.
- Earlier blue-task reset/reference: the isolated live reset and 10/10 reactive
  episodes used the incorrect spawn beside the blue balls. Those runs are
  superseded and do not validate the current three-gate route.
- Historical green-task reset: ten consecutive resets matched requested poses
  within `0.00385 m` and `3.3e-8 rad`; these measurements predate the current
  spawn/goal layout.
- Historical PPO smoke test: a short PPO loop completed before gate navigation
  was implemented. Its six-value model is incompatible with the current
  nine-value observation and must not be reused.
- Historical green-task PPO evaluation: a 512-timestep checkpoint achieved
  `0/20` successes and all episodes reached the time limit. It was trained and
  evaluated before the gate observation was introduced, so it is not compatible
  with the current task and must not be reused for deployment.
- Training device: the PPO MLP defaults to CPU because the installed PyTorch
  CUDA build does not support the local GTX 1070 (compute capability 6.1).
- Termination logic: the Gymnasium environment terminates on geofence violation
  and stale-sensor timeout, with safety checks taking precedence over target
  capture. Physical contact detection is not implemented; `collision` currently
  labels a geofence violation.

The launch-pose reset remains in place. The camera gate tracker and ordered
three-checkpoint termination are implemented and unit-tested; live gate-pass
threshold calibration and a fresh PPO run remain pending.

## Roadmap Checklist

Current checkpoint: start at `(-4.47, -11.00, yaw=1.5708)`, pass the three
red-green pairs through their camera-centered gaps in sequence, then finish.
The earlier blue-blob task and arrow teleport experiments are superseded. The
new gate-pass image thresholds still need live validation before PPO training.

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
      current ordered red-green gate task.
- [x] Add camera-based red/green gate observations and ordered checkpoint reward.
- [ ] Validate gate-pass image thresholds on a live camera rollout.
- [ ] Train and evaluate a fresh PPO checkpoint with the nine-value observation.
- [ ] Add observation noise and camera/lighting variation for robustness.

### Robot Deployment

- [ ] Add a policy inference node with exclusive, configurable `/cmd_vel` routing.
- [ ] Add command limits, stale-sensor stop, watchdog, teleop override, and E-stop.
- [ ] Validate sensor and motor scaling against the physical robot.
- [ ] Run shadow-mode evaluation, then low-speed supervised field trials.

## Experiment Log

### 2026-10-11: Recreate left-lane Gazebo world

- Stopped the old Gazebo server/launch and standalone vision node, then created
  a fresh world from the installed `asv_field.world` with mission control off.
  Reused `ROS_DOMAIN_ID=61` and `GZ_PARTITION=asv_left_calibration` and reopened
  the GUI-only client.
- Fresh Gazebo pose confirmed the left start at `(-4.47, -10.9994)` with the
  launch heading. No motion command was sent.
- The rebuilt circle detector published 5 red and 6 green candidates in the
  initial camera view. The nearest red/green candidates estimated ranges of
  `5.614 m` and `5.634 m`, respectively; no blue candidates were visible.
- Outcome: world recreation, spawn, GUI, and detector startup passed. This is
  the clean starting state for the next forward-only camera run.

### 2026-10-11: Ordered camera-gate reward

- Replaced the single-blue-blob observation with red/green pair matching. Gate
  bearing is the color-order-independent midpoint; the nearest plausible pair
  is selected primarily by vertical image proximity, with midpoint centering,
  pair alignment, and area as tie-breakers. Pair vertical mismatch must be at
  most `0.25` normalized image units. Policy input remains camera and robot
  motion only.
- Added a one-time checkpoint when the visible midpoint is centered within
  `0.25` normalized image units and reaches vertical image position `0.75`.
  After a checkpoint, two missing/cleared-gate observations are required before
  a new gate can count. Success requires three gates; reward adds `2` per gate
  and `10` for the third-gate finish, alongside alignment/approach shaping.
- The first integration test run exposed old six-feature/single-target test
  expectations and two assertion details (float rounding and checkpoint reward
  total). Updated tests; the full RL unit test file then passed `10/10`, including
  selection of a nearer off-center gate over a farther centered pair.
- Final checks: `colcon build --packages-select my_robot`, evaluator `--help`,
  Gymnasium `check_env` with a fake backend, and `git diff --check` all passed.
- Outcome: mirrored pair handling, camera-only observations, and ordered
  checkpoint state pass unit tests. No live rollout or PPO training was run;
  image thresholds and cooldown need camera validation before training.

### 2026-10-11: Overlapping-ball circle fitting

- Replaced single connected-color-blob geometry with Hough circle candidates,
  validated by the visible fraction of the circumference. Nearly circular
  contours provide a fallback; merged irregular contours are not emitted as a
  single oversized ball.
- Each circle reports pixel radius/diameter, image bearing, visible fraction,
  confidence, and approximate monocular range based on the known ball diameter.
  Red/green gate pairing prioritizes consistent estimated ranges and selects the
  nearest pair, with area used as a fallback.
- Edge support uses Canny boundaries dilated by 5 px; candidates need at least
  `0.38` of their circumference supported by a color-mask edge. This rejects
  Hough fits inside a solid colored blob while retaining partial arcs.
- Synthetic regression tests recover two same-color overlapping circles, reject
  internal circles from one solid ball, and fit a circle with approximately 43%
  visible edge; all 13 RL/vision tests pass. A live stationary view produced 3
  green candidates after edge filtering, down from 9 before the filter.
- Live stationary frame after the forward-only run produced three green
  candidates with estimated ranges `1.982 m`, `4.756 m`, and `13.475 m`, and no
  duplicate internal fits. Red and blue were absent in this final view because
  the robot had already passed the first pair. The overlay and full candidate
  JSON are ignored local artifacts under `data/camera_calibration/`.
- Outcome: overlap/arc detection works on synthetic masks and the live camera
  emits a plausible count for visible balls. Range has only been compared with
  SDF labels, not a measured ruler reference.

### 2026-10-11: Left-lane forward-only camera capture

- Stopped all old Gazebo sessions and launched a clean server/GUI pair with
  `ROS_DOMAIN_ID=61`, `GZ_PARTITION=asv_left_calibration`, and the mission
  controller disabled. Spawn was verified from Gazebo world pose at
  `(-4.47, -11.00)` facing `+Y`.
- Captured 705 vision/odometry samples while commanding only `linear.x=0.08
m/s`, `angular.z=0`. The recorder stopped after 85 simulated seconds at
  integrated forward travel `6.7977 m`; final world pose was
  `(-4.47, -4.2011)`, beyond the first pair near `y=-5.32`. The final odometry
  twist was zero, and the GUI session was left open for inspection.
- Raw data and run metadata are saved locally at
  `data/camera_calibration/left_forward_20261011_155328.csv` and the same path
  with `.json`; `.gitignore` excludes the whole directory.
- The current gate heuristic reported zero checkpoints. Among visible gate
  observations, midpoint vertical position ranged `-0.3499` to `-0.1056`, and
  mean pair area peaked at `0.08975` before detections disappeared. Thus the
  existing `y >= 0.75` image threshold did not detect this physical pass.
- Outcome: initial pair was visible and the forward-only crossing was completed
  without turning; crossing detection needs recalibration. This single run is
  evidence to inspect, not enough to set a final threshold or train PPO.

### 2026-10-11: Range-first gate analysis

- Reanalyzed `left_gate_circles_20261011_163413.csv` with the corrected
  range-first pair selector. At the first frame it selected a centered gate at
  bearing `-0.0719`; the red/green circle ranges were `5.557/5.426 m`, while
  SDF distances to those buoy centers were `5.790/5.649 m`.
- Across 670 frames the gate was visible in 537. Selected bearing ranged
  `-0.5912` to `-0.0662`; selected vertical image coordinate stayed between
  `-0.3575` and `-0.1225`. No frame met the existing `y >= 0.75` checkpoint
  condition, although the world pose moved from `y=-10.998` to `y=-4.448` and
  passed the first buoy pair at about `y=-5.35`.
- Median absolute circle-range error against SDF center distances was `0.443 m`
  for red and `0.222 m` for green; p90 errors were `3.031/2.918 m`, showing
  degradation when balls clip or disappear near passage. These are geometric
  simulation comparisons, not tape-measured camera calibration.
- The recorder stored `center_px` and radius but omitted normalized `x`, `y`,
  and area; those were reconstructed for this offline analysis. New recordings
  should store them directly. The summary is in the ignored
  `data/camera_calibration/left_gate_range_analysis_20261011.json`.
- Outcome: range-first pairing selects the correct near gate initially, but the
  vertical checkpoint threshold is invalid for this camera view. Do not tune a
  replacement from this one run or start PPO; crossing needs a temporal
  near-range/occlusion rule and another controlled pass for validation.

### 2026-10-11: Zig-zag buoy colors by wall distance

> Superseded: the first pass colored every inner-line ball green and every
> outer-line ball red. The attached reference shows colors alternating within
> each zig-zag pair according to distance from its lane wall.

- Corrected each pair: near-wall balls are green and their farther partners are
  red. For outer lines, odd indices are near the outside wall; for inner lines,
  even indices are near the center wall. Collision geometry and the existing
  top green/red rows are unchanged.
- Applied the pattern to both `worlds/asv_field.world` and the package world
  copy. XML validation checked all 12 pairs against their wall distances, both
  files parse and match byte-for-byte, and the top color rows remain intact.
- Outcome: source/package worlds match the reference pattern. An already-running
  Gazebo world keeps its loaded materials; restart Gazebo to see the changes.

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
