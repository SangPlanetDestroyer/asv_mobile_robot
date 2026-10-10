# Reinforcement Learning Foundation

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

The next implementation step is a Gymnasium environment adapter with
deterministic Gazebo stepping and episode reset, followed by a PPO training
entry point. Those pieces are not included yet: Gymnasium and Stable-Baselines3
are not installed in the current Python environment, and the simulator launch
does not yet expose an RL reset/step interface. During training, the waypoint
controller must not publish to `/cmd_vel` at the same time as the policy.