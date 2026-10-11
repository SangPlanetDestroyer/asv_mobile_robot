"""Evaluate a saved PPO policy in the running Gazebo environment."""

import argparse
import json
from pathlib import Path
from statistics import fmean, median

from stable_baselines3 import PPO

from asv_rl.gym_env import AsvApproachEnv


def evaluate_policy(model, environment, episodes, first_seed):
    if episodes < 1:
        raise ValueError("episodes must be positive")

    episode_results = []
    for episode_index in range(episodes):
        seed = first_seed + episode_index
        observation, _ = environment.reset(seed=seed)
        total_reward = 0.0
        max_gate_area = float(observation[3])

        for step_count in range(1, environment.max_episode_steps + 1):
            action, _ = model.predict(observation, deterministic=True)
            observation, reward, terminated, truncated, info = environment.step(action)
            total_reward += float(reward)
            max_gate_area = max(max_gate_area, float(observation[3]))
            if terminated or truncated:
                break

        episode_results.append(
            {
                "seed": seed,
                "steps": step_count,
                "success": bool(info.get("success", False)),
                "termination_reason": info.get("termination_reason")
                or ("time_limit" if truncated else "unknown"),
                "truncated": bool(truncated),
                "reward": total_reward,
                "gates_completed": int(info.get("gates_completed", 0)),
                "max_gate_area": max_gate_area,
                "final_gate_area": float(observation[3]),
                "geofence_violation": bool(info.get("geofence_violation", False)),
                "sensor_timeout": bool(info.get("sensor_timeout", False)),
                "final_position": [float(value) for value in info.get("position", ())],
            }
        )

    successful_steps = [result["steps"] for result in episode_results if result["success"]]
    rewards = [result["reward"] for result in episode_results]
    summary = {
        "episodes": episodes,
        "successes": len(successful_steps),
        "success_rate": len(successful_steps) / episodes,
        "mean_reward": fmean(rewards),
        "median_reward": median(rewards),
        "mean_steps_to_success": fmean(successful_steps) if successful_steps else None,
        "mean_gates_completed": fmean(result["gates_completed"] for result in episode_results),
        "geofence_violations": sum(result["geofence_violation"] for result in episode_results),
        "sensor_timeouts": sum(result["sensor_timeout"] for result in episode_results),
        "time_limit_truncations": sum(result["truncated"] for result in episode_results),
    }
    return {"summary": summary, "episodes": episode_results}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", required=True)
    parser.add_argument("--episodes", type=int, default=20)
    parser.add_argument("--seed", type=int, default=1000)
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.episodes < 1:
        parser.error("--episodes must be positive")

    model = PPO.load(args.model, device=args.device)
    environment = AsvApproachEnv()
    try:
        results = evaluate_policy(model, environment, args.episodes, args.seed)
    finally:
        environment.close()

    output = json.dumps(results, indent=2)
    print(output)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(output + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()