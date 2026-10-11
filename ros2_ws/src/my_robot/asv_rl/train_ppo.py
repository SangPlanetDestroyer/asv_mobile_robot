"""Train a PPO policy in the running, paused Gazebo environment."""

import argparse
from pathlib import Path

from stable_baselines3 import PPO

from asv_rl.gym_env import AsvApproachEnv


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--total-timesteps", type=int, default=100_000)
    parser.add_argument("--output", default="models/asv_approach")
    parser.add_argument("--device", default="cpu")
    args = parser.parse_args()

    Path(args.output).parent.mkdir(parents=True, exist_ok=True)
    environment = AsvApproachEnv()
    try:
        model = PPO(
            "MlpPolicy",
            environment,
            verbose=1,
            n_steps=512,
            batch_size=64,
            device=args.device,
        )
        model.learn(total_timesteps=args.total_timesteps)
        model.save(args.output)
    finally:
        environment.close()


if __name__ == "__main__":
    main()