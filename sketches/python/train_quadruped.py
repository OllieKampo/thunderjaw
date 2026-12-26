"""How `policies/quadruped.safetensors` was made. It needs `thunderjaw[rsl-rl]`, and 20 minutes on 4 cores.

    python train_quadruped.py runs/walk
"""

import sys
from pathlib import Path

import torch

from thunderjaw import gym, sim
from thunderjaw.gym import rsl_rl

MODEL = Path(__file__).parents[1] / "crates/thunderjaw-dynamics/tests/models/quadruped.xml"


def quadruped(**changes) -> sim.Dynamic:
    return sim.Dynamic(MODEL, leave_out=["own contact"], posture="stand", gains=(10.0, 0.3), **changes)


def walk() -> gym.Task:
    # A robot of 2.8 kg walks slower than the usual ones of 12 kg, so its speeds are told apart more finely.
    return gym.Task.quadruped_velocity(
        quadruped(),
        commands={"most": [0.8, 0.4, 1.0]},
        rewards={"near": 0.3},
        randomizer={"load": [0.0, 0.3]},
    )


if __name__ == "__main__":
    folder = Path(sys.argv[1])
    folder.mkdir(parents=True)
    torch.manual_seed(1)
    batch = gym.Batch(walk(), 2048, seed=1)
    runner = rsl_rl.OnPolicyRunner(rsl_rl.Envs(batch), rsl_rl.ppo(hidden=(256, 128, 64)), str(folder))
    rsl_rl.keep_record(runner, folder / "training.jsonl")
    runner.learn(300, init_at_random_ep_len=True)
    rsl_rl.policy(runner).save(folder / "quadruped.safetensors")
