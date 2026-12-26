"""Trains with RSL-RL, which has to be installed: `pip install thunderjaw[rsl-rl]`.

    batch = gym.Batch(gym.Task.cart_pole(), 256)
    runner = OnPolicyRunner(Envs(batch), ppo(), "runs/first")
    runner.learn(100)
    policy(runner).save("cart_pole.safetensors")
"""

import json
from pathlib import Path

import numpy as np
import torch
from rsl_rl.env import VecEnv
from rsl_rl.runners import OnPolicyRunner
from tensordict import TensorDict

from thunderjaw.gym import ArrayBatch, Batch, Policy, Task

__all__ = ["Envs", "OnPolicyRunner", "keep_record", "policy", "ppo"]


class Envs(VecEnv):
    """A batch as RSL-RL wants it: tensors that share the memory of the arrays."""

    def __init__(self, batch: Batch | ArrayBatch, device: str = "cpu"):
        self.batch, self.device = batch, device
        self.num_envs, self.num_actions, self.max_episode_length = len(batch), batch.actions, batch.limit
        task = getattr(batch, "task", None)
        self.cfg = {"task": task.to_toml() if isinstance(task, Task) else type(task).__name__}
        self._now = self._groups(batch.reset())

    @property
    def episode_length_buf(self) -> torch.Tensor:
        return torch.from_numpy(np.asarray(self.batch.ages, np.int64))

    @episode_length_buf.setter
    def episode_length_buf(self, ages: torch.Tensor) -> None:
        self.batch.ages = ages.cpu().numpy()

    def get_observations(self) -> TensorDict:
        return self._now

    def step(self, actions: torch.Tensor) -> tuple[TensorDict, torch.Tensor, torch.Tensor, dict]:
        step = self.batch.step(actions.cpu().numpy())
        self._now = self._groups(step.observations)
        failed, timed_out, rewards = (self._tensor(array) for array in (step.failed, step.timed_out, step.rewards))
        extras = {"time_outs": timed_out, "final_obs": self._groups(step.last)}
        return self._now, rewards, (failed | timed_out).long(), extras

    def _tensor(self, array: np.ndarray) -> torch.Tensor:
        return torch.from_numpy(array).to(self.device)

    def _groups(self, rows: np.ndarray) -> TensorDict:
        # The robot sees the first part of a row, and training all of it.
        rows = self._tensor(rows)
        return TensorDict({"seen": rows[:, : self.batch.seen], "all": rows}, batch_size=[len(self.batch)])


def ppo(hidden: tuple[int, ...] = (512, 256, 128), steps: int = 24, **algorithm) -> dict:
    """Settings for `OnPolicyRunner` that suit the tasks here. What is given goes to PPO itself."""
    network = {"class_name": "MLPModel", "hidden_dims": list(hidden), "activation": "elu", "obs_normalization": True}
    spread = {"class_name": "GaussianDistribution", "init_std": 1.0}
    usual = {"class_name": "PPO", "learning_rate": 1e-3, "schedule": "adaptive", "desired_kl": 0.01, "entropy_coef": 0.005}
    return {
        "num_steps_per_env": steps,
        "save_interval": 100,
        "obs_groups": {"actor": ["seen"], "critic": ["all"]},
        "actor": network | {"distribution_cfg": spread},
        "critic": dict(network),
        "algorithm": usual | algorithm,
    }


def policy(runner: OnPolicyRunner) -> Policy:
    """What has been learnt so far, for a robot or for `Policy.save`."""
    model = runner.alg.get_policy()
    norm, layers = model.obs_normalizer, [layer for layer in model.mlp if isinstance(layer, torch.nn.Linear)]
    array = lambda tensor: tensor.detach().cpu().numpy()
    mean, scale = array(norm.mean), array(1 / (norm.std + norm.eps))
    return Policy(runner.env.batch.task, mean, scale, [(array(layer.weight), array(layer.bias)) for layer in layers])


def keep_record(runner: OnPolicyRunner, path: str | Path) -> None:
    """Writes a line for every round of training, with how the attempts in it went, for `lab.Training`."""
    file = open(path, "x", encoding="utf-8")
    env = runner.env

    def write(line: dict) -> None:
        file.write(json.dumps(line) + "\n")
        file.flush()

    def add(runner: OnPolicyRunner, round: int, losses: dict, _: dict) -> None:
        tally = env.batch.tally()
        scores = {"reward": tally.reward, "length": tally.length, "failed": tally.failed / tally.episodes} if tally.episodes else {}
        steps = (round + 1) * runner.cfg["num_steps_per_env"] * env.num_envs
        write({"round": round, "steps": steps, "episodes": tally.episodes, "scores": scores, "terms": tally.terms, "losses": losses})

    write({"lab": 1, "training": {"env": env.cfg, "envs": env.num_envs, "settings": _plain(runner.cfg)}})
    runner.iteration_callbacks.append(add)


def _plain(value):
    """Without anything that JSON cannot hold."""
    if isinstance(value, dict):
        return {name: _plain(inner) for name, inner in value.items()}
    if isinstance(value, list | tuple):
        return [_plain(inner) for inner in value]
    return value if isinstance(value, str | int | float | bool | None) else str(value)
