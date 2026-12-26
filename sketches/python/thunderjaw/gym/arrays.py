"""Tasks written in NumPy: a row for each robot, and no loop over them."""

from abc import ABC, abstractmethod

import numpy as np

from thunderjaw._core.gym import Robots, Step, Tally


class ArrayTask(ABC):
    """What to learn, as functions of `Robots`. Everything it keeps itself is a row for each robot too."""

    limit = 1000
    """How many steps an attempt has."""

    @abstractmethod
    def seen(self, robots: Robots) -> np.ndarray:
        """What the robot itself can sense."""

    def hidden(self, robots: Robots) -> np.ndarray:
        """What only training knows. Nothing, if this is left as it is."""
        return np.zeros((len(robots), 0), np.float32)

    @abstractmethod
    def reward(self, robots: Robots) -> dict[str, np.ndarray]:
        """What was earned in this step, part by part. The reward is their sum."""

    @abstractmethod
    def failed(self, robots: Robots) -> np.ndarray:
        """Whose attempt is over."""

    def targets(self, robots: Robots, actions: np.ndarray) -> np.ndarray:
        """Where each joint should go, in rad."""
        return robots.stance + 0.5 * actions

    def begin(self, robots: Robots, which: np.ndarray) -> None:
        """The marked robots have just begun again."""


class ArrayBatch:
    """Robots with a task in NumPy. It is used like a `Batch`."""

    def __init__(self, task: ArrayTask, robots: Robots):
        self.task, self.robots = task, robots
        self.limit, self.actions = task.limit, robots.positions.shape[1]
        self.ages = np.zeros(len(robots), np.int64)
        self._sums: dict[str, np.ndarray] = {}
        self._over: list[tuple[float, ...]] = []
        observations = self.reset()
        self.seen = task.seen(robots).shape[1]
        self.hidden = observations.shape[1] - self.seen

    def __len__(self) -> int:
        return len(self.robots)

    def reset(self) -> np.ndarray:
        everyone = np.ones(len(self), bool)
        self.robots.reset()
        self._begin(everyone)
        return self._look()

    def step(self, actions: np.ndarray) -> Step:
        self.robots.step(self.task.targets(self.robots, actions))
        self.ages += 1
        parts = self.task.reward(self.robots)
        for name, part in parts.items():
            self._sums.setdefault(name, np.zeros(len(self)))[:] += part
        failed = self.task.failed(self.robots)
        # A robot whose physics broke has begun again by itself.
        for robot, _, _ in self.robots.troubles():
            failed[robot] = True
        timed_out = ~failed & (self.ages >= self.limit)
        over = failed | timed_out
        observations = last = self._look()
        if over.any():
            for i in np.flatnonzero(over):
                self._over.append((failed[i], self.ages[i], *(total[i] for total in self._sums.values())))
            self.robots.reset(over.tolist())
            self._begin(over)
            observations = self._look()
        rewards = sum(parts.values(), np.zeros(len(self))).astype(np.float32)
        return Step(observations, rewards, failed, timed_out, last)

    def tally(self) -> Tally:
        over, self._over = np.array(self._over, float).reshape(len(self._over), 2 + len(self._sums)), []
        if not len(over):
            return Tally(0, 0, 0.0, 0.0, {})
        _, length, *parts = over.mean(axis=0)
        return Tally(len(over), int(over[:, 0].sum()), length, sum(parts), dict(zip(self._sums, parts)))

    def _begin(self, which: np.ndarray) -> None:
        self.ages[which] = 0
        for total in self._sums.values():
            total[which] = 0
        self.task.begin(self.robots, which)

    def _look(self) -> np.ndarray:
        parts = [self.task.seen(self.robots), self.task.hidden(self.robots)]
        return np.concatenate(parts, axis=1, dtype=np.float32, casting="same_kind")
