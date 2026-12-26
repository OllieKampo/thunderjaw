"""Worlds to learn in, many at once, and what runs a network that was trained in them.

The arrays here hold f32, because that is what a network takes. Everywhere else they hold f64.
"""

from thunderjaw._core.gym import Batch, Policy, PolicyLoop, Robots, Step, Tally, Task
from thunderjaw.gym.arrays import ArrayBatch, ArrayTask

__all__ = ["ArrayBatch", "ArrayTask", "Batch", "Policy", "PolicyLoop", "Robots", "Step", "Tally", "Task"]
