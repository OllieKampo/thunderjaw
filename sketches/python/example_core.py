import numpy as np
from math import radians
from thunderjaw.core import FrameError, FrameTree, PointCloud, Rng, Transform3

# Named as in aloy: a_to_b is the step from frame A to frame B, and chains read left to right.
world_to_body = Transform3.from_yaw_pitch_roll(radians(90), 0.0, 0.0, translation=(2.0, 1.0, 0.0))
body_to_lidar = Transform3.from_translation(0.1, 0.0, 0.4)
world_to_lidar = world_to_body * body_to_lidar

world_to_lidar.to_parent((4.0, 0.0, 0.0))         # one lidar point, in world coordinates
hits = np.random.default_rng(0).normal(size=(1000, 3))
world_to_lidar.to_parent(hits)                    # or a thousand, in one call

# Frames by name.
frames = FrameTree()
frames.add("world", "rover", world_to_body)
frames.add("rover", "rover/lidar", body_to_lidar)
frames.between("world", "rover/lidar")            # the same as world_to_lidar
try:
    frames.between("world", "rover/camera")
except FrameError as error:                       # a ValueError
    print(error)

# A seed gives the same numbers in Rust and in Python.
rng = Rng(seed=7)
rng.gaussian(0.0, 0.02)
rng.child(0).gaussian_array(0.0, 0.02, count=1000)    # its own stream, and the bulk form

# A cloud's points are a view of Rust's memory, not a copy, and read-only.
cloud = PointCloud(hits)
cloud.points[:, 2].mean()

# --- checks
assert frames.between("world", "rover/lidar") == world_to_lidar
print(world_to_lidar.to_parent((4.0, 0.0, 0.0)), world_to_lidar.to_parent(hits).shape, world_to_lidar.matrix.round(3))
p = cloud.points; print(p.flags.writeable, p.flags.owndata, np.shares_memory(p, cloud.points)); 
import gc; del cloud; gc.collect(); assert (p == hits).all()
a = Rng(7); b = Rng(7); assert (a.gaussian_array(0, 1, 5) == [b.gaussian(0, 1) for _ in range(5)]).all()
print(Rng(7).gaussian(0.0, 1.0).hex(), Rng(7).child(3).gaussian(0.0, 1.0).hex())
for bad in (lambda: world_to_lidar.to_parent([1, 2]), lambda: PointCloud([1, 2, 3]), lambda: Transform3.from_yaw_pitch_roll(0, 0, 0, (1, 2))):
    try: bad()
    except ValueError as e: print(type(e).__name__, e)
