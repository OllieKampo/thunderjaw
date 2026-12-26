"""Contact against textbook answers: slopes, friction, rolling and falling, with both solvers."""

import time

import numpy as np

from thunderjaw import sim
from thunderjaw.core import Shape, Transform3
from thunderjaw.dynamics import ArticulatedBody, Impulses, Inertia, Machine, Motion, Motor, Push, Reach, Soft, State

G, DT = 9.81, 0.002
SOLVERS = {"hard": Impulses(), "soft": Soft(grip=100.0)}


def thing(shape, inertia, friction, contact):
    body = ArticulatedBody("thing", inertia)
    body.cover("it", shape, friction=friction)
    return Machine(body, contact=contact)


def slope(angle):
    """Ground that rises along x, from a NumPy array."""
    world, x = sim.World(), np.arange(0, 12.01, 0.25)
    world.set_terrain(np.tile(x * np.tan(angle), (17, 1)), cell=0.25, corner=(-6.0, -2.0))
    return world


def on(world, x, up, angle):
    height, normal = world.ground_at(x, 0.0)
    return Transform3.from_yaw_pitch_roll(0.0, -angle, 0.0, (x, 0, height) + normal * up)


box, ball = Shape.box((0.4, 0.3, 0.2)), Shape.sphere(0.1)
for name, contact in SOLVERS.items():
    # --- 1. a box on a slope stays if the slope is less steep than its friction, and slides if not
    for degrees, friction in [(20, 0.4), (20, 0.3), (35, 0.75), (35, 0.65), (10, 0.0)]:
        angle = np.radians(degrees)
        world, machine = slope(angle), thing(box, Inertia.box(2.0, (0.4, 0.3, 0.2)), friction, contact)
        # Soft contact has to sink in before it holds, so the first moment does not count.
        motion = machine.step(Motion(State(on(world, 2.0, 0.1, angle), [])), dt=DT, steps=100, world=world)
        before = np.linalg.norm(motion.state.linear)
        gained = np.linalg.norm(machine.step(motion, dt=DT, steps=400, world=world).state.linear) - before
        pull = max(np.sin(angle) - friction * np.cos(angle), 0.0) * G
        print(f"{name}: {degrees}° and friction {friction}: {gained / 0.8:.4f} m/s², by the book {pull:.4f}")
        # A soft box rattles as it slides and grips a little less. On one flat side that is as much
        # as in MuJoCo, and here more, because the box lies on many triangles at once.
        assert abs(gained / 0.8 - pull) < 0.002 + (0.0 if name == "hard" else 0.015) * friction * np.cos(angle) * G

    # --- 2. a ball rolls down it at five sevenths of what it would slide at
    angle = np.radians(15)
    world, machine = slope(angle), thing(ball, Inertia.sphere(1.0, 0.1), 0.9, contact)
    end = machine.step(Motion(State(on(world, 2.0, 0.1, 0.0), [])), dt=DT, steps=500, world=world).state
    speed = np.linalg.norm(end.pose.matrix[:3, :3] @ end.linear)
    print(f"{name}: a ball rolls at {speed:.4f} m/s after a second, by the book {5 / 7 * G * np.sin(angle):.4f}")
    assert np.isclose(speed, 5 / 7 * G * np.sin(angle), rtol=0.01)
    assert np.isclose(speed, np.linalg.norm(end.angular) * 0.1, rtol=0.01)

    # --- 3. a box that is thrown along the floor stops after v² / 2μg, and hardly turns on the way
    machine = thing(box, Inertia.box(2.0, (0.4, 0.3, 0.2)), 0.5, contact)
    end = machine.step(Motion(State(Transform3.from_translation(0, 0, 0.1), [], linear=(2.0, 1.0, 0.0))), dt=DT, steps=1000)
    way = np.linalg.norm(end.state.pose.translation[:2])
    print(f"{name}: thrown along the floor it slides {way:.4f} m, by the book {5 / (2 * 0.5 * G):.4f}, and turns by {end.state.pose.matrix[1, 0]:.4f}")
    assert np.isclose(way, 5 / (2 * 0.5 * G), rtol=0.01) and abs(end.state.pose.matrix[1, 0]) < (1e-3 if name == "hard" else 0.03)
    assert np.isclose(sum(touch.force[2] for touch in end.contacts), 2.0 * G, rtol=1e-6)

# --- 4. a motor on its own: a crane that lifts, holds, and gives in when the load is too heavy
crane = ArticulatedBody("post")
crane.add("arm", Inertia.capsule(1.0, 0.02, 0.5).at(Transform3.from_translation(0, 0, -0.25)), axis=(0, 1, 0), range=(-1.5, 1.5))
crane.mark("hook", onto="arm", at=Transform3.from_translation(0, 0, -0.5))
winch = Machine(crane, Motor((400.0, 20.0), peak=8.0))
up = winch.step(Motion(State(Transform3.identity(), [0.0])), [-1.0], dt=DT, steps=2000)
sag = -1.0 - up.state.positions[0]
assert np.isclose(up.torques[0], -G * 0.25 * np.sin(1.0 + sag), rtol=1e-3) and abs(sag * 400) - abs(up.torques[0]) < 1e-3
heavy = winch.step(up, [-1.0], dt=DT, steps=3000, pushes=[Push("hook", (0, 0, -30.0))])
print(f"the crane sags by {abs(sag):.4f} rad, and under 30 N its motor gives {heavy.torques[0]:.3f} N·m and it hangs at {heavy.state.positions[0]:.3f}")
assert abs(heavy.torques[0]) <= 8.0 and heavy.state.positions[0] > -0.6

# --- 5. places that joints can reach are found again
arm, rng = ArticulatedBody("table"), np.random.default_rng(4)
for i, axis in enumerate([(0, 0, 1), (0, 1, 0), (0, 1, 0), (1, 0, 0), (0, 1, 0), (1, 0, 0)]):
    arm.add(f"{i}", Inertia.sphere(0.5, 0.05), axis=axis, onto=f"{i - 1}" if i else None, at=Transform3.from_translation(0, 0, 0.2), range=(-2.6, 2.6))
arm.mark("hand", onto="5", at=Transform3.from_translation(0, 0, 0.1))
found, spent = 0, time.perf_counter()
for _ in range(500):
    there = rng.uniform(-2.4, 2.4, 6)
    goal = arm.look(State(Transform3.identity(), there)).pose("hand")
    reached = Reach().solve(arm, State(Transform3.identity(), there + rng.normal(0, 0.3, 6)), {"hand": goal})
    got = arm.look(State(Transform3.identity(), reached.positions)).pose("hand")
    found += reached.done
    assert not reached.done or np.abs(got.matrix - goal.matrix).max() < 3e-4
print(f"the hand reached {found} of 500 poses, in {(time.perf_counter() - spent) / 500 * 1e6:.0f} µs each")
assert found > 475

# --- 6. what is wrong is said
for wrong, says in [
    (lambda: Machine(crane, [Motor(), Motor()]), "2 motors given, and the body has 1"),
    (lambda: Machine(crane).step(up, [0.0], dt=DT), "arm"),
    (lambda: winch.step(up, [0.0, 1.0], dt=DT), "2 targets given"),
    (lambda: winch.step(up, [np.nan], dt=DT), "finite"),
    (lambda: Machine(crane, contact=3), "Impulses or a Soft"),
    (lambda: sim.World().set_terrain([[0.0, np.inf]], cell=0.1), "finite heights"),
    (lambda: crane.set_friction(0.5, "wheel"), "wheel"),
]:
    try:
        wrong()
    except (ValueError, TypeError) as error:
        assert says in str(error), error
    else:
        raise AssertionError(says)
print("every wrong call was refused, and said why")
