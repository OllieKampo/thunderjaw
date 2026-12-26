# thunderjaw-control

Release 0.4.0. Two general controllers hold a system at a setpoint, and two path trackers steer a robot along a `Path`. Each controller holds only its settings, never allocates after it is built, and builds `no_std`.

**Decided (23 December 2026):** a robot's speed comes from its path, so a tracker has no target speed and refuses a path without speeds. The two trackers share one trait, `Tracker`, which the Navigator takes, and `Pid` and `Lqr` are plain types. What a controller remembers is a value beside its settings. An `Lqr` takes any function that steps the state, and its prices can be given as how far off each number may be. A system that nothing can hold is refused. A delay can be set in both trackers for a robot that reacts late, and pure pursuit turns on the spot when the path is behind the robot, unless it is a car.

| Controller | Type | Takes | Gives | Suits |
| --- | --- | --- | --- | --- |
| PID | `Pid` | A setpoint and a measurement of one quantity | One command | Single loops: wheel speed, heading, a joint angle |
| LQR | `Lqr` | The full state and a target state | A vector of commands | Balancing several coupled quantities at once, as on the cart-pole |
| Pure pursuit | `PurePursuit` | The robot's pose and a path | A `VelocityCommand` | Differential-drive and Ackermann robots, and the quadrotor; forgiving of rough paths |
| Stanley | `Stanley` | The pose of the rear axle and a path | A `VelocityCommand`: the speed, and the turn rate its steering angle gives | Ackermann robots that must stay close to the line |

## Modules

Controllers hold their settings only, and what they remember is a value beside them. They never allocate after construction. Decided (23 December 2026). The choices are on the planning, control and nav pages.

```text
pid.rs           Pid, with anti-windup and derivative filtering, and PidState
linear.rs        Linear: how a system answers to a push, from any step function or from textbook rates
riccati.rs       solves the discrete Riccati equation by doubling
lqr.rs           Lqr, and price, which makes its prices from how far off each number may be
dynamic.rs       the Lqr and its model with sizes set at run time (feature alloc)
tracking/
├── following.rs    Following: a path being driven, and the robot's place on it; the Tracker trait
├── pure_pursuit.rs    also flies the quadrotor
└── stanley.rs    keeps a car's rear axle on the path
```

## PID (`Pid`)

The standard single-loop controller: push in proportion to the error, to how long it has lasted, and to how fast it is changing.

$$u = K_{p}\,e + K_{i}\inte\,dt + K_{d}\,\frac{de}{dt}$$

- **How it works.** The proportional term reacts to the present error, the integral term removes a steady offset, and the derivative term damps the approach.
- **Anti-windup.** When the output hits its limit, the integral stops growing in the direction that would push further past it. Without this, the integral builds up during saturation and causes a large overshoot afterward.
- **Derivative filtering.** As proposed, the derivative is taken on the measurement and not on the error, so a step in the setpoint causes no spike, and it passes through a first-order low-pass filter.
- **Parameters.** Three gains, output limits, how long the derivative filter smooths over, and whether the number is an angle. A push that is known to be needed can be handed over at each step.
- **Limits.** One input and one output, no model, and gains found by hand. It copes badly with delay and with quantities that affect each other.
- **Follows.** Åström and Murray, *Feedback Systems* (2008).

## LQR (`Lqr`)

The best linear feedback for a linear model, given a stated trade between error and effort.

$$u = - K\,(x - x_{\text{ref}}),\qquad K = \left( R + B^{\top}PB \right)^{- 1}B^{\top}PA,\qquad P = A^{\top}PA - A^{\top}PB\,\left( R + B^{\top}PB \right)^{- 1}B^{\top}PA + Q$$

- **How it works.** The model is a pair of matrices A and B that say how the state evolves and how the commands act. Q prices state error and R prices command effort. Solving the Riccati equation for P gives the gain K once, when the controller is built. Each step is then one matrix product.
- **Decided (23 December 2026).** The Riccati equation is solved by doubling, where each round looks twice as many steps ahead as the one before. The cart-pole takes 12 rounds in place of 758, and `f32` loses 10 to 100 times less. It needs no extra dependencies and works `no_std`. Two helpers give the model: one finds A and B around a state from any function that steps it, and one turns the A and B of a textbook, which give rates, into steps.
- **What it is for.** Balancing the pendulum and the cart-pole upright, where a PID loop on one variable cannot hold two.
- **Limits.** It needs the full state, so it is usually paired with a Kalman filter. It is valid only near the point the model was linearised at: it balances the cart-pole but cannot swing it up. It knows nothing of command limits, which is what model predictive control adds after 1.0.0.
- **Follows.** Anderson and Moore, *Optimal Control: Linear Quadratic Methods* (1990).

## Pure pursuit (`tracking/pure_pursuit.rs`)

Chase a point a little way ahead on the path.

$$\kappa = \frac{2\sin\alpha}{L_{d}}$$

- **How it works.** Find the point on the path one lookahead distance L_d ahead. α is the angle from the robot's heading to that point, and κ is the curvature of the arc that reaches it. A differential-drive robot turns at its speed times κ. An Ackermann robot sets the steering angle whose turning circle has that curvature.
- **Parameters.** How far ahead it looks, as a time and a least distance (0.5 seconds and 0.2 m by default), how fast a robot may turn on the spot, and the robot's delay. The speed comes from the path, and so does slowing for bends. When the robot has arrived is for the Navigator to say.
- **Limits.** A long lookahead cuts corners and a short one oscillates. It does not control the heading at the goal, and it never drives back. A car keeps to its path only where the bends are no tighter than the circle it can drive.
- **Follows.** Coulter, "Implementation of the pure pursuit path tracking algorithm" (1992).

## Stanley (`tracking/stanley.rs`)

Steer to remove the heading error and the sideways error together.

$$\delta = \psi_{e} + \arctan\left( \frac{k\,e}{k_{s} + v} \right)$$

- **How it works.** The tracker works out where the front axle would be, and which way its wheels would point, if the rear axle were on the path. ψ_e is the angle between the wheels' heading and that direction, e is the sideways distance from the front axle to that place, v is the speed, k is the gain and k_s is a small constant that keeps the term finite at low speed. The steering angle δ is their sum, clamped to the steering limit. It is sent as a VelocityCommand, the speed with the turn rate that δ gives on the robot's wheelbase, so both trackers hand the Navigator the same type. Decided (23 December 2026): the rear axle keeps to the path, because that is where a car's pose is. With the front axle on it, as in the paper, a car drives 13 cm inside a circle of 1 m and stops half a metre short.
- **What it gives.** The sideways error shrinks at a rate that does not depend on speed, so it comes back to the line soon after a push. On smoothed paths in trial code, pure pursuit still kept closer to the line.
- **Limits.** It is designed for an Ackermann robot driving forward. It uses the path's direction, so it needs a smooth path and reacts late to a sharp bend, having no lookahead.
- **Follows.** Hoffmann, Tomlin, Montemerlo and Thrun, "Autonomous automobile trajectory tracking for off-road driving" (2007).

## Limits shared by the trackers

A tracker follows its path blindly. It does not look at obstacles, so an obstacle that appears on the path is handled by planning again, or from 0.9.0 by the dynamic window planner.

## Later

Model predictive control is deferred until after 1.0.0, as the milestones lists.
