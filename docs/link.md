# thunderjaw-link

An outside system drives a simulated robot through `thunderjaw-link`. Three rules are fixed now, because they shape the simulator from its first release:

- **Commands enter through one door.** The app's own controls and an outside system use the same command interface, so anything a person can do in the app, an outside system can do.
- **The simulator runs headless and owns its clock.** An outside system can run it faster than real time, pause it and step it, and every message back carries simulation time.
- **A simulated robot looks like a real one.** Goals and velocity commands go in; pose, status and sensor data come out. Ground truth is available on a separate channel that a real robot would not have.

**Decided (22 December 2026).** The command, telemetry and clock message types live in `thunderjaw-core`, and `thunderjaw-link` depends on `core` alone. The server that steps a simulation sits behind a feature of `link`. A real robot's driver can then speak the same protocol without compiling the simulator, which is what the third rule needs. The architecture diagram in the [overview](overview.md#architecture) draws `link` on top of `sim` with a dashed arrow, which is the server feature, and a solid arrow from link straight to core. The features are called sim and mavlink (decided 25 December 2026).

Many real robots are controlled through MAVLink. If the simulator speaks MAVLink too, an outside system drives a simulated robot and a real one through one integration, which is why link keeps a MAVLink bridge.

**Decided (22 December 2026).** The wire protocol for `thunderjaw-link` is Thunderjaw's own versioned schema. It carries everything 0.11.0 lists, including maps, point clouds, joint state and the simulator clock, which MAVLink's common dialect has no messages for. MAVLink becomes an optional bridge for the half it does cover: heartbeat, velocity commands, goals and basic telemetry. That is also the half a ground station wants, and the bridge is where a system that speaks MAVLink plugs in. MAVLink plus custom messages was the other option. Decided (25 December 2026): the schema is defined once in Rust and carried as length-prefixed frames, both ends must have the same schema number, and the bridge arrives in 0.11.0 and maps places, speeds, pause and telemetry.

To settle before 0.11.0: the command level (velocity, waypoints or task-level goals), how many robots one connection handles, and whether an outside system may read ground truth.

Release 0.11.0, shipped after 0.10.0; work on it may start any time after 0.2.0 (decided 21 December 2026). The crate is an interface.

| Part | Type | What it does |
| --- | --- | --- |
| Commands | `Command` | Velocity, waypoint, goal and clock control, the same type, defined in core, that the shell's controls and scenario scripts send from 0.2.0 (waypoints and goals from 0.4.0), mapped to the wire |
| Telemetry | `Telemetry`, `GroundTruth` | Pose, status and sensor data out, stamped with simulation time; true state on a separate channel |
| Sessions | `Session`, `Server` | One connection drives one or more robots, and the server steps the simulation |
| Transport | `Wire` | Anything that reads and writes bytes, such as TCP, a serial line or a pipe (decided 25 December 2026). It carries Thunderjaw's own versioned schema, the native protocol; MAVLink is an optional bridge for the half it covers (decided 22 December 2026) |

- **Clock control.** An outside system can pause the simulation, advance it one step at a time, or let it run faster than real time. A session can also hold the clock. The simulation then waits for it at every step, which makes a run with an outside system in the loop repeatable (decided 25 December 2026).
- **Several robots.** One scenario holds several robots, each addressed by its own id. From 0.11.0 each robot shows up in the others' lidar and collision checks, so robots can steer round each other (decided 22 December 2026).
- **Messages between robots.** Posts and messages of a program's own go through the simulator's [radio](sim.md#radio-between-robots-radiors) if the scenario has one, also when each robot is driven by another program (decided 1 January 2027). One session can drive several robots, and a message may reach only some of them, so it says which robot heard it. The wire between a program and the server itself loses nothing. MAVLink has no words for such messages, so the bridge leaves them out.
- **Limits.** A velocity command goes straight to the robot's model. A waypoint or goal command needs a planner and a path tracker to act on it. `link` depends only on `core`, where the command, telemetry and clock message types live (decided 22 December 2026); the server that steps a simulation sits behind a feature of `link`, and `nav` is not needed at all, because what robots post on the frontier board lives in core too (decided 25 December 2026). The planner and tracker are joined in `thunderjaw-nav`'s Navigator (decided on 19 December 2026, gap G1), so the program that hosts the server hands goal commands to a Navigator and explore commands to its Explorer. It was decided on 21 December 2026 that goal and explore commands, this hand-off and a Python client for link all join 0.11.0; the hand-off is the Pilot in nav (decided 25 December 2026).

**Decided (25 December 2026):** the schema is defined once in Rust, and a message travels as its length and then the message as `postcard` writes it. Both ends first say the number of their schema, and they talk only if it is the same. `link` runs on the threads of the standard library and not on `tokio`. If an outside system needs it, an async client behind an optional `tokio` feature joins later, with the same messages and the same server.

An order that a robot cannot carry out is refused when it is given. A speed counts for half a second unless the session holds the clock, so a robot stops when its program dies. A program that reads too slowly misses readings and is told how many, and it holds nobody up. There is no password, and a server listens on its own machine only unless it is told otherwise. The MAVLink bridge ships in 0.11.0 as an ordinary session: places, speeds, pause and disarm come in, and heartbeats, positions, attitudes and failures go out.

## Modules

The wire protocol sits behind a transport trait, so the command and telemetry types can be built and tested before the schema's encoding is fixed.

**Decided (22 December 2026).** The command, telemetry and clock message types live in `thunderjaw-core`, and `thunderjaw-link` depends on `core` alone. The server that steps a simulation sits behind a `sim` feature, so a real robot's driver can speak the protocol without compiling the simulator. What robots post on the frontier board lives in core too, so link has no nav feature (decided 25 December 2026).

**Decided (22 December 2026).** The native protocol is Thunderjaw's own versioned schema, and MAVLink is an optional bridge for the half it covers: heartbeat, velocity commands, goals and basic telemetry. Decided (25 December 2026): the schema is defined once in Rust and carried as length-prefixed frames, both ends must have the same schema number, and the bridge is a module beside it behind a `mavlink` feature.

```text
message.rs       Ask, Tell, Hello, Wants, Welcome and the schema's number; they hold core's Command, Telemetry, GroundTruth, Post and Message
wire.rs          Wire: anything that reads and writes bytes; the greeting and the frames
session.rs       Session: one program's connection, driving one or more robots; it can hold the clock
host.rs          Host: accepts sessions and passes messages on; the driver of a real robot can use it too
server.rs        Server: a Host that steps a Run (feature: sim)
mavlink.rs       Bridge: a session on one side and MAVLink over UDP on the other (feature: mavlink)
```
