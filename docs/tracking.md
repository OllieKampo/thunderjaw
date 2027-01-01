# thunderjaw-tracking

Release 0.3.0. A `Tracker` takes the detections of one time step and returns the current tracks, each with an identity that persists. It follows several targets through misses, false alarms and crossings.

**Decided (23 December 2026):** a detection and a track are paired by how likely they belong together, and confirmed tracks choose before tentative ones. A track is confirmed by evidence, worked out from how often the sensor sees a target and how much clutter it reports, and a confirmed track is dropped after a time without a detection. The gate keeps 99.9 percent of true pairings. Nearest and global nearest neighbour are one step with two solvers. The target motion models live in `filters`, and `TrackedObject`, which planners and the app get, lives in `core`. The caller moves detections into a still frame first. The score of a run is part of this crate. In Python, the tracker takes the three ready-made target models.

Each call runs five stages in order:

1. Predict every track forward to the time of the detections, using its filter and motion model.
2. Gate: rule out track and detection pairs that are too far apart to be the same object.
3. Associate: decide which detection, if any, each track receives. Confirmed tracks choose first, and tentative tracks from what is left.
4. Update each matched track's filter with its detection.
5. Manage tracks: start new ones from unmatched detections, weigh the evidence for each, confirm and delete.

## Modules

A `Tracker` takes the detections of one time step and returns the current tracks.

```text
models.rs        TargetModel: how a track starts from its first detection, for each target model in filters
assign.rs        Costs and the Assignment trait: Greedy (nearest neighbour), Hungarian (global nearest neighbour);
                 Jonker-Volgenant and auction later
track.rs         Track, TrackId, TrackStatus (tentative, confirmed, lost)
tracker.rs       Tracker, track start and deletion rules
score.rs         Score: swaps, false tracks, missed targets and position error against true paths
```

## Motion models (`models.rs`)

A target's motion model says how it is expected to move between detections. The models themselves live in the filters crate, and this crate adds only how a track starts from its first detection.

| Model | State | Assumes | Suits |
| --- | --- | --- | --- |
| Constant velocity | Position, velocity | Velocity changes only by small random accelerations | Walkers, vehicles on straight paths |
| Constant acceleration | Position, velocity, acceleration | Acceleration changes only by small random jerks | Targets that speed up and brake |
| Coordinated turn | Position, velocity, turn rate | Constant speed and constant turn rate | Turning vehicles and aircraft |

- **How it works.** The first two are linear and run in a plain Kalman filter. Coordinated turn is nonlinear and runs in the EKF or UKF.
- **Parameters.** Each model has one process-noise strength, which sets how much manoeuvre the tracker tolerates before a track lags.
- **Limits.** A track uses one model for its whole life. Switching between models as a target manoeuvres is the interacting multiple model method, deferred until after 1.0.0.
- **Follows.** Li and Jilkov, "Survey of maneuvering target tracking. Part I: dynamic models" (2003).

## Gating (`gate.rs`)

Gating removes impossible pairings cheaply before association.

$$d^{2} = y^{\top}S^{- 1}y\; \leq \;\gamma$$

- **How it works.** For a track and a detection, y is the gap between the detection and the track's predicted measurement, and S is that gap's expected covariance from the filter. The distance d is small when the detection lies inside the track's uncertainty ellipse. A pair is kept when the squared distance is under a threshold.
- **Parameters.** The gate probability, 99.9 percent by default. The threshold follows from the chi-square distribution: 13.82 keeps 99.9 percent of true pairings for a 2D measurement. At 99 percent, one true detection in a hundred is refused, and each one starts a second track beside the first.
- **Limits.** A gate too tight loses manoeuvring targets, and a gate too loose lets false alarms in.

## Nearest-neighbour association (the Greedy solver in `assign.rs`)

- **How it works.** Pairs are taken in order of increasing cost, the most likely pair first. Each track gets its best gated detection, and a detection is used once.
- **Limits.** Greedy choices go wrong when two targets are close: one track takes the other's detection and identities swap. It is the baseline the app compares against.

## Global nearest neighbour (the Hungarian solver in `assign.rs`)

Chooses all pairings together so that the total cost is smallest.

- **How it works.** A cost matrix holds, for each gated track and detection pair, how unlikely it is that they belong together. That counts the distance and also how sure the track is, so a vague track cannot win a detection only because its ellipse is wide. A track may go unmatched, at the cost of a miss. An assignment solver finds the one-to-one matching with the lowest total cost.
- **Decided (19 December 2026).** Three solvers sit behind one assignment interface. Hungarian ships in 0.3.0. Jonker-Volgenant and auction join before 1.0.0, in a release not yet chosen, and are tested against Hungarian for the same total cost, because several sets of pairs can share the lowest cost (decided 23 December 2026). The interface is public and not hidden inside the tracker, because assignment also serves other problems such as multi-robot task allocation.
- **Limits.** It still commits to one answer each step and cannot revise it later. In dense false alarms, methods that weigh several pairings (JPDA) do better, and JPDA is deferred until after 1.0.0.
- **Follows.** Kuhn (1955) and Munkres (1957) for the Hungarian method; Jonker and Volgenant (1987); Bertsekas (1988) for the auction algorithm; Blackman and Popoli, *Design and Analysis of Modern Tracking Systems* (1999).

## Readings of more than one kind

**Decided (1 January 2027):** the tracker of 0.3.0 takes readings of any kind, and not places alone, so that it need not change after 0.4.0 publishes it. A radar gives a direction, a distance and a speed, and a camera only a direction. The details below are proposals.

- **How it works.** A reading comes with its measurement model from `filters`. The model knows where the sensor stands, so such a reading is not moved into another frame first. Pairs are gated and priced in the reading's own numbers, and the clutter is a density in those too. A `Detection` is the case in which the reading is a place.
- **What a sensor can see now** is told with each step. A track that may be in view, for how unsure its place is, can be given a reading. It is charged with a miss only if it should be in view. So a narrow camera never counts against the tracks beside its picture.
- **Starting a track** takes a reading with a distance. A direction alone can only add to a track that is there.
- **How long a track is kept** has to outlast the slowest sensor. With a radar that turns once a second, the usual 1 s is too short.
- **Limits.** Nearby targets in a precise picture can be tied to the wrong tracks, and the tracker cannot take that back.

Two groups of four drones flew through each other at 10 m/s, 300 m from the station, with 12 m from one to the next. This is in how many of 100 runs some drone's number changed:

| Station | Runs |
| --- | --- |
| Radar alone, direction and distance | 21 |
| The same, by a tracker that takes the radar's own numbers | 19 |
| Radar that also measures speed | 2 |
| The same with a camera that turns and zooms | 15 |

Measured in a copy of the trial code on 1 January 2027: 70 s each, seeds 0 to 99, with the settings of [Sky watch](demos.md#sky-watch-050), the demo in 0.5.0 that is the first to need such readings. With its six drones and the radar alone, a tracker that takes the radar's own numbers was 7.30 m off, and one that takes places only 7.34 m.

## When the solver matters

At a single crossing it does not. What keeps two walkers apart there is where each one is going, which is part of the cost, and not who chooses first. It matters where targets stay close together, so that one wrong choice takes the next one's detection. How often a target's number changed in a run of 20 s, on average:

| Targets | Greedy | Hungarian |
| --- | --- | --- |
| Six walkers whose ways cross near one point | 0.22 | 0.20 |
| Three pairs side by side, 0.6 m apart | 1.20 | 0.52 |
| Two rows of four, 0.8 m apart, that pass through each other | 6.42 | 2.00 |

Measured in the trial code on 1 January 2027: 60 runs each, seeds 0 to 59, ten scans a second that see a target nine times in ten, with a deviation of 0.2 m and five false alarms within 20 m. In the third scene the Hungarian solver kept every number in half of the runs, and the greedy one in 5 of 60. That scene is the Crossing targets [demo](demos.md#supporting-demos).

## Track management (`track.rs`, `tracker.rs`)

Decides when a track is born, trusted and dropped.

- **How it works.** An unmatched detection starts a tentative track with a wide velocity uncertainty. Each detection adds to the evidence that the track is a real target, and each miss takes some away. The amounts come from how likely the detection was, how often the sensor sees a target and how much clutter it reports. A tentative track is confirmed once the evidence is strong enough, and dropped once it is weak. A confirmed track is marked lost and removed after a time without a detection.
- **Parameters.** How often the sensor sees a target, how much clutter it reports, the evidence that confirms a track and that drops one, the time after which a confirmed track is lost (1 second by default), and the fastest a target is expected to move, which gives the starting covariance.
- **Takes and gives.** Takes `Detection` values, or [readings of another kind](#readings-of-more-than-one-kind). Gives `Track` values with an id, a status, a state estimate and a covariance, and each one as a small TrackedObject for planners and the app. Detections must already be in a frame that stands still.
- **Limits.** Each target gives at most one detection per step, so large objects that return many points must be clustered first. Tracks never merge or split. A target that is hidden behind something counts as missed.
- **The score.** The 0.3.0 gate is judged by a score that this crate keeps: identity swaps, false tracks, missed targets and the mean position error, against the simulator's true target paths.
