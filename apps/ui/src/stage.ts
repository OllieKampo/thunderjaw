/**
 * What stands still while a scenario is played, as Rust sends it at the start
 * and after each change of it. The fields are those of `Stage` in
 * `apps/shell/src/stage.rs`, which says more of each.
 *
 * Places are in metres from `origin`.
 */
export interface Stage {
  name: string;
  /** As text, for a number here is exact only up to 2^53. */
  seed: string;
  /** In seconds, like every time. */
  step: number;
  /** How long the run takes. */
  length: Fact;
  /** Whether nobody set anything to other than the scenario's file has. */
  asInTheFile: boolean;
  /** The speeds to pick from, as seconds of the run in one real second. */
  speeds: number[];
  /** The place in the world that everything drawn is measured from. */
  origin: Triple;
  /** The corners of the box that holds all there is to see. */
  bounds: [Triple, Triple];
  /** How long, wide and high that box is. */
  size: Triple;
  /** The middle of its floor, in the world and not from `origin`. */
  middle: [number, number];
  solids: Part[];
  robots: Robot[];
  sensors: Sensor[];
  script: Line[];
  checks: Condition[];
}

export type Triple = [number, number, number];

/** x, y, z, then the rotation as x, y, z, w. */
export type Place = [number, number, number, number, number, number, number];

/** A solid, or a part of a robot's body, which is placed on the robot. */
export interface Part {
  shape: Shape;
  at: Place;
}

export type Shape =
  | { box: { size: Triple } }
  | { sphere: { radius: number } }
  | { cylinder: { radius: number; height: number } }
  | { capsule: { radius: number; height: number } };

export interface Robot {
  name: string;
  kind: string;
  driver: Driver;
  /** When the person took it over from the script, in seconds. */
  takenOver: number[];
  /**
   * What the arrow keys tell it: with Shift or without, then back, neither or
   * ahead, then right, neither or left.
   */
  keys: Action[][][];
  body: Part[];
  facts: Fact[];
  /** The way that the script takes it, once Rust has found it. */
  route: Triple[];
  /** Where it is on that way as each of its orders comes. */
  marks: Triple[];
}

/** Who drives a robot: the scenario's script, or the person at the window. */
export type Driver = "script" | "person";

/** What a robot can be told: `Action` in `core`. */
export type Action =
  | "stop"
  | { velocity: { forward: number; sideways: number; up: number; turn: number } };

export interface Sensor {
  name: string;
  /** The robot that it is on, by its place in the list. */
  robot: number;
  kind: string;
  /** How many readings it gives a second. */
  hz: number;
  at: Place;
  facts: Fact[];
}

/** A number, or a few that belong together, with a name and a unit. */
export interface Fact {
  name: string;
  value: number[];
  unit: string;
  /** How far the person can change it, if at all. */
  range?: { from: number; to: number; step: number };
}

/** A line of the script. */
export interface Line {
  time: number;
  robot: number;
  order: string;
  /** Whether it does not count, because a person drives the robot then. */
  leftOut: boolean;
}

/** Something that has to be true for the run to pass. */
export interface Condition {
  name: string;
  unit: string;
  atMost: number | null;
  atLeast: number | null;
  when: "at_end" | "always" | "once";
}

/**
 * What the window looks at, the same once more with something changed in it,
 * why there is nothing to see, or that nothing was opened yet.
 */
export type Looks =
  { stage: Stage } | { again: Stage } | { refused: string } | "nothing";
