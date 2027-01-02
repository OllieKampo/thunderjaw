import type { Fact, Triple } from "./stage";

/**
 * What the window shows at one moment, as Rust sent it.
 *
 * The layout is the one of `Frame` in `apps/shell/src/frame.rs`, which has a
 * table of it and says more of each field. What is read is in `f64`, and what
 * is drawn in `f32`, measured from the stage's origin. The arrays lie over the
 * bytes that came, without a copy.
 */
export interface Frame extends Values {
  /** Seven numbers for each robot: x, y, z, then the rotation as x, y, z, w. */
  poses: Float32Array;
  /** The way that each robot went, up to where it is, three numbers a point. */
  paths: Float32Array[];
  /** What each lidar saw last. */
  scans: Scan[];
  /**
   * The lines of the plots, those of the first one first. Each point has its
   * time and how much it was then.
   */
  lines: Float32Array[];
}

/** What is read at one moment. Times are in seconds since the start. */
interface Values {
  /** By which Rust is told that it was drawn. */
  number: number;
  /** Steps since the start. */
  step: number;
  time: number;
  /** How many seconds pass in a real one. */
  speed: number;
  /** `behind` is a run that was started again and has to catch up. */
  state: "running" | "paused" | "behind" | "passed" | "failed" | "over" | "broken";
  robots: Moving[];
  /** The last that came from each sensor. */
  sensors: ({ time: number; facts: Fact[] } | null)[];
  checks: Standing[];
  /** How many lines of the script are behind it. */
  given: number;
  /** The newest of what happened, the last of it at the end. */
  events: { time: number; robot: number; what: string }[];
  /** The file that this run is recorded in. */
  recording: string | null;
  /** The plots of a robot, if the window asked for them. None in Replay. */
  plots: Plot[];
  /** What came of running it again without the window, if anybody asked. */
  compared: Compared | null;
  problem: string | null;
}

/** How a robot moves, in the world, in metres, radians and seconds. */
export interface Moving {
  place: Triple;
  yaw: number;
  /** Whichever way it goes. */
  speed: number;
  turn: number;
  order: string | null;
  since: number;
  collisions: number;
}

/** A plot of one quantity over the time of the run. */
export interface Plot {
  name: string;
  unit: string;
  /** The round numbers of its height, from its bottom to its top. */
  heights: number[];
  /** The round moments within the time so far. */
  times: number[];
  lines: Plotted[];
}

/** A point of a line: the time, and how much it was then. */
export type Spot = [number, number];

/** A line of a plot. `ordered` stays until its next point. */
export interface Plotted {
  name: string;
  kind: "true" | "ordered" | "counted" | "measured";
}

/**
 * What came of running the run again from its log, without the window, or of
 * comparing it with another log.
 */
export interface Compared {
  /** The other log. Null if the run was run again. */
  with: string | null;
  /** `whole` is the same to the end, and `same` as far as the log went. */
  is: "busy" | "same" | "whole" | "different" | "failed";
  /** Up to when they are the same, or when they part. */
  time: number;
  /** The same as a number of steps, or in Replay the moment to go to for it. */
  step: number;
  /** What is different then, or why they cannot be compared. */
  why: string | null;
  /** The sensors whose readings were not compared. */
  leftOut: string[];
}

/** How a condition of the scenario stands. */
export interface Standing {
  is: "open" | "so_far" | "passed" | "failed";
  value: number | null;
  /** What the runner says of it at the end. */
  answer: string | null;
}

export interface Scan {
  /** Which sensor, by its place in the list. */
  sensor: number;
  /** How many beams met something. */
  hits: number;
  /** Where the lidar was, then the ends of those beams, then of the others. */
  points: Float32Array;
}

/** The layout that this reads. `Frame::VERSION` in Rust is the same number. */
export const VERSION = 3;

const HEAD = 8;
export const POSE = 7;
const POINT = 3;
const SPOT = 2;

/** How many there are of everything that is drawn. */
interface Counts {
  robots: number;
  paths: number[];
  /** Of each scan: the sensor, the hits and the misses. */
  scans: Triple[];
  lines: number[];
}

/** Takes a frame apart. Throws if the bytes are not one that it knows. */
export function readFrame(bytes: ArrayBuffer): Frame {
  const has = bytes.byteLength;
  const head = new DataView(bytes);
  if (has < HEAD) {
    throw new Error(`a frame has at least ${HEAD} bytes, and this one has ${has}`);
  }
  const version = head.getUint32(0, true);
  if (version !== VERSION) {
    throw new Error(
      `the window reads frames of version ${VERSION}, and this one has version ${version}`,
    );
  }
  let at = HEAD + head.getUint32(4, true);
  if (has < at) {
    throw new Error(`the text of the frame ends at ${at} bytes, and ${has} came`);
  }
  const text = new TextDecoder().decode(new Uint8Array(bytes, HEAD, at - HEAD));
  const { counts, ...values } = JSON.parse(text) as Values & { counts: Counts };

  const points = (count: number) => count * POINT;
  const sizes = [
    counts.robots * POSE,
    ...counts.paths.map(points),
    ...counts.scans.map(([, hits, misses]) => points(1 + hits + misses)),
    ...counts.lines.map((count) => count * SPOT),
  ];
  const whole = at + 4 * sizes.reduce((sum, size) => sum + size, 0);
  if (has !== whole) {
    throw new Error(`the frame says that it has ${whole} bytes, and ${has} came`);
  }
  // Every system that the app runs on is little-endian, as the bytes are.
  const arrays = sizes.map((size) => {
    const array = new Float32Array(bytes, at, size);
    at += 4 * size;
    return array;
  });
  const [poses = new Float32Array(), ...rest] = arrays;
  const scans = rest.splice(counts.paths.length);
  const lines = scans.splice(counts.scans.length);
  return {
    ...values,
    poses,
    paths: rest,
    scans: scans.map((points, index) => {
      const [sensor, hits] = counts.scans[index] ?? [0, 0];
      return { sensor, hits, points };
    }),
    lines,
  };
}
