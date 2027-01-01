/**
 * What the window shows at one moment, as Rust sent it.
 *
 * The layout is the one of `Frame` in `apps/shell/src/frame.rs`, which has a
 * table of it. What is read is in `f64`, and what is drawn in `f32`, measured
 * from `origin`. The arrays lie over the bytes that came, without a copy.
 */
export interface Frame {
  /** By which Rust is told that it was drawn. */
  number: number;
  /** Steps since the start. */
  step: number;
  /** In seconds. */
  time: number;
  /** In seconds. */
  stepLength: number;
  paused: boolean;
  /** The place in the world that the markers and the points are measured from. */
  origin: [number, number, number];
  /** Seven numbers each: x, y, z, then the rotation as x, y, z, w. */
  markers: Float32Array;
  /** Three numbers each: x, y, z. */
  points: Float32Array;
}

/** The layout that this reads. `Frame::VERSION` in Rust is the same number. */
export const VERSION = 1;

const HEAD = 72;
export const MARKER = 7;
const POINT = 3;

/** Takes a frame apart. Throws if the bytes are not one that it knows. */
export function readFrame(bytes: ArrayBuffer): Frame {
  if (bytes.byteLength < HEAD) {
    throw new Error(
      `a frame has at least ${HEAD} bytes, and this one has ${bytes.byteLength}`,
    );
  }
  const head = new DataView(bytes);
  const version = head.getUint32(0, true);
  if (version !== VERSION) {
    throw new Error(
      `the window reads frames of version ${VERSION}, and this one has version ${version}`,
    );
  }
  const markers = head.getUint32(8, true) * MARKER;
  const points = head.getUint32(12, true) * POINT;
  const whole = HEAD + 4 * (markers + points);
  if (bytes.byteLength !== whole) {
    throw new Error(
      `the frame says that it has ${whole} bytes, and ${bytes.byteLength} came`,
    );
  }
  const read = (at: number) => head.getFloat64(at, true);
  return {
    number: read(16),
    step: read(24),
    time: read(32),
    stepLength: read(40),
    paused: head.getUint32(4, true) === 1,
    origin: [read(48), read(56), read(64)],
    // Every system that the app runs on is little-endian, as the bytes are.
    markers: new Float32Array(bytes, HEAD, markers),
    points: new Float32Array(bytes, HEAD + 4 * markers, points),
  };
}
