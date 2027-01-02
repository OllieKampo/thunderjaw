import { readFileSync } from "node:fs";
import { join } from "node:path";
import { type Frame, readFrame } from "./frame";
import type { Link, Source } from "./session";
import type { Recording, Stage } from "./stage";

// For tests only. Rust stores what it sends of one run, with the numbers in
// it, in `apps/shell/tests/frame.rs`.
const stored = join(import.meta.dirname, "../../shell/tests/stored");
const read = (name: string) => JSON.parse(readFileSync(join(stored, name), "utf8"));

/** The stored stage, a new one each time. */
export function storedStage(): Stage {
  return read("stage.json");
}

/** The same, as it is when the whole of that run is played back. */
export function storedPast(changed: Partial<Recording> = {}): Stage {
  const recording = { ...read("recording.json"), ...changed };
  return { ...storedStage(), recording };
}

/** The bytes of a frame of it, a new copy each time. */
export function storedBytes(): Uint8Array<ArrayBuffer> {
  return new Uint8Array(readFileSync(join(stored, "frame.bin")));
}

/** That frame, with these fields changed. */
export function storedFrame(changed: Partial<Frame> = {}): Frame {
  return { ...readFrame(storedBytes().buffer), ...changed };
}

/** The numbers in it. */
export function storedNumbers(): unknown {
  return read("frame.json");
}

const silent: Source = { async open() {}, async drawn() {}, async plot() {} };

/** A way to Rust on which nothing comes of anything. */
export const quiet: Link = {
  ...silent,
  preview: silent,
  replay: {
    ...silent,
    async open(message) {
      message("nothing");
    },
    async jump() {},
    async pace() {},
    async compare() {},
    async compareWith() {},
  },
  async watch() {},
  async tell() {},
  async handOver() {},
  async change() {},
  async startAgain() {},
  async compare() {},
  async keep() {},
  async lists() {
    return { examples: [], folder: null, recordings: [], recent: [], problem: null };
  },
  async look() {},
  async playToEnd() {},
  async play() {},
  async playBack() {},
  async pick() {
    return null;
  },
  async choose() {
    return false;
  },
  async save() {
    return null;
  },
};

/** The bytes of the stored frame with other values in its text. */
export function bytesWith(changed: Partial<Frame>): ArrayBuffer {
  const bytes = storedBytes();
  const length = new DataView(bytes.buffer).getUint32(4, true);
  const text = new TextDecoder().decode(bytes.slice(8, 8 + length));
  const other = new TextEncoder().encode(
    JSON.stringify({ ...JSON.parse(text), ...changed }),
  );
  const padded = new Uint8Array(4 * Math.ceil(other.length / 4)).fill(32);
  padded.set(other);
  const packed = new Uint8Array(bytes.length - length + padded.length);
  packed.set(bytes.slice(0, 8));
  new DataView(packed.buffer).setUint32(4, padded.length, true);
  packed.set(padded, 8);
  packed.set(bytes.slice(8 + length), 8 + padded.length);
  return packed.buffer;
}
