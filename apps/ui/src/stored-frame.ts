import { readFileSync } from "node:fs";
import { join } from "node:path";

// For tests only. Rust packs this frame, with these numbers, in
// `apps/shell/tests/frame.rs`.
const stored = join(import.meta.dirname, "../../shell/tests/stored");

/** The bytes of the stored frame, a new copy each time. */
export function storedBytes(): Uint8Array<ArrayBuffer> {
  return new Uint8Array(readFileSync(join(stored, "frame.bin")));
}

/** The numbers in it. */
export function storedNumbers(): unknown {
  return JSON.parse(readFileSync(join(stored, "frame.json"), "utf8"));
}
