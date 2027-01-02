import { describe, expect, test } from "vitest";
import { readFrame } from "./frame";
import { storedBytes, storedNumbers } from "./stored";

describe("a frame", () => {
  test("reads as the numbers that Rust packed, to the last bit", () => {
    const { poses, paths, scans, lines, ...values } = readFrame(storedBytes().buffer);
    expect({
      ...values,
      poses: [...poses],
      paths: paths.map((path) => [...path]),
      lines: lines.map((line) => [...line]),
      scans: scans.map(({ points, ...scan }) => ({ ...scan, points: [...points] })),
    }).toStrictEqual(storedNumbers());
  });

  test("that is cut off anywhere is refused", () => {
    const whole = storedBytes();
    for (let length = 0; length < whole.length; length += 5) {
      expect(() => readFrame(whole.slice(0, length).buffer)).toThrow(/bytes/);
    }
  });

  test("that is longer than it says is refused", () => {
    const whole = storedBytes();
    const longer = new Uint8Array([...whole, 0, 0, 0, 0]);
    expect(() => readFrame(longer.buffer)).toThrow(
      `has ${whole.length} bytes, and ${longer.length} came`,
    );
  });

  test("of another version is refused", () => {
    const other = storedBytes();
    other[0] = 9;
    expect(() => readFrame(other.buffer)).toThrow("this one has version 9");
  });
});
