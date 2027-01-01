import { describe, expect, test } from "vitest";
import { readFrame } from "./frame";
import { storedBytes, storedNumbers } from "./stored-frame";

describe("a frame", () => {
  test("reads as the numbers that Rust packed, to the last bit", () => {
    const { markers, points, ...rest } = readFrame(storedBytes().buffer);
    expect({ markers: [...markers], points: [...points], ...rest }).toStrictEqual(
      storedNumbers(),
    );
  });

  test("that is cut off anywhere is refused", () => {
    const whole = storedBytes();
    for (let length = 0; length < whole.length; length++) {
      expect(() => readFrame(whole.slice(0, length).buffer)).toThrow(/bytes/);
    }
  });

  test("that is longer than it says is refused", () => {
    const longer = new Uint8Array([...storedBytes(), 0, 0, 0, 0]);
    expect(() => readFrame(longer.buffer)).toThrow("has 152 bytes, and 156 came");
  });

  test("of another version is refused", () => {
    const other = storedBytes();
    other[0] = 9;
    expect(() => readFrame(other.buffer)).toThrow("this one has version 9");
  });
});
