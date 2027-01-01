import { expect, test } from "vitest";
import type { Moving } from "./frame";
import { formatCount, formatLength, formatPose, formatTime } from "./text";

test("a time rounds to a millisecond, and the seconds never read 60", () => {
  expect(formatTime(0)).toBe("00:00.000");
  expect(formatTime(12.4)).toBe("00:12.400");
  expect(formatTime(59.9996)).toBe("01:00.000");
  expect(formatTime(7261.002)).toBe("121:01.002");
});

test("a count and a length read as in the drawing", () => {
  expect(formatCount(1234567)).toBe("1,234,567");
  expect(formatLength(0.002)).toBe("2 ms");
  expect(formatLength(1 / 60)).toBe("16.6667 ms");
});

test("a pose has its angle in degrees too, and no zero below zero", () => {
  const moving = { velocity: [0, 0], turn: 0, order: null, since: 0, collisions: 0 };
  expect(formatPose({ place: [11.9, -0.001, 0], yaw: 1.47, ...moving } as Moving)).toBe(
    "x 11.90 m · y 0.00 m · yaw 1.47 rad (84°)",
  );
});
