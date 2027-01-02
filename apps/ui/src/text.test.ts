import { expect, test } from "vitest";
import type { Moving } from "./frame";
import type { Condition } from "./stage";
import {
  formatCondition,
  formatCount,
  formatFact,
  formatFile,
  formatLength,
  formatMany,
  formatPose,
  formatRobots,
  formatSetting,
  formatStanding,
  formatTime,
  formatWhen,
} from "./text";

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
  const moving = { speed: 0, turn: 0, order: null, since: 0, collisions: 0 };
  expect(formatPose({ place: [11.9, -0.001, 0], yaw: 1.47, ...moving } as Moving)).toBe(
    "x 11.90 m · y 0.00 m · yaw 1.47 rad (84°)",
  );
});

test("a setting keeps the digits that count, and no more", () => {
  expect(formatSetting(0)).toBe("0");
  expect(formatSetting(0.1 + 0.2)).toBe("0.3");
  expect(formatSetting(0.00012345)).toBe("0.0001234");
  expect(formatSetting(12345.678)).toBe("12345.68");
});

test("a value has its unit, and an angle that stays its degrees", () => {
  const angle = { name: "", value: [0.6], unit: "rad" };
  expect(formatFact(angle)).toBe("0.6 rad (34.4°)");
  expect(formatFact(angle, true)).toBe("0.60 rad");
  expect(formatFact({ name: "", value: [1, -0.001], unit: "m" }, true)).toBe(
    "1.00, 0.00 m",
  );
  expect(formatFact({ name: "", value: [11], unit: "" }, true)).toBe("11");
});

test("a file is called by its name on every system", () => {
  expect(formatFile("/home/a/route-1.tjlog")).toBe("route-1.tjlog");
  expect(formatFile("C:\\a\\route-1.tjlog")).toBe("route-1.tjlog");
});

test("a condition says what is measured and what is asked", () => {
  const check: Condition = {
    name: "",
    unit: "collisions",
    atLeast: 1,
    atMost: 3,
    when: "always",
  };
  const asked = "at least 1 and at most 3 all the time";
  const standing = { is: "so_far", value: 1, answer: null } as const;
  expect(formatStanding(check, standing)).toBe(`1 collision, ${asked}`);
  expect(formatStanding(check, { ...standing, value: 2 })).toBe(
    `2 collisions, ${asked}`,
  );
  expect(formatStanding(check)).toBe(`not measured yet, ${asked}`);
  expect(formatCondition(check)).toBe(
    "at least 1 and at most 3 collisions all the time",
  );
  expect(formatStanding(check, { ...standing, answer: "never measured" })).toBe(
    `never measured; ${asked}`,
  );
});

test("one of something is not many", () => {
  expect(formatMany(1, "order")).toBe("1 order");
  expect(formatMany(0, "order")).toBe("0 orders");
});

test("robots are counted, with what moves them if that is one thing", () => {
  expect(formatRobots([])).toBe("0");
  expect(formatRobots(["Ackermann steering"])).toBe("1 · Ackermann steering");
  expect(formatRobots(["Ackermann steering", "Ackermann steering"])).toBe(
    "2 · Ackermann steering",
  );
  expect(formatRobots(["Ackermann steering", "Omnidirectional"])).toBe("2 of 2 kinds");
});

test("a moment goes by the calendar, and not by hours", () => {
  const at = (day: number, hour: number, minute = 0) =>
    new Date(2027, 0, day, hour, minute).getTime();
  const now = at(3, 0, 10);
  expect(formatWhen(at(3, 0, 5), now)).toBe("today, 00:05");
  expect(formatWhen(at(2, 23, 50), now)).toBe("yesterday, 23:50");
  expect(formatWhen(at(1, 23, 50), now)).toBe("1 Jan 2027");
  // A file from a computer whose clock is ahead.
  expect(formatWhen(at(5, 9), now)).toBe("5 Jan 2027");
});
