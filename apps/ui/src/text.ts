import type { Compared, Moving, Standing } from "./frame";
import type { Condition, Fact } from "./stage";

/** A time as minutes, seconds and milliseconds: `00:12.400`. */
export function formatTime(seconds: number): string {
  const millis = Math.round(seconds * 1000);
  const part = (size: number, of: number, digits: number) =>
    (Math.floor(millis / size) % of).toString().padStart(digits, "0");
  return `${part(60_000, Number.POSITIVE_INFINITY, 2)}:${part(1000, 60, 2)}.${part(1, 1000, 3)}`;
}

/** A count with a comma at each thousand: `6,200`. */
export function formatCount(count: number): string {
  return count.toLocaleString("en-GB");
}

/** The length of a step in milliseconds, without digits that say nothing. */
export function formatLength(seconds: number): string {
  return `${Number((seconds * 1000).toPrecision(6))} ms`;
}

/** A number that stays as it is: to four digits that count, or more. */
export function formatSetting(number: number): string {
  const digits = Math.max(4, Math.ceil(Math.log10(Math.abs(number) || 1)) + 2);
  return String(Number(number.toPrecision(Math.min(digits, 17))));
}

/**
 * A number that changes all the while, always with as many digits, so that it
 * does not jump about.
 */
export function formatLive(number: number, digits = 2): string {
  // Nothing is below zero that is then none.
  return number.toFixed(digits).replace(/^-(0(\.0+)?)$/, "$1");
}

/** A place on the floor. */
export function formatPlace(x: number, y: number): string {
  return `${formatLive(x)}, ${formatLive(y)} m`;
}

/** An angle, with its degrees beside it. */
export function formatTurn(radians: number): string {
  return `${formatLive(radians)} rad (${formatLive(degrees(radians), 0)}°)`;
}

/** Where a robot is, in one line over the view. */
export function formatPose({ place: [x, y], yaw }: Moving): string {
  return `x ${formatLive(x)} m · y ${formatLive(y)} m · yaw ${formatTurn(yaw)}`;
}

function degrees(radians: number): number {
  return (radians * 180) / Math.PI;
}

/** The value of a fact with its unit, as a setting or as it changes. */
export function formatFact({ value, unit }: Fact, isLive = false): string {
  // A count has no unit, and no digits after the point.
  const write = (number: number) =>
    isLive ? formatLive(number, unit ? 2 : 0) : formatSetting(number);
  const text = [value.map(write).join(", "), unit].filter(Boolean).join(" ");
  const [angle] = value;
  return unit === "rad" && !isLive && angle !== undefined
    ? `${text} (${Number(degrees(angle).toPrecision(3))}°)`
    : text;
}

/** What came of running the run again without the window. */
export function formatComparison({ is, time, why }: Compared): string {
  switch (is) {
    case "busy":
      return "It is run again without the window.";
    case "same":
      return `The same up to ${formatTime(time)}, run again without the window.`;
    case "whole":
      return "The same to its end, run again without the window.";
    case "different":
      return `Another run from ${formatTime(time)} on: ${why}.`;
    case "failed":
      return `It can't be compared: ${why}.`;
  }
}

/** The name of a file, from a path as Windows or any other system has it. */
export function formatFile(path: string): string {
  return path.split(/[\\/]/).at(-1) ?? path;
}

const WHEN: Record<Condition["when"], string> = {
  at_end: "at the end",
  always: "all the time",
  once: "at some moment",
};

/**
 * How a condition stands, with what is asked: `5.10 m away, at most 0.01 at
 * the end`. Once the run is over, it says what the runner says.
 */
export function formatStanding(check: Condition, standing?: Standing): string {
  const { atLeast, atMost, when, unit } = check;
  const limits = [
    atLeast === null ? [] : `at least ${formatSetting(atLeast)}`,
    atMost === null ? [] : `at most ${formatSetting(atMost)}`,
  ].flat();
  const asked = `${limits.join(" and ")} ${WHEN[when]}`;
  if (!standing || standing.value === null) {
    return `${standing?.answer ?? "not measured yet"}, ${asked}`;
  }
  if (standing.answer !== null) {
    return `${standing.answer}; ${asked}`;
  }
  const { value } = standing;
  const isCount = unit === "collisions";
  const what = isCount && value === 1 ? "collision" : unit;
  return `${formatLive(value, isCount ? 0 : 2)} ${what}, ${asked}`;
}
