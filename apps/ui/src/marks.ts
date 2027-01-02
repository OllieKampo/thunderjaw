import type { Compared } from "./frame";
import type { Recording } from "./stage";

/** A moment at which there is something to see. */
export interface Place {
  /** When it is, in seconds. */
  time: number;
  /** Where to go to see it: the first step at which time can stand still. */
  step: number;
}

/**
 * Where there is something to see in a recording, in order: what this robot was
 * told and ran into, what decided a condition, and where another run parts from
 * it. Its start and its end are such places as well.
 */
export function placesOf(
  recording: Recording,
  robot: number,
  compared: Compared | null | undefined,
): Place[] {
  const { orders, collisions, results, steps, length } = recording;
  const own = [...orders, ...collisions].filter((mark) => mark.robot === robot);
  const decided = results.flatMap(({ time, step }) =>
    time === null || step === null ? [] : { time, step },
  );
  const ends = [
    { time: 0, step: 0 },
    { time: length, step: steps },
  ];
  const parts = partOf(compared) ?? [];
  return [...own, ...decided, ...ends, parts]
    .flat()
    .sort((one, other) => one.step - other.step);
}

/** Where the two runs part that were compared, if they do. */
export function partOf(compared: Compared | null | undefined): Place | undefined {
  return compared?.is === "different" ? compared : undefined;
}
