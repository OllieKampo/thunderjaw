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
