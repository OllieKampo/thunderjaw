import { type ReactNode, useEffect } from "react";
import type { Plot, Plotted, Spot } from "./frame";
import { useSession, type Watched } from "./session";
import type { Stage } from "./stage";
import { formatSetting } from "./text";

interface Props {
  session: Watched;
  stage: Stage;
  /** Which robot is selected, by its place in the list. */
  robot: number;
}

/** How the selected robot drives, and how far its sensors are off. */
export function Plots({ session, stage, robot }: Props) {
  // They come for as long as they are looked at. A scenario may have no robot
  // at all.
  const about = stage.robots[robot];
  const plotted = about ? robot : null;
  useEffect(() => {
    session.plot(plotted);
  }, [session, plotted]);
  useEffect(
    () => () => {
      session.plot(null);
    },
    [session],
  );
  // Those of a run go on with each frame. Those of a recording stand still, and
  // only the line at the moment moves.
  const { recording } = stage;
  const frame = useSession(session, ({ frame }) => (recording ? undefined : frame));
  const length = recording?.length ?? frame?.time ?? 0;
  const lines = recording?.lines ?? frame?.lines.map(spotsOf) ?? [];
  let next = 0;
  return (
    <div className="columns plots">
      {(recording ?? frame)?.plots.map((plot) => {
        const first = next;
        next += plot.lines.length;
        return (
          <Chart
            key={plot.name}
            plot={plot}
            lines={lines.slice(first, next)}
            length={length}
            takenOver={about?.takenOver ?? []}
          >
            {recording && <Now session={session} length={length} />}
          </Chart>
        );
      })}
    </div>
  );
}

/** The points of a line, as a frame has them. */
function spotsOf(line: Float32Array): Spot[] {
  const count = line.length / 2;
  return Array.from({ length: count }, (_, at) => [
    line[2 * at] ?? 0,
    line[2 * at + 1] ?? 0,
  ]);
}

/** The moment that is shown, in a plot of this length. */
function Now({ session, length }: { session: Watched; length: number }) {
  const now = useSession(session, ({ frame }) => frame?.time ?? 0);
  return now < length && <path className="now" d={`M${along(now, length)} 0V100`} />;
}

/** How far along a plot of this length a moment is, in hundredths. */
function along(time: number, length: number): number {
  return (100 * time) / (length || 1);
}

interface ChartProps {
  plot: Plot;
  /** The points of each of its lines. */
  lines: Spot[][];
  /** Where it ends at the right, in seconds. */
  length: number;
  takenOver: number[];
  /** What lies over the lines. */
  children: ReactNode;
}

/** One plot. It is as wide as there is room, and what is written in it is not. */
function Chart({ plot, lines: spots, length, takenOver, children }: ChartProps) {
  const { name, unit, heights, times, lines } = plot;
  const [bottom = 0] = heights;
  const top = heights.at(-1) ?? 1;
  // In hundredths of the plot, from its left and from its top.
  const x = (time: number) => along(time, length);
  const y = (value: number) => (100 * (top - value)) / (top - bottom);
  const points = spots.map((line) =>
    line.map(([time, value]): Spot => [x(time), y(value)]),
  );
  return (
    <figure className="plot" aria-label={`${name}, ${unit}`}>
      <figcaption>
        <h3>
          {name}, <span>{unit}</span>
        </h3>
        {lines.map(({ name, kind }) => (
          <span key={name}>
            <i className={`key ${kind}`} />
            {name}
          </span>
        ))}
      </figcaption>
      <div className="area">
        {/* Dots would not be round in the other one, which is pulled wide. */}
        <svg aria-hidden="true">
          {lines.map(
            ({ name, kind }, index) =>
              kind === "measured" &&
              points[index]?.map(([along, up], at) => (
                <circle
                  // By its own time, which stays as the others move on.
                  key={`${name} ${spots[index]?.[at]?.[0]}`}
                  cx={`${along}%`}
                  cy={`${up}%`}
                  r="1.7"
                />
              )),
          )}
        </svg>
        <svg viewBox="0 0 100 100" preserveAspectRatio="none" aria-hidden="true">
          <path className="grid" d={heights.map((at) => `M0 ${y(at)}H100`).join("")} />
          {takenOver.map((time) => (
            <path key={time} className="taken" d={`M${x(time)} 0V100`}>
              <title>You took over</title>
            </path>
          ))}
          {lines
            .map(({ name, kind }, index) => (
              <path key={name} className={kind} d={wayOf(kind, points[index])} />
            ))
            // The first one comes last, and so lies over the others.
            .reverse()}
          {children}
        </svg>
        {heights.map((at) => (
          <span key={at} className="height" style={{ top: `${y(at)}%` }}>
            {formatSetting(at)}
          </span>
        ))}
        {times.map((at, index) => (
          <span key={at} className="time" style={{ left: `${x(at)}%` }}>
            {formatSetting(at)}
            {index === times.length - 1 && " s"}
          </span>
        ))}
      </div>
    </figure>
  );
}

/** What draws a line of this kind through these points. */
function wayOf(kind: Plotted["kind"], points: Spot[] = []): string {
  if (kind === "measured") {
    return "";
  }
  const way = points.map(([x, y], index) => {
    const [along, up] = [x.toFixed(2), y.toFixed(2)];
    const isStep = kind === "ordered" && index > 0;
    return isStep ? `H${along}V${up}` : `${index > 0 ? "L" : "M"}${along} ${up}`;
  });
  return way.join("");
}
