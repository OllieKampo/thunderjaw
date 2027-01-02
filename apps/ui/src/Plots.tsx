import { useEffect } from "react";
import type { Plot, Plotted } from "./frame";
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
  // They come with the frames for as long as they are looked at. A scenario
  // may have no robot at all.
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
  const frame = useSession(session, ({ frame }) => frame);
  let next = 0;
  return (
    <div className="columns plots">
      {frame?.plots.map((plot) => {
        const first = next;
        next += plot.lines.length;
        return (
          <Chart
            key={plot.name}
            plot={plot}
            spots={frame.lines.slice(first, next)}
            now={frame.time}
            length={stage.recording?.length ?? frame.time}
            takenOver={about?.takenOver ?? []}
          />
        );
      })}
    </div>
  );
}

interface ChartProps {
  plot: Plot;
  /** The points of each of its lines: the time, then how much it was. */
  spots: Float32Array[];
  now: number;
  /** Where it ends at the right. */
  length: number;
  takenOver: number[];
}

/** One plot. It is as wide as there is room, and what is written in it is not. */
function Chart({ plot, spots, now, length, takenOver }: ChartProps) {
  const { name, unit, heights, times, lines } = plot;
  const [bottom = 0] = heights;
  const top = heights.at(-1) ?? 1;
  // In hundredths of the plot, from its left and from its top.
  const x = (time: number) => (100 * time) / (length || 1);
  const y = (value: number) => (100 * (top - value)) / (top - bottom);
  const points = lines.map((_, index) => {
    const all = spots[index] ?? new Float32Array();
    return Array.from({ length: all.length / 2 }, (_, at): [number, number] => [
      x(all[2 * at] ?? 0),
      y(all[2 * at + 1] ?? 0),
    ]);
  });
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
                  key={`${name} ${spots[index]?.[2 * at]}`}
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
          {now < length && <path className="now" d={`M${x(now)} 0V100`} />}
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
function wayOf(kind: Plotted["kind"], points: [number, number][] = []): string {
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
