import { type PointerEvent, type ReactNode, useRef } from "react";
import { partOf, placesOf } from "./marks";
import { ENDINGS } from "./Scenarios";
import { type Replay, useSession } from "./session";
import type { Decided, Mark, Recording, Stage } from "./stage";
import { formatSetting, formatTime } from "./text";

interface Props {
  replay: Replay;
  stage: Stage;
  /** Which robot is selected, by its place in the list. */
  robot: number;
}

/** How close to a mark a press counts as one on it, in pixels. */
const CLOSE = 6;
/** How far the pointer moves before it drags, in pixels. A hand is not still. */
const STILL = 3;

/**
 * A recording from its start to its end: what the selected robot was told and
 * ran into, how each condition came out, and the moment that is shown.
 */
export function Timeline({ replay, stage, robot }: Props) {
  const { recording, checks } = stage;
  const isOwn = (mark: Mark) => mark.robot === robot;
  return (
    recording && (
      <div className="timeline">
        <div className="lanes">
          <Lane name="Orders">
            <Marks marks={recording.orders.filter(isOwn)} recording={recording} />
          </Lane>
          <Lane name="Collisions">
            <Marks
              marks={recording.collisions.filter(isOwn)}
              recording={recording}
              isHit
            />
          </Lane>
          {checks.map(({ name }, index) => (
            <Lane key={name} name={name}>
              <Result
                {...{ replay, recording, name }}
                result={recording.results[index]}
              />
            </Lane>
          ))}
          <Scale recording={recording} />
          <Cursor {...{ replay, recording, robot }} />
        </div>
      </div>
    )
  );
}

/**
 * How far along the timeline a moment is, in hundredths. Another log can part
 * from it behind its end.
 */
function along(time: number, { length }: Recording): number {
  return Math.min((100 * time) / (length || 1), 100);
}

function Lane({ name, children }: { name: string; children: ReactNode }) {
  return (
    <section className="lane" aria-label={name}>
      <h3 title={name}>{name}</h3>
      <div className="track">{children}</div>
    </section>
  );
}

interface MarksProps {
  /** Those of one robot. */
  marks: Mark[];
  recording: Recording;
  isHit?: boolean;
}

/** What happened, each up to the next of them. */
function Marks({ marks, recording, isHit }: MarksProps) {
  if (marks.length === 0) {
    return <span className="none">none</span>;
  }
  return marks.map(({ time, what, count }, index) => {
    const next = marks[index + 1]?.time ?? recording.length;
    const [left, right] = [along(time, recording), 100 - along(next, recording)];
    return (
      <span
        key={time}
        className={`mark ${isHit ? "hit" : ""}`}
        style={{ left: `${left}%`, right: `${right}%` }}
      >
        {what}
        {count > 1 && ` (the last of ${count})`}
      </span>
    );
  });
}

interface ResultProps {
  replay: Replay;
  recording: Recording;
  /** What the condition is called. */
  name: string;
  /** None if the run did not come to its end. */
  result: Decided | undefined;
}

/** How a condition came out, at the moment that decided it. */
function Result({ replay, recording, name, result }: ResultProps) {
  if (!result) {
    const [, , why] = ENDINGS[recording.is];
    return <span className="none">{why ?? "no verdict"}</span>;
  }
  const { passed, reason, time, step } = result;
  const at = along(time ?? recording.length, recording);
  // What is said of it goes where there is more room.
  const isLate = at > 50;
  const [says, colour] = ENDINGS[passed ? "passed" : "failed"];
  return (
    <span
      className={`result ${isLate ? "late" : ""}`}
      style={isLate ? { right: `${100 - at}%` } : { left: `${at}%` }}
    >
      <button
        type="button"
        className={`badge ${colour}`}
        aria-label={`What decided ${name}`}
        disabled={step === null}
        onClick={() => step !== null && replay.jump({ to: step })}
      >
        {says}
      </button>
      {reason}
    </span>
  );
}

function Scale({ recording }: { recording: Recording }) {
  const { times } = recording;
  return (
    <div className="lane scale">
      <div className="track">
        {times.map((time, index) => (
          <span
            key={time}
            className="at"
            style={{ left: `${along(time, recording)}%` }}
          >
            {formatSetting(time)}
            {index === times.length - 1 && " s"}
          </span>
        ))}
      </div>
    </div>
  );
}

interface CursorProps {
  replay: Replay;
  recording: Recording;
  robot: number;
}

/** The moment that is shown, and a way to any other: a press, or a drag. */
function Cursor({ replay, recording, robot }: CursorProps) {
  const { steps } = recording;
  const time = useSession(replay, ({ frame }) => frame?.time ?? 0);
  const step = useSession(replay, ({ frame }) => frame?.step ?? 0);
  const parts = useSession(replay, ({ frame }) => partOf(frame?.compared)?.time);
  const goTo = useLatest((to: number) => replay.jump({ to }));
  /** Where the pointer went down. */
  const down = useRef<number>(undefined);

  /** How far along the pointer is, in pixels, and how long the whole is. */
  const where = ({ clientX, currentTarget }: PointerEvent): [number, number] => {
    const { left, width } = currentTarget.getBoundingClientRect();
    return [Math.min(Math.max(clientX - left, 0), width), width || 1];
  };
  const press = (event: PointerEvent) => {
    if (event.button !== 0) {
      return;
    }
    event.currentTarget.setPointerCapture(event.pointerId);
    const [at, width] = where(event);
    const away = ({ time }: { time: number }) =>
      Math.abs((width * time) / (recording.length || 1) - at);
    const places = placesOf(recording, robot, replay.frame?.compared);
    const [nearest] = places.sort((one, other) => away(one) - away(other));
    const isClose = nearest && away(nearest) <= CLOSE;
    down.current = event.clientX;
    goTo(isClose ? nearest.step : Math.round((steps * at) / width));
  };
  const drag = (event: PointerEvent) => {
    const from = down.current;
    if (from === undefined || Math.abs(event.clientX - from) < STILL) {
      return;
    }
    // From here on, every pixel counts.
    down.current = Number.POSITIVE_INFINITY;
    const [at, width] = where(event);
    goTo(Math.round((steps * at) / width));
  };
  const letGo = () => {
    down.current = undefined;
  };
  return (
    // The thumb of an `input` is never just where its value is, as the marks are.
    <div
      className="cursor"
      role="slider"
      tabIndex={0}
      aria-label="Moment"
      aria-valuemin={0}
      aria-valuemax={steps}
      aria-valuenow={step}
      aria-valuetext={formatTime(time)}
      onPointerDown={press}
      onPointerMove={drag}
      onPointerUp={letGo}
      onPointerCancel={letGo}
    >
      {parts !== undefined && (
        <i className="line other" style={{ left: `${along(parts, recording)}%` }}>
          <span className="says">they part</span>
        </i>
      )}
      <i className="line" style={{ left: `${along(time, recording)}%` }}>
        <span className="says">{formatTime(time)}</span>
      </i>
    </div>
  );
}

/**
 * Does this with the newest of what it is called with, once the one before is
 * done. What comes in between is left out.
 */
function useLatest<T>(act: (value: T) => Promise<unknown>): (value: T) => void {
  const next = useRef<{ value: T } | undefined>(undefined);
  const isBusy = useRef(false);
  return async (value) => {
    next.current = { value };
    if (isBusy.current) {
      return;
    }
    isBusy.current = true;
    while (next.current) {
      const { value } = next.current;
      next.current = undefined;
      await act(value);
    }
    isBusy.current = false;
  };
}
