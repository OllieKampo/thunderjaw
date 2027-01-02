import { type PointerEvent, useRef } from "react";
import { placesOf } from "./marks";
import { type Replay, useSession } from "./session";
import type { Recording, Stage } from "./stage";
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

/** A recording from its start to its end, and the moment that is shown. */
export function Timeline({ replay, stage, robot }: Props) {
  const { recording } = stage;
  return (
    recording && (
      <div className="timeline">
        <div className="lanes">
          <Scale recording={recording} />
          <Cursor {...{ replay, recording, robot }} />
        </div>
      </div>
    )
  );
}

/** How far along the timeline a moment is. */
function along(time: number, { length }: Recording): string {
  return `${(100 * time) / (length || 1)}%`;
}

function Scale({ recording }: { recording: Recording }) {
  const { times } = recording;
  return (
    <div className="lane scale">
      <div className="track">
        {times.map((time, index) => (
          <span key={time} className="at" style={{ left: along(time, recording) }}>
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
    const [nearest] = placesOf(recording, robot).sort(
      (one, other) => away(one) - away(other),
    );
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
      <i className="line" style={{ left: along(time, recording) }}>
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
