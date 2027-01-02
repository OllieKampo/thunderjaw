import { placesOf } from "./marks";
import { Icon, Pick } from "./parts";
import { type Replay, type Session, useSession } from "./session";
import type { Stage } from "./stage";
import { formatCount, formatTime } from "./text";

interface ControlsProps {
  replay: Replay;
  /** Which robot is selected, by its place in the list. */
  robot: number;
}

/** What the person does with the time of a recording. */
export function ReplayControls({ replay, robot }: ControlsProps) {
  const stage = useSession(replay, ({ stage }) => stage);
  const state = useSession(replay, ({ frame }) => frame?.state);
  const speed = useSession(replay, ({ frame }) => frame?.speed) ?? 1;
  const plays = state === "running";
  const speeds = stage?.speeds ?? [speed];
  return (
    <div className="controls">
      <ToMark {...{ replay, robot, stage }} at={-1} />
      <Icon
        label={plays ? "Pause" : "Play"}
        main
        off={!plays && state !== "paused"}
        press={() => replay.pace(plays ? "pause" : "resume")}
      >
        {plays ? <path d="M5 3.5v9M11 3.5v9" /> : <path d="M5 3.5v9l7-4.5z" />}
      </Icon>
      <ToMark {...{ replay, robot, stage }} at={1} />
      <Pick
        label="Speed"
        options={speeds.map((speed) => [speed, `${speed}×`] as const)}
        chosen={speed}
        off={!state}
        choose={(speed) => replay.pace({ speed })}
      />
    </div>
  );
}

interface ToMarkProps extends ControlsProps {
  stage: Stage | undefined;
  /** Whether to the one before or to the next. */
  at: -1 | 1;
}

/** Goes to the mark before or to the next one, and stands still there. */
function ToMark({ replay, robot, stage, at }: ToMarkProps) {
  const isNext = at > 0;
  const step = useSession(replay, ({ frame }) => {
    const recording = stage?.recording;
    const places = recording ? placesOf(recording, robot, frame?.compared) : [];
    const now = frame?.step ?? 0;
    return isNext
      ? places.find(({ step }) => step > now)?.step
      : places.findLast(({ step }) => step < now)?.step;
  });
  const go = async (to: number) => {
    // It would be over before anybody saw it.
    await replay.pace("pause");
    await replay.jump({ to });
  };
  return (
    <Icon
      label={isNext ? "To the next mark" : "To the mark before"}
      off={step === undefined}
      press={() => step !== undefined && go(step)}
    >
      <path d={isNext ? "M4 3.5v9l6-4.5zM12.5 3.5v9" : "M12 3.5v9L6 8zM3.5 3.5v9"} />
    </Icon>
  );
}

/** What the bar at the bottom says of a recording. */
export function ReplayFacts({ session }: { session: Session }) {
  const { replay } = session;
  const plays = useSession(replay, ({ frame }) => frame?.state === "running");
  const speed = useSession(replay, ({ frame }) => frame?.speed);
  const step = useSession(replay, ({ frame }) => frame?.step);
  const steps = useSession(replay, ({ stage }) => stage?.recording?.steps);
  const waits = useSession(session, ({ stage, frame }) => stage && (frame?.time ?? 0));
  return (
    <>
      <span className={plays ? "live" : undefined}>{plays ? "Plays" : "Stands"}</span>
      {step !== undefined && steps !== undefined && (
        <span>
          Step {formatCount(step)} of {formatCount(steps)}
        </span>
      )}
      {speed !== undefined && <span>Speed {speed}×</span>}
      {waits !== undefined && <span>World waits at {formatTime(waits)}</span>}
    </>
  );
}
