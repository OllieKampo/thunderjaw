import { Icon, Pick } from "./parts";
import { type Session, useSession } from "./session";

interface Props {
  session: Session;
  /** Whether the run waits, because the window shows something else. */
  waits: boolean;
}

/** What the person does with the time of the run. */
export function Controls({ session, waits }: Props) {
  const is = useSession(session, ({ frame }) => frame?.state);
  const state = waits ? undefined : is;
  const stage = useSession(session, ({ stage }) => stage);
  const speed = useSession(session, ({ frame }) => frame?.speed) ?? 1;
  const paused = state === "paused";
  const goes = paused || state === "running";
  const label = paused ? "Resume" : "Pause";
  const order = paused ? "resume" : "pause";
  const speeds = stage?.speeds ?? [speed];
  return (
    <div className="controls">
      <Icon
        label="Start again"
        // Once the run has ended, there is nothing else to press.
        main={state !== undefined && !goes && state !== "behind"}
        off={!state}
        press={() => session.startAgain()}
      >
        <path d="M3.5 8a4.5 4.5 0 1 0 1.6-3.4M5.2 1.8v3h3" />
      </Icon>
      <Icon label={label} main off={!goes} press={() => session.tell({ clock: order })}>
        {paused ? <path d="M5 3.5v9l7-4.5z" /> : <path d="M5 3.5v9M11 3.5v9" />}
      </Icon>
      <Icon
        label="One step"
        off={!paused}
        press={() => session.tell({ clock: { advance: stage?.step ?? 0 } })}
      >
        <path d="M4 3.5v9l6-4.5zM12.5 3.5v9" />
      </Icon>
      <Pick
        label="Speed"
        options={speeds.map((speed) => [speed, `${speed}×`] as const)}
        chosen={speed}
        off={!state}
        choose={(speed) => session.tell({ clock: { speed } })}
      />
    </div>
  );
}

/** Keeps a recording of the run, which then has all of it. */
export function Record({ session, waits }: Props) {
  const isThere = useSession(session, ({ frame }) => frame !== undefined);
  const isKept = useSession(session, ({ frame }) => Boolean(frame?.recording));
  return (
    <Icon
      label={isKept ? "This run is recorded" : "Record this run, from its start"}
      on={isKept}
      off={!isThere || isKept || waits}
      press={() => session.keep()}
    >
      <circle cx="8" cy="8" r="3.5" />
    </Icon>
  );
}
