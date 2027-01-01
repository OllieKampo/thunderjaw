import { type ReactNode, useSyncExternalStore } from "react";
import type { Session } from "./session";
import { formatCount, formatLength, formatTime } from "./text";
import { useTheme } from "./theme";
import { View } from "./View";

/** Everything in the window: the bar at the top, the view and the status bar. */
export function Shell({ session }: { session: Session }) {
  const [theme, switchTheme] = useTheme();
  const other = theme === "light" ? "dark" : "light";
  return (
    <div className="shell">
      <header className="top">
        <span className="brand">Thunderjaw</span>
        <span className="tab">World</span>
        <Controls session={session} />
        <span className="clock">
          <small>Sim time</small>
          <Clock session={session} />
        </span>
        <Icon label={`Switch to the ${other} theme`} press={switchTheme}>
          <circle cx="8" cy="8" r="5" />
          <path d="M8 3a5 5 0 0 0 0 10z" fill="currentColor" />
        </Icon>
      </header>
      <View session={session} theme={theme} />
      <StatusBar session={session} />
    </div>
  );
}

/**
 * One value of the newest frame, or of the session. Whoever calls this is
 * drawn again only when that value changes, so one that changes with every
 * frame belongs in a component of its own.
 */
function useSession<T>(session: Session, pick: (session: Session) => T): T {
  return useSyncExternalStore(session.subscribe, () => pick(session));
}

function Controls({ session }: { session: Session }) {
  const paused = useSession(session, ({ frame }) => frame?.paused);
  const step = useSession(session, ({ frame }) => frame?.stepLength) ?? 0;
  const label = paused ? "Resume" : "Pause";
  const order = paused ? "resume" : "pause";
  return (
    <div className="controls">
      <Icon
        label={label}
        main
        off={paused === undefined}
        press={() => session.tell({ clock: order })}
      >
        {paused ? <path d="M5 3.5v9l7-4.5z" /> : <path d="M5 3.5v9M11 3.5v9" />}
      </Icon>
      <Icon
        label="One step"
        off={!paused}
        press={() => session.tell({ clock: { advance: step } })}
      >
        <path d="M4 3.5v9l6-4.5zM12.5 3.5v9" />
      </Icon>
    </div>
  );
}

function Clock({ session }: { session: Session }) {
  const time = useSession(session, ({ frame }) => frame?.time ?? 0);
  return <time>{formatTime(time)}</time>;
}

function StatusBar({ session }: { session: Session }) {
  const paused = useSession(session, ({ frame }) => frame?.paused);
  const problem = useSession(session, (session) => session.problem);
  const state = paused === undefined ? "Starting" : paused ? "Paused" : "Running";
  return (
    <footer className="status">
      <span className={paused === false ? "live" : undefined}>{state}</span>
      <StepCount session={session} />
      <span>Release {__RELEASE__}</span>
      {problem && (
        <span className="problem" role="alert">
          {problem}
        </span>
      )}
    </footer>
  );
}

function StepCount({ session }: { session: Session }) {
  const step = useSession(session, ({ frame }) => frame?.step ?? 0);
  const length = useSession(session, ({ frame }) => frame?.stepLength ?? 0);
  return (
    <span>
      Step {formatCount(step)} of {formatLength(length)}
    </span>
  );
}

interface IconProps {
  label: string;
  /** The one that is used most, in the colour of controls. */
  main?: boolean;
  off?: boolean;
  press: () => void;
  /** Lines in a square of 16. */
  children: ReactNode;
}

function Icon({ label, main, off, press, children }: IconProps) {
  return (
    <button
      type="button"
      className={main ? "icon main" : "icon"}
      aria-label={label}
      title={label}
      disabled={off}
      onClick={press}
    >
      <svg viewBox="0 0 16 16" aria-hidden="true">
        {children}
      </svg>
    </button>
  );
}
