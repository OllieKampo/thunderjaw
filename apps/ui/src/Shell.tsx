import { type ReactNode, useState } from "react";
import { Details } from "./Details";
import { Dock } from "./Dock";
import type { Frame } from "./frame";
import { Icon, Pick } from "./parts";
import { SceneTree, type Selection } from "./SceneTree";
import { LAYERS } from "./scene";
import { type Session, useSession } from "./session";
import { formatCount, formatLength, formatTime } from "./text";
import { useTheme } from "./theme";
import { View } from "./View";

const WORKSPACES = [["simulator", "Simulator"]] as const;

/** Everything in the window. */
export function Shell({ session }: { session: Session }) {
  const [theme, switchTheme] = useTheme();
  const other = theme === "light" ? "dark" : "light";
  const [layers, show] = useState(LAYERS);
  const [selected, select] = useState<Selection>({
    what: "robot",
    robot: 0,
    sensor: 0,
  });
  return (
    <div className="shell">
      <header className="top">
        <span className="brand">Thunderjaw</span>
        {/* It lists the workspaces that have a view, and so far that is one. */}
        <Pick
          label="Workspace"
          className="workspace"
          options={WORKSPACES}
          chosen="simulator"
          choose={() => {}}
        />
        <nav className="tabs" aria-label="Views">
          <button type="button" className="tab" aria-pressed>
            World
          </button>
        </nav>
        <Name session={session} />
        <Controls session={session} />
        <span className="clock">
          <small>Sim time</small>
          <Clock session={session} />
        </span>
        <State session={session} />
        <Icon label={`Switch to the ${other} theme`} press={switchTheme}>
          <circle cx="8" cy="8" r="5" />
          <path d="M8 3a5 5 0 0 0 0 10z" fill="currentColor" />
        </Icon>
      </header>
      <div className="middle">
        <Side name="scene" at="left">
          {(fold) => (
            <SceneTree {...{ session, selected, select, layers, show, fold }} />
          )}
        </Side>
        <View {...{ session, theme, layers }} selected={selected.robot} />
        <Dock session={session} />
        <Side name="values" at="right">
          {(fold) => <Details {...{ session, selected, fold }} />}
        </Side>
      </div>
      <StatusBar session={session} />
    </div>
  );
}

interface SideProps {
  name: string;
  at: "left" | "right";
  /** What is in it, with the button that folds it away. */
  children: (fold: ReactNode) => ReactNode;
}

/** A panel at one side, which folds away for a wider view. */
function Side({ name, at, children }: SideProps) {
  const [isOpen, open] = useState(true);
  const left = <path d="M10 4L6 8l4 4" />;
  const right = <path d="M6 4l4 4-4 4" />;
  const button = (
    <Icon
      small
      label={`${isOpen ? "Hide" : "Show"} the ${name}`}
      press={() => open(!isOpen)}
    >
      {isOpen === (at === "left") ? left : right}
    </Icon>
  );
  return (
    <aside className={`side ${at} ${isOpen ? "" : "folded"}`} aria-label={name}>
      {isOpen ? children(button) : button}
    </aside>
  );
}

function Name({ session }: { session: Session }) {
  const stage = useSession(session, ({ stage }) => stage);
  return (
    <span className="name">{stage ? `${stage.name} · seed ${stage.seed}` : ""}</span>
  );
}

function Controls({ session }: { session: Session }) {
  const state = useSession(session, ({ frame }) => frame?.state);
  const step = useSession(session, ({ stage }) => stage?.step) ?? 0;
  const paused = state === "paused";
  const goes = paused || state === "running";
  const label = paused ? "Resume" : "Pause";
  const order = paused ? "resume" : "pause";
  return (
    <div className="controls">
      <Icon label={label} main off={!goes} press={() => session.tell({ clock: order })}>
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

/** What the window calls each state of a run, and in which colour. */
const STATES: Record<Frame["state"], [string, string]> = {
  running: ["Running", "open"],
  paused: ["Paused", ""],
  passed: ["Passed", "good"],
  failed: ["Failed", "bad"],
  over: ["Over", ""],
  broken: ["Stopped", "bad"],
};

function useStateName(session: Session): [string, string] {
  const state = useSession(session, ({ frame }) => frame?.state);
  const refused = useSession(session, ({ refused }) => refused);
  return state ? STATES[state] : [refused ? "Refused" : "Starting", ""];
}

function State({ session }: { session: Session }) {
  const [name, colour] = useStateName(session);
  return <span className={`badge ${colour}`}>{name}</span>;
}

function StatusBar({ session }: { session: Session }) {
  const [name] = useStateName(session);
  const problem = useSession(
    session,
    ({ problem, frame }) => problem ?? frame?.problem,
  );
  const speed = useSession(session, ({ frame }) => frame?.speed);
  return (
    <footer className="status">
      <span className={name === "Running" ? "live" : undefined}>{name}</span>
      <StepCount session={session} />
      {speed !== undefined && <span>Speed {speed}×</span>}
      <span>Orders from the script</span>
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
  const length = useSession(session, ({ stage }) => stage?.step ?? 0);
  return (
    <span>
      Step {formatCount(step)} of {formatLength(length)}
    </span>
  );
}
