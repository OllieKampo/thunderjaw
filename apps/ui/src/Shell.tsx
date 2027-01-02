import { type ReactNode, useEffect, useState } from "react";
import { Controls, Record } from "./Controls";
import { Details } from "./Details";
import { Dock } from "./Dock";
import type { Frame } from "./frame";
import { Keys } from "./keys";
import { Icon, Pick } from "./parts";
import { Scenarios } from "./Scenarios";
import { SceneTree, type Selection } from "./SceneTree";
import { LAYERS } from "./scene";
import { type Session, useSession } from "./session";
import { formatCount, formatFile, formatLength, formatMany, formatTime } from "./text";
import { useTheme } from "./theme";
import { View } from "./View";

const WORKSPACES = [["simulator", "Simulator"]] as const;

/** What is selected at first. */
const FIRST: Selection = { what: "robot", robot: 0, sensor: 0 };

/** Everything in the window. */
export function Shell({ session }: { session: Session }) {
  const [theme, switchTheme] = useTheme();
  const other = theme === "light" ? "dark" : "light";
  const [layers, show] = useState(LAYERS);
  const [selected, select] = useState(FIRST);
  const { robot } = selected;
  const [view, open] = useState<"world" | "scenarios">("world");
  const isEmpty = useSession(session, ({ isEmpty }) => isEmpty);
  const isWorld = view === "world" && !isEmpty;
  // Another scenario has other robots.
  const openings = useSession(session, ({ openings }) => openings);
  const [seen, see] = useState(openings);
  if (seen !== openings) {
    see(openings);
    select(FIRST);
  }
  useEffect(() => {
    session.wait(!isWorld);
    // No key drives a robot that nobody sees.
    return isWorld ? new Keys(session, robot).listen(window) : undefined;
  }, [session, robot, isWorld]);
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
          <button
            type="button"
            className="tab"
            aria-label="World"
            aria-pressed={isWorld}
            disabled={isEmpty}
            onClick={() => open("world")}
          >
            World
          </button>
          <span className="between" />
          <button
            type="button"
            className="tab"
            aria-label="Scenarios"
            aria-pressed={!isWorld}
            onClick={() => open("scenarios")}
          >
            Scenarios
          </button>
        </nav>
        <Name session={session} />
        <Controls session={session} waits={!isWorld} />
        <span className="clock">
          <small>Sim time</small>
          <Clock session={session} />
        </span>
        <State session={session} waits={!isWorld} />
        <Record session={session} waits={!isWorld} />
        <Icon label={`Switch to the ${other} theme`} press={switchTheme}>
          <circle cx="8" cy="8" r="5" />
          <path d="M8 3a5 5 0 0 0 0 10z" fill="currentColor" />
        </Icon>
      </header>
      {/* It stays as it is meanwhile, with its camera. */}
      <div className="middle" hidden={!isWorld}>
        <Side name="scene" at="left">
          {(fold) => (
            <SceneTree {...{ session, selected, select, layers, show, fold }} />
          )}
        </Side>
        <View {...{ session, theme, layers }} selected={selected.robot} />
        <Dock key={openings} session={session} robot={robot} />
        <Side name="values" at="right">
          {(fold) => <Details {...{ session, selected, fold }} />}
        </Side>
      </div>
      {!isWorld && (
        <Scenarios session={session} theme={theme} opened={() => open("world")} />
      )}
      {isWorld ? (
        <StatusBar session={session} robot={robot} />
      ) : (
        <FilesBar session={session} />
      )}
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
  const isEmpty = useSession(session, ({ isEmpty }) => isEmpty);
  const none = isEmpty ? "No scenario open" : "";
  return (
    <span className="name">{stage ? `${stage.name} · seed ${stage.seed}` : none}</span>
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
  behind: ["Catching up", "open"],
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

function State({ session, waits }: { session: Session; waits: boolean }) {
  const [name, colour] = useStateName(session);
  const isEmpty = useSession(session, ({ isEmpty }) => isEmpty);
  return waits ? (
    <span className="badge">{isEmpty ? "Idle" : "Waits"}</span>
  ) : (
    <span className={`badge ${colour}`}>{name}</span>
  );
}

/** The bar at the bottom while the files are shown. */
function FilesBar({ session }: { session: Session }) {
  const lists = useSession(session, ({ lists }) => lists);
  const problem = useSession(session, ({ problem }) => problem);
  return (
    <footer className="status">
      {lists && (
        <span>
          {formatMany(lists.examples.length, "example")}
          {lists.folder && ` · ${lists.folder.files.length} in your folder`}
          {` · ${formatMany(lists.recordings.length, "recording")}`}
        </span>
      )}
      <span>Release {__RELEASE__}</span>
      <Problem says={problem} />
    </footer>
  );
}

function Problem({ says }: { says: string | null | undefined }) {
  return (
    says && (
      <span className="problem" role="alert" title={says}>
        {says}
      </span>
    )
  );
}

function StatusBar({ session, robot }: { session: Session; robot: number }) {
  const [name] = useStateName(session);
  const problem = useSession(
    session,
    ({ problem, frame }) => problem ?? frame?.problem,
  );
  const speed = useSession(session, ({ frame }) => frame?.speed);
  const recording = useSession(session, ({ frame }) => frame?.recording);
  const driver = useSession(session, ({ stage }) => stage?.robots[robot]?.driver);
  const isOn = name === "Running" || name === "Paused";
  return (
    <footer className="status">
      <span className={name === "Running" ? "live" : undefined}>{name}</span>
      <StepCount session={session} />
      {speed !== undefined && <span>Speed {speed}×</span>}
      <span>Orders from {driver === "person" ? "you" : "the script"}</span>
      {recording && (
        <span title={recording}>
          {isOn ? "Recording to" : "Recorded in"} {formatFile(recording)}
        </span>
      )}
      <span>Release {__RELEASE__}</span>
      <Problem says={problem} />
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
