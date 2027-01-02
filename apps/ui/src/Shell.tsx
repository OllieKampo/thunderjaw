import { type ReactNode, useEffect, useRef, useState } from "react";
import { Bench } from "./Bench";
import { Controls, Record } from "./Controls";
import { Course } from "./Dock";
import type { Frame } from "./frame";
import { Keys, leaveButton, playByKeys } from "./keys";
import type { File } from "./library";
import { Icon, Pick } from "./parts";
import { Recording } from "./Recording";
import { ReplayControls, ReplayFacts } from "./Replay";
import { Run } from "./Run";
import { Scenarios } from "./Scenarios";
import type { Selection } from "./SceneTree";
import { LAYERS } from "./scene";
import { type Part, type Session, useSession, type Watched } from "./session";
import { Timeline } from "./Timeline";
import { formatCount, formatFile, formatLength, formatMany, formatTime } from "./text";
import { useTheme } from "./theme";
import type { Stand } from "./View";

const WORKSPACES = [["simulator", "Simulator"]] as const;

/** What can be shown, and what plays then. */
const PARTS = { world: "run", scenarios: null, replay: "replay" } as const;
type ViewName = keyof typeof PARTS;

/** What is selected at first. */
const FIRST: Selection = { what: "robot", robot: 0, sensor: 0 };

/**
 * What is selected of what is watched. Another scenario has other robots, so it
 * begins anew with each.
 */
function useSelection(watched: Watched, first = FIRST) {
  const [selected, select] = useState(first);
  const openings = useSession(watched, ({ openings }) => openings);
  const [seen, see] = useState(openings);
  if (seen !== openings) {
    see(openings);
    select(first);
  }
  return [selected, select] as const;
}

/**
 * The view that is shown, and a way to another one. Without a scenario there is
 * nothing in World. The window then begins with the recording that it was
 * opened with, or where a file can be picked.
 */
function useView(session: Session) {
  const [asked, open] = useState<ViewName>("world");
  const isEmpty = useSession(session, ({ isEmpty }) => isEmpty);
  const isKnown = useSession(session.replay, ({ openings }) => openings > 0);
  const hasPast = useSession(session.replay, ({ isEmpty }) => !isEmpty) && isKnown;
  const first = hasPast ? "replay" : "scenarios";
  const view = asked === "world" && isEmpty && isKnown ? first : asked;
  return { view, open, isEmpty, hasPast };
}

/** Everything in the window. */
export function Shell({ session }: { session: Session }) {
  const { replay } = session;
  const [theme, switchTheme] = useTheme();
  const other = theme === "light" ? "dark" : "light";
  const [layers, show] = useState(LAYERS);
  const { view, open, isEmpty, hasPast } = useView(session);
  const [selected, select] = useSelection(session);
  const { robot } = selected;
  const hasRun = useSession(session, ({ stage }) => stage !== undefined);
  const isWorld = view === "world";
  const isReplay = view === "replay";
  // From where a run was seen as it went from World to Replay.
  const stand = useRef<() => Stand>(null);
  const [from, leave] = useState<{ selected: Selection; stand: Stand | undefined }>();
  const [past, selectPast] = useSelection(replay, from?.selected);
  const replays = useSession(replay, ({ openings }) => openings);

  useEffect(() => {
    session.watch(PARTS[view]);
  }, [session, view]);
  // No key drives a robot that nobody sees.
  useEffect(
    () => (isWorld ? new Keys(session, robot).listen(window) : undefined),
    [session, robot, isWorld],
  );
  useEffect(
    () => (isReplay ? playByKeys(replay, window) : undefined),
    [replay, isReplay],
  );

  const shown = (part: Part | undefined) => {
    if (part) {
      open(part === "run" ? "world" : "replay");
    }
  };
  const play = async (file: File) =>
    shown((await session.play(file)) ? "run" : undefined);
  const playBack = async (file?: File) => {
    leave(file ? undefined : { selected, stand: stand.current?.() });
    shown((await session.playBack(file)) ? "replay" : undefined);
  };
  const pick = async () => {
    leave(undefined);
    shown(await session.pick());
  };
  const scene = { theme, layers, show };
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
          <Tab name="World" isOn={isWorld} off={isEmpty} press={() => open("world")} />
          <span className="between" />
          <Tab
            name="Scenarios"
            isOn={view === "scenarios"}
            press={() => open("scenarios")}
          />
          <Tab
            name="Replay"
            isOn={isReplay}
            off={!hasRun && !hasPast}
            press={() => {
              // From World, it is the run there that the person wants to see.
              if ((isWorld && hasRun) || !hasPast) {
                playBack();
              } else {
                open("replay");
              }
            }}
          />
        </nav>
        <Name watched={isReplay ? replay : session} />
        {isReplay ? (
          <ReplayControls replay={replay} robot={past.robot} />
        ) : (
          <Controls session={session} waits={!isWorld} />
        )}
        <span className="clock">
          <small>Sim time</small>
          <Clock watched={isReplay ? replay : session} />
        </span>
        {isReplay ? (
          <span className="badge">Replay</span>
        ) : (
          <>
            <State session={session} waits={!isWorld} />
            <Record session={session} waits={!isWorld} />
          </>
        )}
        <Icon label={`Switch to the ${other} theme`} press={switchTheme}>
          <circle cx="8" cy="8" r="5" />
          <path d="M8 3a5 5 0 0 0 0 10z" fill="currentColor" />
        </Icon>
      </header>
      {/* World and Replay stay as they are while another view is shown, each
          with its camera. */}
      <Bench
        {...{ ...scene, session, selected, select }}
        hidden={!isWorld}
        ref={stand}
        first={["Script", (stage) => <Course session={session} stage={stage} />]}
        change={(change) => session.change(change)}
      >
        {(stage) => <Run session={session} stage={stage} robot={robot} />}
      </Bench>
      {hasPast && (
        <Bench
          key={replays}
          {...{ ...scene, session: replay, selected: past, select: selectPast }}
          hidden={!isReplay}
          from={from?.stand}
          first={[
            "Timeline",
            (stage) => <Timeline {...{ replay, stage }} robot={past.robot} />,
          ]}
        >
          {(stage) => <Recording session={session} stage={stage} />}
        </Bench>
      )}
      {view === "scenarios" && (
        <Scenarios {...{ session, theme, play, playBack, pick }} />
      )}
      {isWorld ? (
        <StatusBar session={session} robot={robot} />
      ) : isReplay ? (
        <Bar watched={replay}>
          <ReplayFacts session={session} />
        </Bar>
      ) : (
        <FilesBar session={session} />
      )}
    </div>
  );
}

interface TabProps {
  name: string;
  isOn: boolean;
  off?: boolean;
  press: () => void;
}

/** Opens a view. */
function Tab({ name, isOn, off, press }: TabProps) {
  return (
    <button
      type="button"
      className="tab"
      aria-label={name}
      aria-pressed={isOn}
      disabled={off}
      onClick={(event) => {
        leaveButton(event);
        press();
      }}
    >
      {name}
    </button>
  );
}

function Name({ watched }: { watched: Watched }) {
  const stage = useSession(watched, ({ stage }) => stage);
  const isEmpty = useSession(watched, ({ isEmpty }) => isEmpty);
  const file = stage?.recording?.file;
  const name = file ? formatFile(file) : stage?.name;
  const none = isEmpty ? "No scenario open" : "";
  return <span className="name">{stage ? `${name} · seed ${stage.seed}` : none}</span>;
}

function Clock({ watched }: { watched: Watched }) {
  const time = useSession(watched, ({ frame }) => frame?.time ?? 0);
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

/** The bar at the bottom, with what is wrong if anything is. */
function Bar({ watched, children }: { watched: Watched; children: ReactNode }) {
  const problem = useSession(
    watched,
    ({ problem, frame }) => problem ?? frame?.problem,
  );
  return (
    <footer className="status">
      {children}
      <span>Release {__RELEASE__}</span>
      {problem && (
        <span className="problem" role="alert" title={problem}>
          {problem}
        </span>
      )}
    </footer>
  );
}

function FilesBar({ session }: { session: Session }) {
  const lists = useSession(session, ({ lists }) => lists);
  return (
    <Bar watched={session}>
      {lists && (
        <span>
          {formatMany(lists.examples.length, "example")}
          {lists.folder && ` · ${lists.folder.files.length} in your folder`}
          {` · ${formatMany(lists.recordings.length, "recording")}`}
        </span>
      )}
    </Bar>
  );
}

function StatusBar({ session, robot }: { session: Session; robot: number }) {
  const [name] = useStateName(session);
  const speed = useSession(session, ({ frame }) => frame?.speed);
  const recording = useSession(session, ({ frame }) => frame?.recording);
  const driver = useSession(session, ({ stage }) => stage?.robots[robot]?.driver);
  const isOn = name === "Running" || name === "Paused";
  return (
    <Bar watched={session}>
      <span className={name === "Running" ? "live" : undefined}>{name}</span>
      <StepCount session={session} />
      {speed !== undefined && <span>Speed {speed}×</span>}
      <span>Orders from {driver === "person" ? "you" : "the script"}</span>
      {recording && (
        <span title={recording}>
          {isOn ? "Recording to" : "Recorded in"} {formatFile(recording)}
        </span>
      )}
    </Bar>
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
