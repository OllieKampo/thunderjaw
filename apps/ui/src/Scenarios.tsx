import { type ReactNode, useEffect, useState } from "react";
import { Check } from "./Dock";
import type { Frame } from "./frame";
import type { File, Listed, Lists, Recent, Recorded } from "./library";
import { Row, Section, Wide } from "./parts";
import { LAYERS } from "./scene";
import { type Session, useSession, type Watched } from "./session";
import type { Stage } from "./stage";
import {
  formatCondition,
  formatFact,
  formatFile,
  formatMany,
  formatRobots,
  formatSetting,
  formatWhen,
} from "./text";
import type { Theme } from "./theme";
import { Picture } from "./View";

interface Props {
  session: Session;
  theme: Theme;
  /** Plays a scenario in World, which may be that of a recording. */
  play: (file: File) => void;
  /** Plays a recording back in Replay. */
  playBack: (file: File) => void;
  /** Lets the person pick a file of either kind. */
  pick: () => void;
}

/** What the person looks for, by what the list at the left calls it. */
const SHELVES = ["All", "Examples", "Your folder", "Recordings"] as const;
type Shelf = (typeof SHELVES)[number];

/** The scenarios and recordings, with what is in each before it is opened. */
export function Scenarios({ session, theme, play, playBack, pick }: Props) {
  const lists = useSession(session, ({ lists }) => lists);
  const [shelf, show] = useState<Shelf>("All");
  useEffect(() => {
    // Files change while the person is in another window, such as an editor.
    const again = async () => {
      await session.list();
      const { looked, preview, lists, isAsked } = session;
      if (isAsked) {
        // What they pick there may be what the preview has to show.
        return;
      }
      const isBare = !preview.stage && !preview.refused;
      const first = isBare ? lists?.examples[0]?.name : undefined;
      if (looked) {
        await session.look(looked);
      } else if (first) {
        await session.look({ list: "examples", name: first });
      }
    };
    again();
    window.addEventListener("focus", again);
    return () => window.removeEventListener("focus", again);
  }, [session]);
  const open = (file: File) => (isRecording(file, lists) ? playBack : play)(file);
  return (
    <div className="middle scenarios">
      <aside className="side left" aria-label="library">
        <Library lists={lists} shelf={shelf} open={show} />
        <Opened {...{ session, lists, open }} />
      </aside>
      <main className="files" aria-label="Files">
        <header>
          <div>
            <h1>Open a scenario</h1>
            <p>
              A scenario is one text file. It runs the same here and from the command
              line.
            </p>
          </div>
          <Wide label="Open a file…" press={pick} />
        </header>
        {lists && <Files {...{ session, lists, shelf, open }} />}
      </main>
      <aside className="side right" aria-label="preview">
        <Preview {...{ session, theme, play, open }} />
      </aside>
    </div>
  );
}

/** Whether this file holds a run, and not only a scenario. */
function isRecording({ list, name }: File, lists: Lists | undefined): boolean {
  const isOne = ({ path, isRecording }: Recent) => isRecording && path === name;
  return list === "recordings" || (list === "recent" && !!lists?.recent.some(isOne));
}

/** How many files each shelf has. */
function counts({ examples, folder, recordings }: Lists): Record<Shelf, number> {
  const [own, recorded] = [folder?.files.length ?? 0, recordings.length];
  return {
    All: examples.length + own + recorded,
    Examples: examples.length,
    "Your folder": own,
    Recordings: recorded,
  };
}

interface LibraryProps {
  lists: Lists | undefined;
  shelf: Shelf;
  open: (shelf: Shelf) => void;
}

function Library({ lists, shelf, open }: LibraryProps) {
  return (
    <Section title="Library">
      <ul className="tree">
        {SHELVES.map((name) => (
          <li key={name}>
            <button
              type="button"
              className="item"
              aria-pressed={name === shelf}
              onClick={() => open(name)}
            >
              {name} <small>{lists && counts(lists)[name]}</small>
            </button>
          </li>
        ))}
      </ul>
    </Section>
  );
}

interface FilesProps {
  session: Session;
  lists: Lists | undefined;
  /** Plays a scenario, or a recording back. */
  open: (file: File) => void;
}

/** What was opened last. One press looks at it, and two open it. */
function Opened({ session, lists, open }: FilesProps) {
  const looked = useSession(session, ({ looked }) => looked);
  const recent = lists?.recent ?? [];
  return (
    <Section title="Recent">
      <ul className="tree">
        {recent.map(({ path, name, at }) => {
          const file: File = { list: "recent", name: path };
          return (
            <li key={path}>
              <button
                type="button"
                className="item"
                aria-label={`Recent: ${name}`}
                aria-pressed={isSame(file, looked)}
                title={path}
                onClick={() => session.look(file)}
                onDoubleClick={() => open(file)}
              >
                <span>{name}</span> <small>{formatWhen(at, Date.now())}</small>
              </button>
            </li>
          );
        })}
      </ul>
      {recent.length === 0 && <p className="note">Nothing was opened yet.</p>}
    </Section>
  );
}

function isSame(file: File, other: File | undefined): boolean {
  return file.list === other?.list && file.name === other.name;
}

function Files({
  session,
  lists,
  shelf,
  open,
}: FilesProps & { lists: Lists; shelf: Shelf }) {
  const { examples, folder, recordings, problem } = lists;
  const shows = (name: Shelf) => shelf === "All" || shelf === name;
  const row = { session, open };
  return (
    <>
      {problem && <p role="alert">{problem}</p>}
      {shows("Examples") && (
        <Shelved title="Examples" heads={["File", "Robots", "Length", "What it shows"]}>
          {examples.map((listed) => (
            <Scenario key={listed.name} {...row} list="examples" listed={listed} />
          ))}
        </Shelved>
      )}
      {shows("Your folder") && (
        <Shelved
          title="Your folder"
          about={folder?.path}
          heads={
            folder?.files.length ? ["File", "Robots", "Length", "What it shows"] : []
          }
          aside={
            <Wide
              label={folder ? "Another folder…" : "Choose a folder…"}
              press={() => session.choose()}
            />
          }
          none={
            folder
              ? (folder.problem ?? "There is no scenario in this folder.")
              : "The scenarios of one folder of yours are listed here."
          }
        >
          {folder?.files.map((listed) => (
            <Scenario key={listed.name} {...row} list="folder" listed={listed} />
          ))}
        </Shelved>
      )}
      {shows("Recordings") && (
        <Shelved
          title="Recordings"
          heads={recordings.length ? ["Log", "When", "Length", "Verdict"] : []}
          none="A run that you record is listed here, with its verdict."
        >
          {recordings.map((recorded) => (
            <Recording key={recorded.name} {...row} recorded={recorded} />
          ))}
        </Shelved>
      )}
    </>
  );
}

interface ShelvedProps {
  title: Shelf;
  about?: string;
  /** What is in each column, if there is any row. */
  heads: string[];
  /** What is at the other end of the heading. */
  aside?: ReactNode;
  /** What is said if there is no row. */
  none?: string;
  children?: ReactNode[];
}

function Shelved({ title, about, heads, aside, none, children }: ShelvedProps) {
  return (
    <section className="shelf" aria-label={title}>
      <h2>
        {title} {about && <small>{about}</small>}
        {aside}
      </h2>
      {heads.length > 0 && (
        <div className="file heads">
          {heads.map((head) => (
            <span key={head}>{head}</span>
          ))}
        </div>
      )}
      {children?.length ? <ul>{children}</ul> : none && <p className="note">{none}</p>}
    </section>
  );
}

interface RowProps {
  session: Session;
  file: File;
  open: (file: File) => void;
  title?: string;
  children: ReactNode;
}

/** A file in a list. One press looks at it, and two open it. */
function FileRow({ session, file, open, title, children }: RowProps) {
  const isLooked = useSession(session, ({ looked }) => isSame(file, looked));
  return (
    <li>
      <button
        type="button"
        className="file"
        aria-label={file.name}
        aria-pressed={isLooked}
        title={title}
        onClick={() => session.look(file)}
        onDoubleClick={() => open(file)}
      >
        <strong>{file.name}</strong>
        {children}
      </button>
    </li>
  );
}

interface ScenarioProps {
  session: Session;
  list: File["list"];
  listed: Listed;
  open: (file: File) => void;
}

function Scenario({ list, listed, ...row }: ScenarioProps) {
  const { name, robots, length, shows, refused } = listed;
  const file = { list, name };
  return refused === null ? (
    <FileRow {...row} file={file} title={shows ?? undefined}>
      <span>{formatRobots(robots)}</span>
      <span>{formatSetting(length)} s</span>
      <span>{shows}</span>
    </FileRow>
  ) : (
    <FileRow {...row} file={file} title={refused}>
      <span />
      <span />
      <span>
        <i className="badge bad">Refused</i> <code>{refused}</code>
      </span>
    </FileRow>
  );
}

/** What a badge says of how each recording ends, in which colour, and more. */
export const ENDINGS: Record<Recorded["is"], [string, string, string?]> = {
  open: ["Recording", "open", "the run goes on"],
  passed: ["Pass", "good"],
  failed: ["Fail", "bad"],
  over: ["Over", "", "nothing was asked of it"],
  stopped: ["Stopped", "", "no verdict, for it was stopped before its end"],
  cut_off: ["Cut off", "", "no verdict, for its end is missing"],
  refused: ["Refused", "bad"],
};

interface RecordingProps {
  session: Session;
  recorded: Recorded;
  open: (file: File) => void;
}

function Recording({ recorded, ...row }: RecordingProps) {
  const { name, at, length, is, why } = recorded;
  const [says, colour, more] = ENDINGS[is];
  return (
    <FileRow {...row} file={{ list: "recordings", name }} title={why ?? more}>
      <span>{at !== null && formatWhen(at, Date.now())}</span>
      <span>{is !== "refused" && `${formatSetting(length)} s`}</span>
      <span>
        <i className={`badge ${colour}`}>{says}</i> {why ?? more}
      </span>
    </FileRow>
  );
}

interface PreviewProps extends Pick<Props, "session" | "theme" | "play"> {
  open: (file: File) => void;
}

/** What is drawn in a preview. */
const SHOWN = { ...LAYERS, axes: false, rays: false };

/** What is in the file that is looked at, and what can be done with it. */
function Preview({ session, theme, play, open }: PreviewProps) {
  const { preview } = session;
  const looked = useSession(session, ({ looked }) => looked);
  const stage = useSession(preview, ({ stage }) => stage);
  const refused = useSession(preview, ({ refused }) => refused);
  const isBusy = useSession(preview, ({ frame }) => frame?.state === "behind");
  const name = looked ? formatFile(looked.name) : stage?.name;
  const isPast = useSession(
    session,
    ({ looked, lists }) => looked !== undefined && isRecording(looked, lists),
  );
  return (
    <>
      <div className="what">
        <Section title={name ?? "Preview"}>
          {refused ? (
            <>
              <p className="note">This can't be played.</p>
              <pre className="mistake" role="alert">
                {refused}
              </pre>
            </>
          ) : (
            <Picture session={preview} theme={theme} layers={SHOWN} />
          )}
          {stage && <About stage={stage} />}
          {stage && <LastRun preview={preview} />}
        </Section>
        {stage && <Conditions preview={preview} stage={stage} />}
      </div>
      {stage && (
        <div className="section">
          <Wide
            label={isPast ? "Play back" : "Open"}
            main
            off={!looked}
            press={() => looked && open(looked)}
          />
          {isPast && (
            <Wide label="Open its scenario" press={() => looked && play(looked)} />
          )}
          <Wide label="Run headless" off={isBusy} press={() => session.playToEnd()} />
          {isPast && (
            <p className="note">
              The last two play its scenario anew. Orders that were given by hand are
              not in that.
            </p>
          )}
        </div>
      )}
    </>
  );
}

function About({ stage }: { stage: Stage }) {
  const { solids, robots, sensors, script, length, seed } = stage;
  const on = [...new Set(sensors.map(({ name }) => name))];
  return (
    <>
      <Row name="World">{formatMany(solids.length, "shape")}</Row>
      {robots.map(({ name, kind }) => (
        <Row key={name} name="Robot">
          {name} · {kind}
        </Row>
      ))}
      <Row name="Sensors">{on.join(", ") || "none"}</Row>
      <Row name="Script">
        {formatMany(script.length, "order")} · {formatFact(length)}
      </Row>
      <Row name="Seed">{seed}</Row>
    </>
  );
}

/** What came of the run without the window. */
const RUNS: Partial<Record<Frame["state"], string>> = {
  behind: "goes on",
  passed: "passed",
  failed: "failed",
  over: "over, and nothing was asked",
  broken: "stopped",
};

function LastRun({ preview }: { preview: Watched }) {
  const state = useSession(preview, ({ frame }) => frame?.state);
  const problem = useSession(preview, ({ frame }) => frame?.problem);
  return (
    <Row name="Headless run">
      {[(state && RUNS[state]) ?? "none yet", problem].filter(Boolean).join(": ")}
    </Row>
  );
}

/** What is asked of a run, and once it was played, how each of it went. */
function Conditions({
  preview,
  stage: { checks },
}: {
  preview: Watched;
  stage: Stage;
}) {
  const isOver = useSession(preview, ({ frame }) =>
    ["passed", "failed", "broken"].includes(frame?.state ?? ""),
  );
  return (
    <Section title="Pass conditions">
      <ol className="conditions">
        {checks.map((check, index) =>
          isOver ? (
            <Check key={check.name} session={preview} check={check} index={index} />
          ) : (
            <li className="check" key={check.name}>
              <span className="badge">{index + 1}</span>
              <span>
                {check.name}
                <small>{formatCondition(check)}</small>
              </span>
            </li>
          ),
        )}
      </ol>
      {checks.length === 0 && <p className="note">Nothing is asked of this run.</p>}
    </Section>
  );
}
