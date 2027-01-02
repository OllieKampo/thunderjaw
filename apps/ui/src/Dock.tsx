import { type ReactNode, useState } from "react";
import type { Standing } from "./frame";
import { Plots } from "./Plots";
import { useSession, type Watched } from "./session";
import type { Condition, Stage } from "./stage";
import { formatFact, formatStanding, formatTime } from "./text";

interface DockProps {
  session: Watched;
  /** Which robot is selected, by its place in the list. */
  robot: number;
  /** What the first tab is called, and what is in it. */
  first: readonly [string, (stage: Stage) => ReactNode];
}

/** What is below the view: a tab of the view's own, then plots and the log. */
export function Dock({ session, robot, first: [name, content] }: DockProps) {
  const tabs = [name, "Plots", "Log"];
  const [tab, open] = useState(name);
  const stage = useSession(session, ({ stage }) => stage);
  return (
    <section className="dock" aria-label="Dock">
      <nav className="tabs" aria-label="Dock tabs">
        {tabs.map((name) => (
          <button
            type="button"
            className="tab"
            key={name}
            aria-label={name}
            aria-pressed={name === tab}
            onClick={() => open(name)}
          >
            {name}
          </button>
        ))}
      </nav>
      {stage &&
        (tab === "Plots" ? (
          <Plots session={session} stage={stage} robot={robot} />
        ) : tab === "Log" ? (
          <div className="columns log">
            <Events session={session} stage={stage} />
            <Readings session={session} stage={stage} />
          </div>
        ) : (
          content(stage)
        ))}
    </section>
  );
}

interface Props {
  session: Watched;
  stage: Stage;
}

/** The script of a run, and how it goes. */
export function Course({ session, stage }: Props) {
  return (
    <div className="columns script">
      <Script session={session} stage={stage} />
      <Conditions session={session} stage={stage} />
      <Events session={session} stage={stage} />
    </div>
  );
}

function Script({ session, stage: { script, robots } }: Props) {
  const given = useSession(session, ({ frame }) => frame?.given ?? 0);
  return (
    <div>
      <table>
        <thead>
          <tr>
            <th scope="col">Time</th>
            <th scope="col">Order</th>
            <th scope="col">Robot</th>
          </tr>
        </thead>
        <tbody>
          {script.map(({ time, robot, order, leftOut }, line) => (
            <tr
              // biome-ignore lint/suspicious/noArrayIndexKey: two lines can be the same, and none moves
              key={line}
              aria-current={line === given - 1 ? "step" : undefined}
              className={leftOut ? "left-out" : undefined}
              title={leftOut ? "Left out, for you drive the robot then" : undefined}
            >
              <th scope="row">{formatTime(time)}</th>
              <td className="order">{order}</td>
              <td>{robots[robot]?.name}</td>
            </tr>
          ))}
        </tbody>
      </table>
      {script.length === 0 && <p className="none">This scenario has no script.</p>}
    </div>
  );
}

/** What a badge says of each standing, and in which colour. */
const BADGES: Record<Standing["is"], [string, string]> = {
  open: ["Open", "open"],
  so_far: ["So far", "good"],
  passed: ["Pass", "good"],
  failed: ["Fail", "bad"],
};

function Conditions({ session, stage: { checks } }: Props) {
  return (
    <div>
      <h3>Pass conditions</h3>
      <ul>
        {checks.map((check, index) => (
          <Check key={check.name} session={session} check={check} index={index} />
        ))}
      </ul>
      {checks.length === 0 && <p className="none">Nothing is asked of this run.</p>}
    </div>
  );
}

interface CheckProps {
  session: Watched;
  check: Condition;
  index: number;
}

/** How a condition stands. */
export function Check({ session, check, index }: CheckProps) {
  const is = useSession(session, ({ frame }) => frame?.checks[index]?.is) ?? "open";
  const how = useSession(session, ({ frame }) =>
    formatStanding(check, frame?.checks[index]),
  );
  const [says, colour] = BADGES[is];
  return (
    <li className="check">
      <span className={`badge ${colour}`}>{says}</span>
      <span>
        {check.name}
        <small>{how}</small>
      </span>
    </li>
  );
}

function Events({ session, stage: { robots } }: Props) {
  const events = useSession(session, ({ frame }) => frame?.events);
  return (
    <div>
      <h3>What happened</h3>
      <ol className="lines">
        {/* The newest is first here and last on the screen, which so stays at
            the end of the list as it grows. */}
        {[...(events ?? [])].reverse().map(({ time, robot, what }, index) => (
          // biome-ignore lint/suspicious/noArrayIndexKey: an event has no name of its own
          <li key={index}>
            {formatTime(time)} {robots[robot]?.name} {what}
          </li>
        ))}
      </ol>
    </div>
  );
}

function Readings({ session, stage: { robots, sensors } }: Props) {
  const readings = useSession(session, ({ frame }) => frame?.sensors);
  return (
    <div>
      <h3>Last readings</h3>
      <ul className="lines">
        {sensors.map(({ name, robot }, index) => {
          const read = readings?.[index];
          const whole = `${robots[robot]?.name}/${name}`;
          const facts = read?.facts.map((fact) => {
            return `${fact.name.toLowerCase()} ${formatFact(fact, true)}`;
          });
          return (
            <li key={whole}>
              {read ? formatTime(read.time) : "--:--.---"} {whole} {facts?.join(", ")}
            </li>
          );
        })}
      </ul>
    </div>
  );
}
