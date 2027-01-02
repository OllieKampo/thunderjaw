import type { ReactNode } from "react";
import { Choice, Row, Section, Wide } from "./parts";
import type { Selection } from "./SceneTree";
import { type Session, useSession } from "./session";
import { Seed, Slider } from "./settings";
import type { Driver, Fact, Stage } from "./stage";
import {
  formatFact,
  formatLive,
  formatPlace,
  formatSetting,
  formatTime,
  formatTurn,
} from "./text";

interface Props {
  session: Session;
  selected: Selection;
  /** What folds the panel away. */
  fold: ReactNode;
}

/** The side at the right: the values of what is selected, and the run. */
export function Details({ session, selected, fold }: Props) {
  const stage = useSession(session, ({ stage }) => stage);
  const recording = useSession(session, ({ frame }) => frame?.recording);
  if (!stage) {
    return <Section title="Selected" aside={fold} />;
  }
  const { what, robot, sensor } = selected;
  return (
    <>
      <div className="what">
        <Section title="Selected" aside={fold}>
          {what === "world" ? (
            <World stage={stage} />
          ) : what === "robot" ? (
            <Robot session={session} stage={stage} robot={robot} />
          ) : (
            <Sensor session={session} stage={stage} sensor={sensor} />
          )}
        </Section>
        {what === "robot" &&
          stage.sensors.map(
            (on, index) =>
              on.robot === robot && (
                <Section key={on.name} title={on.name}>
                  <LastReading session={session} sensor={index} />
                </Section>
              ),
          )}
      </div>
      <Section title="Run">
        <Seed session={session} />
        <Facts facts={[stage.length]} set={(_, to) => session.change({ length: to })} />
        {recording && <Row name="Recording">{recording}</Row>}
        <WhoDrives session={session} stage={stage} robot={robot} />
        <Wide
          label="Settings as in the file"
          off={stage.asInTheFile}
          press={() => session.change("asInTheFile")}
        />
      </Section>
    </>
  );
}

const DRIVERS: [Driver, string, string][] = [
  ["script", "Script", "The orders of the scenario's script"],
  ["person", "You, by the arrow keys", "The script's orders are left out"],
];

/** Hands the selected robot to the person, or back to the script. */
function WhoDrives({ session, stage, robot }: RobotProps) {
  const about = stage.robots[robot];
  return (
    about && (
      <>
        <h3>Who drives the {about.name}</h3>
        <Choice
          label="Who drives"
          options={DRIVERS}
          chosen={about.driver}
          choose={(to) => session.handOver(robot, to)}
        />
        {about.driver === "person" && (
          <p className="note">
            It goes while you hold an arrow, and at full speed with Shift.
          </p>
        )}
      </>
    )
  );
}

function World({ stage }: { stage: Stage }) {
  return (
    <>
      <Row name="Shapes">{stage.solids.length}</Row>
      <Row name="Robots">{stage.robots.length}</Row>
      <Row name="Size">{stage.size.map(formatSetting).join(" × ")} m</Row>
      <Row name="Middle">{formatPlace(...stage.middle)}</Row>
    </>
  );
}

interface FactsProps {
  facts: Fact[];
  /** Whether they change all the while. */
  isLive?: boolean;
  /** Sets the one of this name, and says whether that was done. */
  set?: (name: string, to: number) => Promise<boolean>;
}

/** What there is to know, with a slider for what can be set. */
function Facts({ facts, isLive, set }: FactsProps) {
  return facts.map((fact) => {
    const { name, range } = fact;
    return set && range ? (
      <Slider key={name} {...{ fact, range }} set={(to) => set(name, to)} />
    ) : (
      <Row key={name} name={name}>
        {formatFact(fact, isLive)}
      </Row>
    );
  });
}

interface RobotProps {
  session: Session;
  stage: Stage;
  robot: number;
}

function Robot({ session, stage, robot }: RobotProps) {
  const moving = useSession(session, ({ frame }) => frame?.robots[robot]);
  const about = stage.robots[robot];
  return (
    about && (
      <>
        <Row name="Robot">{about.name}</Row>
        <Row name="Motion model">{about.kind}</Row>
        <Facts
          facts={about.facts}
          set={(name, to) => session.change({ robot: [robot, name, to] })}
        />
        {moving && (
          <>
            <hr />
            <Row name="Place">{formatPlace(moving.place[0], moving.place[1])}</Row>
            <Row name="Heading">{formatTurn(moving.yaw)}</Row>
            <Row name="Speed">{formatLive(moving.speed)} m/s</Row>
            <Row name="Turn">{formatLive(moving.turn)} rad/s</Row>
            <Row name="Order">{moving.order ?? "none yet"}</Row>
            {moving.order && <Row name="Since">{formatTime(moving.since)}</Row>}
            <Row name="Collisions">{moving.collisions}</Row>
          </>
        )}
      </>
    )
  );
}

interface SensorProps {
  session: Session;
  sensor: number;
}

function Sensor({ session, stage, sensor }: SensorProps & { stage: Stage }) {
  const about = stage.sensors[sensor];
  return (
    about && (
      <>
        <Row name="Sensor">{about.name}</Row>
        <Row name="Kind">{about.kind}</Row>
        <Row name="On">{stage.robots[about.robot]?.name}</Row>
        <Row name="At">{about.at.slice(0, 3).map(formatSetting).join(", ")} m</Row>
        <Row name="Rate">{formatSetting(about.hz)} Hz</Row>
        <Facts
          facts={about.facts}
          set={(name, to) => session.change({ sensor: [sensor, name, to] })}
        />
        <hr />
        <LastReading session={session} sensor={sensor} />
      </>
    )
  );
}

function LastReading({ session, sensor }: SensorProps) {
  const read = useSession(session, ({ frame }) => frame?.sensors[sensor]);
  return (
    <>
      <Row name="Last reading">{read ? formatTime(read.time) : "none yet"}</Row>
      {read && <Facts facts={read.facts} isLive />}
    </>
  );
}
