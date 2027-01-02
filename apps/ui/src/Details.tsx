import type { ReactNode } from "react";
import { Row, Section } from "./parts";
import type { Selection } from "./SceneTree";
import { type Session, useSession } from "./session";
import type { Fact, Stage } from "./stage";
import {
  formatFact,
  formatLength,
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
      <Section title="Run">
        <Row name="Scenario">{stage.name}</Row>
        <Row name="Seed">{stage.seed}</Row>
        <Row name="Fixed step">{formatLength(stage.step)}</Row>
        <Row name="Length">{formatSetting(stage.duration)} s</Row>
        {recording && <Row name="Recording">{recording}</Row>}
      </Section>
    </>
  );
}

function World({ stage }: { stage: Stage }) {
  const [from, to] = stage.bounds;
  const size = to.map((end, axis) => formatSetting(end - (from[axis] ?? 0)));
  const [x, y] = [0, 1].map((axis) => stage.origin[axis] ?? 0) as [number, number];
  const middle = [0, 1].map((axis) => ((from[axis] ?? 0) + (to[axis] ?? 0)) / 2);
  return (
    <>
      <Row name="Shapes">{stage.solids.length}</Row>
      <Row name="Robots">{stage.robots.length}</Row>
      <Row name="Size">{size.join(" × ")} m</Row>
      <Row name="Middle">{formatPlace(x + (middle[0] ?? 0), y + (middle[1] ?? 0))}</Row>
    </>
  );
}

function Facts({ facts, isLive }: { facts: Fact[]; isLive?: boolean }) {
  return facts.map((fact) => (
    <Row name={fact.name} key={fact.name}>
      {formatFact(fact, isLive)}
    </Row>
  ));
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
        <Facts facts={about.facts} />
        {moving && (
          <>
            <hr />
            <Row name="Place">{formatPlace(moving.place[0], moving.place[1])}</Row>
            <Row name="Heading">{formatTurn(moving.yaw)}</Row>
            <Row name="Speed">{formatLive(Math.hypot(...moving.velocity))} m/s</Row>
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
        <Facts facts={about.facts} />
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
