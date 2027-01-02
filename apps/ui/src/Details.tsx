import type { ReactNode } from "react";
import { Row, Section } from "./parts";
import type { Selection } from "./SceneTree";
import { type Change, useSession, type Watched } from "./session";
import { Facts } from "./settings";
import type { Stage } from "./stage";
import { formatLive, formatPlace, formatSetting, formatTime, formatTurn } from "./text";

interface Props {
  session: Watched;
  selected: Selection;
  /** Sets something, if it can be set here. Says whether that was done. */
  change?: ((change: Change) => Promise<boolean>) | undefined;
  /** What folds the panel away. */
  fold: ReactNode;
  /** What is below the values: the whole of what is played. */
  children: (stage: Stage) => ReactNode;
}

/** The side at the right: the values of what is selected, and the run. */
export function Details({ session, selected, change, fold, children }: Props) {
  const stage = useSession(session, ({ stage }) => stage);
  if (!stage) {
    return <Section title="Selected" aside={fold} />;
  }
  const { what, robot, sensor } = selected;
  const about = { session, stage, change };
  return (
    <>
      <div className="what">
        <Section title="Selected" aside={fold}>
          {what === "world" ? (
            <World stage={stage} />
          ) : what === "robot" ? (
            <Robot {...about} robot={robot} />
          ) : (
            <Sensor {...about} sensor={sensor} />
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
      {children(stage)}
    </>
  );
}

interface AboutProps extends Pick<Props, "session" | "change"> {
  stage: Stage;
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

function Robot({ session, stage, change, robot }: AboutProps & { robot: number }) {
  const moving = useSession(session, ({ frame }) => frame?.robots[robot]);
  const about = stage.robots[robot];
  return (
    about && (
      <>
        <Row name="Robot">{about.name}</Row>
        <Row name="Motion model">{about.kind}</Row>
        <Facts
          facts={about.facts}
          set={change && ((name, to) => change({ robot: [robot, name, to] }))}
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

function Sensor({ session, stage, change, sensor }: AboutProps & { sensor: number }) {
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
          set={change && ((name, to) => change({ sensor: [sensor, name, to] }))}
        />
        <hr />
        <LastReading session={session} sensor={sensor} />
      </>
    )
  );
}

function LastReading({ session, sensor }: { session: Watched; sensor: number }) {
  const read = useSession(session, ({ frame }) => frame?.sensors[sensor]);
  return (
    <>
      <Row name="Last reading">{read ? formatTime(read.time) : "none yet"}</Row>
      {read && <Facts facts={read.facts} isLive />}
    </>
  );
}
