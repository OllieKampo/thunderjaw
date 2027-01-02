import type { ReactNode } from "react";
import { Section } from "./parts";
import type { Layers } from "./scene";
import { type Session, useSession } from "./session";
import type { Stage } from "./stage";
import { formatSetting } from "./text";

/** What is selected, whose values the other side shows. */
export interface Selection {
  what: "world" | "robot" | "sensor";
  /** The robot that is selected, or was last, by its place in the list. */
  robot: number;
  /** The sensor, by its place in the list of all. */
  sensor: number;
}

interface Props {
  session: Session;
  selected: Selection;
  select: (selection: Selection) => void;
  layers: Layers;
  show: (layers: Layers) => void;
  /** What folds the panel away. */
  fold: ReactNode;
}

const LAYERS: [keyof Layers, string, string?][] = [
  ["grid", "Grid"],
  ["axes", "Axes and frames"],
  ["driven", "Driven path", "key"],
  ["route", "Scripted route", "key route"],
  ["rays", "Lidar rays", "key"],
  ["bodies", "Collision shapes"],
];

/** The side at the left: what there is, and what is drawn of it. */
export function SceneTree({ session, selected, select, layers, show, fold }: Props) {
  const stage = useSession(session, ({ stage }) => stage);
  return (
    <>
      <Section title="Scene" aside={fold}>
        {stage && <Tree stage={stage} selected={selected} select={select} />}
      </Section>
      <Section title="Layers">
        {LAYERS.map(([layer, name, key]) => (
          <label className="layer" key={layer}>
            <input
              type="checkbox"
              checked={layers[layer]}
              onChange={({ target }) => show({ ...layers, [layer]: target.checked })}
            />
            {name}
            {key && <i className={key} />}
          </label>
        ))}
      </Section>
    </>
  );
}

function Tree({
  stage,
  selected,
  select,
}: { stage: Stage } & Pick<Props, "selected" | "select">) {
  const { robots, sensors, solids } = stage;
  const isIt = (what: Selection["what"], at: number) =>
    selected.what === what && (what === "world" || selected[what] === at);
  return (
    <ul className="tree">
      <Item
        name="World"
        about={`${solids.length} ${solids.length === 1 ? "shape" : "shapes"}`}
        isSelected={isIt("world", 0)}
        select={() => select({ ...selected, what: "world" })}
      />
      {robots.map(({ name, kind }, robot) => [
        <Item
          key={name}
          name={name}
          about={kind}
          isSelected={isIt("robot", robot)}
          select={() => select({ ...selected, what: "robot", robot })}
        />,
        sensors.map(
          (on, sensor) =>
            on.robot === robot && (
              <Item
                key={`${name}/${on.name}`}
                name={on.name}
                about={`${on.kind}, ${formatSetting(on.hz)} Hz`}
                isInside
                isSelected={isIt("sensor", sensor)}
                select={() => select({ what: "sensor", robot, sensor })}
              />
            ),
        ),
      ])}
    </ul>
  );
}

interface ItemProps {
  name: string;
  about: string;
  /** Whether it is on the one above. */
  isInside?: boolean;
  isSelected: boolean;
  select: () => void;
}

function Item({ name, about, isInside, isSelected, select }: ItemProps) {
  return (
    <li className={isInside ? "inside" : undefined}>
      <button type="button" className="item" aria-pressed={isSelected} onClick={select}>
        {name} <small>{about}</small>
      </button>
    </li>
  );
}
