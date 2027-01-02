import { type ReactNode, type Ref, useState } from "react";
import { Details } from "./Details";
import { Dock } from "./Dock";
import { Icon } from "./parts";
import { type SceneProps, SceneTree } from "./SceneTree";
import { type Change, useSession } from "./session";
import type { Stage } from "./stage";
import type { Theme } from "./theme";
import { type Stand, View } from "./View";

interface Props extends Omit<SceneProps, "fold"> {
  theme: Theme;
  /** Whether another view is shown. This one stays as it is meanwhile. */
  hidden: boolean;
  /** From where the world is seen at first, if not from the top. */
  from?: Stand | undefined;
  /** Gives from where it is seen now. */
  ref?: Ref<() => Stand>;
  /** The first tab of the dock, and what is in it. */
  first: readonly [string, (stage: Stage) => ReactNode];
  /** Sets something, if it can be set here. */
  change?: (change: Change) => Promise<boolean>;
  /** What is below the values at the right. */
  children: (stage: Stage) => ReactNode;
}

/** A world with everything round it: what World and Replay have in common. */
export function Bench(props: Props) {
  const { session, selected, select, layers, show, theme, hidden } = props;
  const { from, ref, first, change, children } = props;
  const openings = useSession(session, ({ openings }) => openings);
  const { robot } = selected;
  return (
    <div className="middle" hidden={hidden}>
      <Side name="scene" at="left">
        {(fold) => <SceneTree {...{ session, selected, select, layers, show, fold }} />}
      </Side>
      <View {...{ session, theme, layers, from, ref }} selected={robot} />
      <Dock key={openings} {...{ session, robot, first }} />
      <Side name="values" at="right">
        {(fold) => (
          <Details {...{ session, selected, change, fold }}>{children}</Details>
        )}
      </Side>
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
