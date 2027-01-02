import type { Jump, Replay, Session } from "./session";

/** What is pressed to drive, by the browser's names. */
const ARROWS = ["ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight"];

/** What has a use of its own for the arrows. */
const TAKES_ARROWS = "select, textarea, input:not([type=checkbox])";

/**
 * Drives a robot by the arrow keys, for as long as a person has it. An arrow
 * that is held is an order, and with none held the robot stops. Which order it
 * is, Rust has worked out.
 */
export class Keys {
  #session: Session;
  #robot: number;
  #held = new Set<string>();
  /** The last order, as text. Empty if that was to stop. */
  #told = "";
  #starts: number;

  constructor(session: Session, robot: number) {
    this.#session = session;
    this.#robot = robot;
    this.#starts = session.starts;
  }

  /** Listens to this window, until what it gives is called. */
  listen(window: Window): () => void {
    const press = (event: KeyboardEvent) => this.#press(event);
    const release = ({ key }: KeyboardEvent) => this.#release(key);
    const letGo = () => this.#letGo();
    window.addEventListener("keydown", press);
    window.addEventListener("keyup", release);
    // The keys may come up while another window has them.
    window.addEventListener("blur", letGo);
    // A key may be held already when the person gets the robot.
    const ignore = this.#session.subscribe(() => this.#order());
    return () => {
      ignore();
      letGo();
      window.removeEventListener("keydown", press);
      window.removeEventListener("keyup", release);
      window.removeEventListener("blur", letGo);
    };
  }

  #press(event: KeyboardEvent): void {
    const isArrow = ARROWS.includes(event.key);
    if (!isArrow && event.key !== "Shift") {
      return;
    }
    if (isArrow) {
      const isShortcut = event.ctrlKey || event.altKey || event.metaKey;
      if (isShortcut || (event.target as Element | null)?.closest?.(TAKES_ARROWS)) {
        return;
      }
      // It would scroll a panel as well.
      event.preventDefault();
    }
    this.#held.add(event.key);
    this.#order();
  }

  #release(key: string): void {
    if (this.#held.delete(key)) {
      this.#order();
    }
  }

  #letGo(): void {
    this.#held.clear();
    this.#order();
  }

  /** Sends the order of the keys that are held, if it is another one. */
  #order(): void {
    const robot = this.#session.stage?.robots[this.#robot];
    const isMine = robot?.driver === "person";
    if (!isMine || this.#starts !== this.#session.starts) {
      // It stands after a new start, and as the person takes it over, whatever
      // it was told before.
      this.#starts = this.#session.starts;
      this.#told = "";
    }
    if (!isMine) {
      return;
    }
    const is = (key: string) => Number(this.#held.has(key));
    const along = 1 + is("ArrowUp") - is("ArrowDown");
    const round = 1 + is("ArrowLeft") - is("ArrowRight");
    const isStill = along === 1 && round === 1;
    const action = robot.keys[is("Shift")]?.[along]?.[round];
    // The same keys are another order once the robot has another top speed.
    const told = isStill ? "" : JSON.stringify(action);
    if (told !== this.#told && action) {
      this.#told = told;
      this.#session.tell({ robot: { robot: this.#robot, action } });
    }
  }
}

/** What is pressed to go about in a recording, and where it leads. */
const WAYS: Record<string, (steps: number) => Jump> = {
  ArrowLeft: () => ({ by: -1 }),
  ArrowRight: () => ({ by: 1 }),
  Home: () => ({ to: 0 }),
  End: (steps) => ({ to: steps }),
};

/**
 * Plays a recording by the space bar, and goes about in it by the arrows, Home
 * and End. Listens to this window until what it gives is called.
 */
export function playByKeys(replay: Replay, window: Window): () => void {
  const press = (event: KeyboardEvent) => {
    const { stage, frame } = replay;
    const way = WAYS[event.key];
    const isSpace = event.key === " " && !event.repeat;
    // The space bar presses a button that somebody went to by the keyboard.
    const takes = isSpace ? "button, select, textarea, input" : TAKES_ARROWS;
    const isShortcut = event.ctrlKey || event.altKey || event.metaKey;
    const isTaken = (event.target as Element | null)?.closest?.(takes);
    if (!stage?.recording || !(way || isSpace) || isShortcut || isTaken) {
      return;
    }
    event.preventDefault();
    if (way) {
      replay.jump(way(stage.recording.steps));
    } else {
      replay.pace(frame?.state === "paused" ? "resume" : "pause");
    }
  };
  window.addEventListener("keydown", press);
  window.addEventListener("click", leaveButton);
  return () => {
    window.removeEventListener("keydown", press);
    window.removeEventListener("click", leaveButton);
  };
}

/**
 * Takes the focus from a button that was clicked. The space bar would press it
 * once more, and nobody means that.
 */
export function leaveButton({ detail, target }: Pick<MouseEvent, "detail" | "target">) {
  // It is zero if the keyboard pressed it.
  if (detail > 0) {
    (target as Element | null)?.closest?.("button")?.blur();
  }
}
