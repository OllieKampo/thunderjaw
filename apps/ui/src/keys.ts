import type { Session } from "./session";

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
