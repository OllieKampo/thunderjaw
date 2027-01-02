import { useSyncExternalStore } from "react";
import { type Frame, readFrame } from "./frame";
import type { Action, Driver, Looks, Stage } from "./stage";

/** How something is told to a robot or to the clock: `Command` in `core`. */
export type Command =
  | { robot: { robot: number; action: Action } }
  | { clock: "pause" | "resume" | { advance: number } | { speed: number } };

/**
 * What the person sets while a run goes: `Change` in `apps/shell`. A robot and
 * a sensor go by their places in the stage's lists, and what is set there by
 * the name of its fact.
 */
export type Change =
  | { robot: [number, string, number] }
  | { sensor: [number, string, number] }
  | { length: number }
  | { seed: string }
  | "nextSeed"
  | "asInTheFile";

/** The way to Rust. The window goes through Tauri, and a test has its own. */
export interface Link {
  /**
   * Starts the messages, which come in order: first what the window looks at,
   * then the frames of that, each as bytes.
   */
  open(message: (message: Looks | ArrayBuffer) => void): Promise<void>;
  /** Says that this frame was drawn, so that another may come. */
  drawn(number: number): Promise<void>;
  /** Passes an order on. Fails with the reason if it is refused. */
  tell(command: Command): Promise<void>;
  /** Lets the person drive this robot from now on, or the script. */
  handOver(robot: number, to: Driver): Promise<void>;
  /** Sets something. Fails with the reason if it is refused. */
  change(change: Change): Promise<void>;
  /** Plays the scenario from its start again. */
  startAgain(): Promise<void>;
  /** Has the plots of this robot in each frame from now on, or none. */
  plot(robot: number | null): Promise<void>;
  /** Runs it again without the window. The frames say what comes of it. */
  compare(): Promise<void>;
  /** Keeps a recording of this run, from its start to its end. */
  keep(): Promise<void>;
}

/**
 * What the window looks at, the newest frame of it, and whoever wants to know.
 *
 * Frames come when Rust sends them, and are shown when the screen is drawn
 * anew. Only the newest is, and then Rust is told.
 */
export class Session {
  #link: Link;
  #stage: Stage | undefined;
  #refused: string | undefined;
  #frame: Frame | undefined;
  #refusal: string | undefined;
  #broken: string | undefined;
  #starts = 0;
  /** The last that was passed on, until Rust has dealt with it. */
  #passing: Promise<unknown> = Promise.resolve();
  #waiting: ArrayBuffer | undefined;
  #listeners = new Set<() => void>();

  constructor(link: Link) {
    this.#link = link;
  }

  /** What stands still, if there is anything to see yet. */
  get stage(): Stage | undefined {
    return this.#stage;
  }

  /** Why there is nothing to see: what is wrong with the scenario. */
  get refused(): string | undefined {
    return this.#refused;
  }

  /** The frame on the screen, if any came yet. */
  get frame(): Frame | undefined {
    return this.#frame;
  }

  /**
   * Whether a newer frame has come, which is shown when the screen is next
   * drawn anew.
   */
  get waiting(): boolean {
    return this.#waiting !== undefined;
  }

  /**
   * What is wrong, for the person to read: why no frame can be shown, or why
   * the last order was refused.
   */
  get problem(): string | undefined {
    return this.#broken ?? this.#refusal;
  }

  /** Calls `listener` after every change, until what this gives is called. */
  readonly subscribe = (listener: () => void): (() => void) => {
    this.#listeners.add(listener);
    return () => this.#listeners.delete(listener);
  };

  async start(): Promise<void> {
    await this.#link.open((message) => this.#receive(message)).catch(this.#break);
  }

  /** Each of these says whether Rust did it. If not, `problem` says why. */
  tell(command: Command): Promise<boolean> {
    return this.#order(() => this.#link.tell(command));
  }

  handOver(robot: number, to: Driver): Promise<boolean> {
    return this.#order(() => this.#link.handOver(robot, to));
  }

  change(change: Change): Promise<boolean> {
    return this.#order(() => this.#link.change(change));
  }

  /** How often the run was started again. */
  get starts(): number {
    return this.#starts;
  }

  startAgain(): Promise<boolean> {
    this.#starts += 1;
    return this.#order(() => this.#link.startAgain());
  }

  plot(robot: number | null): Promise<boolean> {
    return this.#order(() => this.#link.plot(robot));
  }

  compare(): Promise<boolean> {
    return this.#order(() => this.#link.compare());
  }

  keep(): Promise<boolean> {
    return this.#order(() => this.#link.keep());
  }

  #receive(message: Looks | ArrayBuffer): void {
    if (message instanceof ArrayBuffer) {
      if (!this.#waiting) {
        requestAnimationFrame(() => this.#show());
      }
      this.#waiting = message;
      return;
    }
    if ("again" in message) {
      this.#stage = message.again;
      this.#changed();
      return;
    }
    // A frame from before belongs to another stage.
    this.#frame = undefined;
    this.#waiting = undefined;
    this.#stage = "stage" in message ? message.stage : undefined;
    this.#refused = "refused" in message ? message.refused : undefined;
    this.#changed();
  }

  #show(): void {
    const bytes = this.#waiting;
    this.#waiting = undefined;
    if (!bytes) {
      return;
    }
    try {
      this.#frame = readFrame(bytes);
    } catch (problem) {
      // Rust is not told, so after two of these it sends no more.
      this.#break(problem);
      return;
    }
    this.#changed();
    this.#link.drawn(this.#frame.number).catch(this.#break);
  }

  /**
   * Passes this on once Rust has dealt with what came before. It works on
   * several at once, and a robot that is told to stop before it is told to
   * drive would not stop.
   */
  #order(pass: () => Promise<void>): Promise<boolean> {
    const passed = this.#passing.then(async () => {
      let refusal: string | undefined;
      try {
        await pass();
      } catch (problem) {
        refusal = inWords(problem);
      }
      if (refusal !== this.#refusal) {
        this.#refusal = refusal;
        this.#changed();
      }
      return refusal === undefined;
    });
    this.#passing = passed;
    return passed;
  }

  readonly #break = (problem: unknown): void => {
    this.#broken = inWords(problem);
    this.#changed();
  };

  #changed(): void {
    for (const listener of this.#listeners) {
      listener();
    }
  }
}

/** What went wrong. Tauri fails with the text itself, and not with an Error. */
function inWords(problem: unknown): string {
  return problem instanceof Error ? problem.message : String(problem);
}

/**
 * One value of the newest frame, or of the session. Whoever calls this is
 * drawn again only when that value changes, so one that changes with every
 * frame belongs in a component of its own. A list or an object of a frame is
 * another one each time.
 */
export function useSession<T>(session: Session, pick: (session: Session) => T): T {
  return useSyncExternalStore(session.subscribe, () => pick(session));
}
