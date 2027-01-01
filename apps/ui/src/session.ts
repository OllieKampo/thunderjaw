import { type Frame, readFrame } from "./frame";

/** How something is told to a robot or to the clock: `Command` in `core`. */
export type Command = { clock: "pause" | "resume" | { advance: number } };

/** The way to Rust. The window goes through Tauri, and a test has its own. */
export interface Link {
  /** Starts the frames. Each comes as bytes, in order. */
  open(frame: (bytes: ArrayBuffer) => void): Promise<void>;
  /** Says that this frame was drawn, so that another may come. */
  drawn(number: number): Promise<void>;
  /** Passes an order on. Fails with the reason if it is refused. */
  tell(command: Command): Promise<void>;
}

/**
 * The newest frame, and whoever wants to know of it.
 *
 * Frames come when Rust sends them, and are shown when the screen is drawn
 * anew. Only the newest is, and then Rust is told.
 */
export class Session {
  #link: Link;
  #frame: Frame | undefined;
  #problem: string | undefined;
  #waiting: ArrayBuffer | undefined;
  #listeners = new Set<() => void>();

  constructor(link: Link) {
    this.#link = link;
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

  /** What went wrong last, for the person to read. */
  get problem(): string | undefined {
    return this.#problem;
  }

  /** Calls `listener` after every change, until what this gives is called. */
  readonly subscribe = (listener: () => void): (() => void) => {
    this.#listeners.add(listener);
    return () => this.#listeners.delete(listener);
  };

  async start(): Promise<void> {
    await this.#try(this.#link.open((bytes) => this.#receive(bytes)));
  }

  async tell(command: Command): Promise<void> {
    await this.#try(this.#link.tell(command));
  }

  #receive(bytes: ArrayBuffer): void {
    if (!this.#waiting) {
      requestAnimationFrame(() => this.#show());
    }
    this.#waiting = bytes;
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
      this.#report(problem);
      return;
    }
    this.#changed();
    void this.#try(this.#link.drawn(this.#frame.number));
  }

  async #try(work: Promise<void>): Promise<void> {
    try {
      await work;
    } catch (problem) {
      this.#report(problem);
    }
  }

  #report(problem: unknown): void {
    this.#problem = problem instanceof Error ? problem.message : String(problem);
    this.#changed();
  }

  #changed(): void {
    for (const listener of this.#listeners) {
      listener();
    }
  }
}
