import { useSyncExternalStore } from "react";
import { type Frame, readFrame } from "./frame";
import type { File, Lists } from "./library";
import type { Action, Driver, Looks, Stage } from "./stage";

/** How something is told to a robot or to the clock: `Command` in `core`. */
export type Command =
  { robot: { robot: number; action: Action } } | { clock: ClockCommand };

export type ClockCommand = "pause" | "resume" | { advance: number } | { speed: number };

/**
 * Where the person wants to go in a recording: `Jump` in `apps/shell`. Either
 * to the moment after so many steps, or by so many of the moments at which
 * time can stand still.
 */
export type Jump = { to: number } | { by: number };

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

/** What a part of the window draws, as it comes from Rust. */
export interface Source {
  /**
   * Starts the messages, which come in order: first what the window looks at,
   * then the frames of that, each as bytes.
   */
  open(message: (message: Looks | ArrayBuffer) => void): Promise<void>;
  /** Says that this frame was drawn, so that another may come. */
  drawn(number: number): Promise<void>;
  /**
   * Has the plots of this robot from now on, or none. They come with each frame
   * of a run, and once with the stage of a recording.
   */
  plot(robot: number | null): Promise<void>;
}

/** A recording that is played back. */
export interface Playback extends Source {
  /** Goes to another moment. */
  jump(to: Jump): Promise<void>;
  /** Does what the clock is told. */
  pace(command: ClockCommand): Promise<void>;
  /** Runs it again without the window. The frames say what comes of it. */
  compare(): Promise<void>;
  /** The same with another recording, which the person picks. */
  compareWith(): Promise<void>;
}

/** What plays in a view of its own, and waits while another is shown. */
export type Part = "run" | "replay";

/**
 * The way to Rust. The window goes through Tauri, and a test has its own. What
 * is refused fails with the reason.
 */
export interface Link extends Source {
  /** What is in a file, before it is opened. */
  preview: Source;
  /** What is in the Replay view. */
  replay: Playback;
  /** The window shows this, and the other waits. Both do if it is neither. */
  watch(part: Part | null): Promise<void>;
  /** Passes an order on. */
  tell(command: Command): Promise<void>;
  /** Lets the person drive this robot from now on, or the script. */
  handOver(robot: number, to: Driver): Promise<void>;
  /** Sets something. */
  change(change: Change): Promise<void>;
  /** Plays the scenario from its start again. */
  startAgain(): Promise<void>;
  /** Runs it again without the window. The frames say what comes of it. */
  compare(): Promise<void>;
  /** Keeps a recording of this run, from its start to its end. */
  keep(): Promise<void>;
  /** Gives what can be opened, as it is now. */
  lists(): Promise<Lists>;
  /** Shows what is in this file in the preview, or what is wrong with it. */
  look(file: File): Promise<void>;
  /** Plays what is in the preview to its end, without the window. */
  playToEnd(): Promise<void>;
  /** Plays this file in place of the run that is there. */
  play(file: File): Promise<void>;
  /**
   * Plays this recording back, or the run that is there up to where it is if
   * it is null.
   */
  playBack(file: File | null): Promise<void>;
  /**
   * Lets the person pick a file, and plays it, or plays it back if it is a
   * recording. If it is refused, the preview says why. Null if they picked
   * none.
   */
  pick(): Promise<"played" | "replayed" | "refused" | null>;
  /** Lets the person choose the folder that is listed, and says if they did. */
  choose(): Promise<boolean>;
  /**
   * Lets the person say where to save what is on screen as a scenario. Gives
   * the file, or null if they did not.
   */
  save(): Promise<string | null>;
}

/**
 * What a part of the window looks at, the newest frame of it, and whoever
 * wants to know.
 *
 * Frames come when Rust sends them, and are shown when the screen is drawn
 * anew. Only the newest is, and then Rust is told.
 */
export class Watched {
  #source: Source;
  #stage: Stage | undefined;
  #refused: string | undefined;
  #isEmpty = false;
  #openings = 0;
  #frame: Frame | undefined;
  #broken: string | undefined;
  #refusal: string | undefined;
  #waiting: ArrayBuffer | undefined;
  #listeners = new Set<() => void>();
  /** The last that was passed on, until Rust has dealt with it. */
  #passing: Promise<unknown> = Promise.resolve();

  constructor(source: Source) {
    this.#source = source;
  }

  /** What stands still, if there is anything to see yet. */
  get stage(): Stage | undefined {
    return this.#stage;
  }

  /** Why there is nothing to see: what is wrong with the scenario. */
  get refused(): string | undefined {
    return this.#refused;
  }

  /** Whether nothing was opened yet. */
  get isEmpty(): boolean {
    return this.#isEmpty;
  }

  /** How often there was something else to look at. */
  get openings(): number {
    return this.#openings;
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

  /** Waits until there is something else to look at than after so many openings. */
  opened(before: number): Promise<void> {
    return new Promise((done) => {
      const look = () => {
        if (this.#openings > before) {
          stop();
          done();
        }
      };
      const stop = this.subscribe(look);
      look();
    });
  }

  /** Has the plots of this robot, and says whether Rust does it. */
  plot(robot: number | null): Promise<boolean> {
    return this.order(() => this.#source.plot(robot));
  }

  async start(): Promise<void> {
    await this.#source.open((message) => this.#receive(message)).catch(this.#break);
  }

  #receive(message: Looks | ArrayBuffer): void {
    if (message instanceof ArrayBuffer) {
      if (!this.#waiting) {
        requestAnimationFrame(() => this.#show());
      }
      this.#waiting = message;
      return;
    }
    if (message !== "nothing" && "again" in message) {
      this.#stage = message.again;
      this.changed();
      return;
    }
    // A frame from before belongs to another stage.
    this.#frame = undefined;
    this.#waiting = undefined;
    this.#isEmpty = message === "nothing";
    const { stage, refused }: { stage?: Stage; refused?: string } =
      message === "nothing" ? {} : message;
    this.#stage = stage;
    this.#refused = refused;
    this.#openings += 1;
    this.changed();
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
    this.changed();
    this.#source.drawn(this.#frame.number).catch(this.#break);
  }

  readonly #break = (problem: unknown): void => {
    this.#broken = inWords(problem);
    this.changed();
  };

  /**
   * Passes this on once Rust has dealt with what came before. It works on
   * several at once, and a robot that is told to stop before it is told to
   * drive would not stop.
   */
  protected order(pass: () => Promise<void>): Promise<boolean> {
    const passed = this.#passing.then(async () => {
      const [refusal] = await this.try(pass);
      return refusal === undefined;
    });
    this.#passing = passed;
    return passed;
  }

  /** Gives why Rust refused this, or its answer. */
  protected async try<T>(ask: () => Promise<T>): Promise<[string | undefined, T?]> {
    let result: [string | undefined, T?];
    try {
      result = [undefined, await ask()];
    } catch (problem) {
      result = [inWords(problem)];
    }
    if (result[0] !== this.#refusal) {
      this.#refusal = result[0];
      this.changed();
    }
    return result;
  }

  /** Done once Rust has dealt with all that was passed on. */
  protected get passed(): Promise<unknown> {
    return this.#passing;
  }

  protected changed(): void {
    for (const listener of this.#listeners) {
      listener();
    }
  }
}

/** A recording that the person plays back. */
export class Replay extends Watched {
  #link: Playback;

  constructor(link: Playback) {
    super(link);
    this.#link = link;
  }

  /** Each of these says whether Rust did it. If not, `problem` says why. */
  jump(to: Jump): Promise<boolean> {
    return this.order(() => this.#link.jump(to));
  }

  pace(command: ClockCommand): Promise<boolean> {
    return this.order(() => this.#link.pace(command));
  }

  compare(): Promise<boolean> {
    return this.order(() => this.#link.compare());
  }
}

/** The run that the person watches, and all that they do in the window. */
export class Session extends Watched {
  /** What is in a file, before it is opened. */
  readonly preview: Watched;
  /** What is in the Replay view. */
  readonly replay: Replay;
  #link: Link;
  #starts = 0;
  #lists: Lists | undefined;
  #looked: File | undefined;
  #isAsked = false;

  constructor(link: Link) {
    super(link);
    this.#link = link;
    this.preview = new Watched(link.preview);
    this.replay = new Replay(link.replay);
  }

  override async start(): Promise<void> {
    await Promise.all([super.start(), this.preview.start(), this.replay.start()]);
  }

  /** What can be opened, as it was last listed. */
  get lists(): Lists | undefined {
    return this.#lists;
  }

  /** The file in the preview, if it is in a list. */
  get looked(): File | undefined {
    return this.#looked;
  }

  /** Whether the person is asked for something in a dialog of the system. */
  get isAsked(): boolean {
    return this.#isAsked;
  }

  /** Each of these says whether Rust did it. If not, `problem` says why. */
  tell(command: Command): Promise<boolean> {
    return this.order(() => this.#link.tell(command));
  }

  handOver(robot: number, to: Driver): Promise<boolean> {
    return this.order(() => this.#link.handOver(robot, to));
  }

  change(change: Change): Promise<boolean> {
    return this.order(() => this.#link.change(change));
  }

  /** How often the run was started again. */
  get starts(): number {
    return this.#starts;
  }

  startAgain(): Promise<boolean> {
    this.#starts += 1;
    return this.order(() => this.#link.startAgain());
  }

  compare(): Promise<boolean> {
    return this.order(() => this.#link.compare());
  }

  keep(): Promise<boolean> {
    return this.order(() => this.#link.keep());
  }

  /** The window shows this, and the other waits. */
  watch(part: Part | null): Promise<boolean> {
    return this.order(() => this.#link.watch(part));
  }

  playToEnd(): Promise<boolean> {
    return this.order(() => this.#link.playToEnd());
  }

  play(file: File): Promise<boolean> {
    return this.order(() => this.#link.play(file));
  }

  /**
   * Plays this recording back, or the run up to where it is. It is there once
   * this is done.
   */
  async playBack(file?: File): Promise<boolean> {
    const { openings } = this.replay;
    const isThere = await this.order(() => this.#link.playBack(file ?? null));
    if (isThere) {
      await this.replay.opened(openings);
    }
    return isThere;
  }

  /** Shows this file in the preview. */
  async look(file: File): Promise<boolean> {
    this.#looked = file;
    this.changed();
    return this.order(() => this.#link.look(file));
  }

  /** Lists anew what can be opened. */
  list(): Promise<boolean> {
    return this.order(async () => {
      this.#lists = await this.#link.lists();
      this.changed();
    });
  }

  /** Lets the person pick a file, and says what plays now, if anything does. */
  async pick(): Promise<Part | undefined> {
    const { openings } = this.replay;
    const picked = await this.#ask(() => this.#link.pick());
    if (picked === "refused") {
      // The preview has what is wrong with it, and no list has the file.
      this.#looked = undefined;
      this.changed();
    } else if (picked === "replayed") {
      await this.replay.opened(openings);
      return "replay";
    }
    return picked === "played" ? "run" : undefined;
  }

  /** Lets the person pick a recording to compare the one in Replay with. */
  async compareWith(): Promise<void> {
    await this.#ask(() => this.#link.replay.compareWith());
  }

  /** Lets the person choose the folder that is listed. */
  async choose(): Promise<void> {
    if (await this.#ask(() => this.#link.choose())) {
      await this.list();
    }
  }

  /** Lets the person save what is on screen as a scenario, and gives the file. */
  async save(): Promise<string | undefined> {
    return (await this.#ask(() => this.#link.save())) ?? undefined;
  }

  /**
   * Asks for something that the person answers in a dialog of the system,
   * after what was ordered before. What is ordered next does not wait for the
   * answer: a robot has to stop as the dialog takes the keys away.
   */
  async #ask<T>(ask: () => Promise<T>): Promise<T | undefined> {
    if (this.#isAsked) {
      return undefined;
    }
    this.#isAsked = true;
    await this.passed;
    const [, answer] = await this.try(ask);
    this.#isAsked = false;
    return answer;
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
export function useSession<S extends Watched, T>(
  session: S,
  pick: (session: S) => T,
): T {
  return useSyncExternalStore(session.subscribe, () => pick(session));
}
