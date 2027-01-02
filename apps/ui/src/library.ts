/**
 * What can be opened, as Rust lists it. The fields are those of `Lists` in
 * `apps/shell/src/library.rs`, which says more of each.
 *
 * Lengths are in seconds, and moments in milliseconds since 1970.
 */
export interface Lists {
  examples: Listed[];
  /** The folder that the person chose, if they did. */
  folder: Folder | null;
  /** The newest first. */
  recordings: Recorded[];
  /** What was opened last, the last one first. */
  recent: Recent[];
  /** What went wrong with remembering the folder and the recent files. */
  problem: string | null;
}

/** A file, by the list that it is in and its name there. */
export interface File {
  list: "examples" | "folder" | "recordings" | "recent";
  name: string;
}

export interface Folder {
  path: string;
  files: Listed[];
  /** Why they can't be listed. */
  problem: string | null;
}

/** A scenario. */
export interface Listed {
  name: string;
  /** What moves each of its robots, in words. */
  robots: string[];
  length: number;
  /** What it shows, by the comment at its top. */
  shows: string | null;
  /** Why it can't be played, in one line. */
  refused: string | null;
}

/** How a recording ends. */
export type Ending =
  "open" | "passed" | "failed" | "over" | "stopped" | "cut_off" | "refused";

export interface Recorded {
  name: string;
  /** When it was last written to. */
  at: number | null;
  /** How far it goes. */
  length: number;
  is: Ending;
  /** The first condition that was not met, or why it can't be read. */
  why: string | null;
}

export interface Recent {
  /** What names it in its list. */
  path: string;
  name: string;
  isRecording: boolean;
  /** When it was opened. */
  at: number;
}
