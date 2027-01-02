import { Channel, invoke } from "@tauri-apps/api/core";
import type { Link, Part, Source } from "./session";
import type { Looks } from "./stage";

/** What a part of the window looks at. */
const source = (part: Part | "preview"): Source => ({
  async open(message) {
    const messages = new Channel<Looks | ArrayBuffer>();
    messages.onmessage = message;
    await invoke("open", { messages, part });
  },
  drawn: (number) => invoke("drawn", { number, part }),
  plot: (robot) => invoke("plot", { robot, part }),
});

/** The way to Rust in the app's window: the commands of `apps/desktop`. */
export const tauri: Link = {
  ...source("run"),
  preview: source("preview"),
  replay: {
    ...source("replay"),
    jump: (to) => invoke("jump", { to }),
    pace: (command) => invoke("pace", { command }),
    compare: () => invoke("check"),
    compareWith: () => invoke("check_with"),
  },
  watch: (part) => invoke("watch", { part }),
  tell: (command) => invoke("tell", { command }),
  handOver: (robot, to) => invoke("hand_over", { robot, to }),
  change: (change) => invoke("change", { change }),
  startAgain: () => invoke("start_again"),
  compare: () => invoke("compare"),
  keep: () => invoke("keep"),
  lists: () => invoke("lists"),
  look: (file) => invoke("preview", { file }),
  playToEnd: () => invoke("play_to_end"),
  play: (file) => invoke("play", { file }),
  playBack: (file) => invoke("play_back", { file }),
  pick: () => invoke("pick"),
  choose: () => invoke("choose"),
  save: () => invoke("save"),
};
