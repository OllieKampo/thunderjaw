import { Channel, invoke } from "@tauri-apps/api/core";
import type { Link, Source } from "./session";
import type { Looks } from "./stage";

/** The run, or the preview. */
const source = (preview: boolean): Source => ({
  async open(message) {
    const messages = new Channel<Looks | ArrayBuffer>();
    messages.onmessage = message;
    await invoke("open", { messages, preview });
  },
  async drawn(number) {
    await invoke("drawn", { number, preview });
  },
});

/** The way to Rust in the app's window: the commands of `apps/desktop`. */
export const tauri: Link = {
  ...source(false),
  preview: source(true),
  tell: (command) => invoke("tell", { command }),
  handOver: (robot, to) => invoke("hand_over", { robot, to }),
  change: (change) => invoke("change", { change }),
  startAgain: () => invoke("start_again"),
  plot: (robot) => invoke("plot", { robot }),
  compare: () => invoke("compare"),
  keep: () => invoke("keep"),
  wait: (waits) => invoke("wait", { waits }),
  lists: () => invoke("lists"),
  look: (file) => invoke("preview", { file }),
  playToEnd: () => invoke("play_to_end"),
  play: (file) => invoke("play", { file }),
  pick: () => invoke("pick"),
  choose: () => invoke("choose"),
  save: () => invoke("save"),
};
