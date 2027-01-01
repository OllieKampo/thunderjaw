import { Channel, invoke } from "@tauri-apps/api/core";
import type { Link } from "./session";

/** The way to Rust in the app's window: the commands of `apps/desktop`. */
export const tauri: Link = {
  async open(frame) {
    const frames = new Channel<ArrayBuffer>();
    frames.onmessage = frame;
    await invoke("open", { frames });
  },
  async drawn(number) {
    await invoke("drawn", { number });
  },
  async tell(command) {
    await invoke("tell", { command });
  },
};
