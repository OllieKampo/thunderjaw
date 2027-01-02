import { Channel, invoke } from "@tauri-apps/api/core";
import type { Link } from "./session";
import type { Looks } from "./stage";

/** The way to Rust in the app's window: the commands of `apps/desktop`. */
export const tauri: Link = {
  async open(message) {
    const messages = new Channel<Looks | ArrayBuffer>();
    messages.onmessage = message;
    await invoke("open", { messages });
  },
  async drawn(number) {
    await invoke("drawn", { number });
  },
  async tell(command) {
    await invoke("tell", { command });
  },
  async handOver(robot, to) {
    await invoke("hand_over", { robot, to });
  },
  async change(change) {
    await invoke("change", { change });
  },
  async startAgain() {
    await invoke("start_again");
  },
  async plot(robot) {
    await invoke("plot", { robot });
  },
  async compare() {
    await invoke("compare");
  },
  async keep() {
    await invoke("keep");
  },
};
