// @vitest-environment happy-dom
import { act } from "react";
import { createRoot, type Root } from "react-dom/client";
import { afterEach, beforeEach, expect, test, vi } from "vitest";
import { Shell } from "./Shell";
import { type Command, type Link, Session } from "./session";
import { storedBytes } from "./stored-frame";

vi.stubGlobal("IS_REACT_ACT_ENVIRONMENT", true);

/** Rust's end of the link: what it was told, and a way to send a frame. */
class Rust implements Link {
  drawnFrames: number[] = [];
  told: Command[] = [];
  refuse: string | undefined;
  #send: (bytes: ArrayBuffer) => void = () => {};

  async open(frame: (bytes: ArrayBuffer) => void) {
    this.#send = frame;
  }
  async drawn(number: number) {
    this.drawnFrames.push(number);
  }
  async tell(command: Command) {
    this.told.push(command);
    if (this.refuse) {
      // Tauri fails with the text itself, and not with an Error.
      throw this.refuse;
    }
  }

  /** Sends the stored frame with these numbers changed in it. */
  send(number: number, step: number, paused: boolean) {
    const bytes = storedBytes().buffer;
    const head = new DataView(bytes);
    head.setUint32(4, Number(paused), true);
    head.setFloat64(16, number, true);
    head.setFloat64(24, step, true);
    head.setFloat64(32, step * 0.002, true);
    this.#send(bytes);
  }

  sendBytes(bytes: ArrayBuffer) {
    this.#send(bytes);
  }
}

let rust: Rust;
let root: Root;
/** What waits for the screen to be drawn anew, which here is by hand. */
let waiting: FrameRequestCallback[];

const screen = () =>
  act(async () => {
    for (const draw of waiting.splice(0)) {
      draw(0);
    }
  });
const text = (selector: string) => document.querySelector(selector)?.textContent;
const button = (label: string) => {
  const found = document.querySelector<HTMLButtonElement>(`[aria-label="${label}"]`);
  if (!found) {
    throw new Error(`there is no button ${label}`);
  }
  return found;
};
const press = (label: string) => act(async () => button(label).click());

beforeEach(async () => {
  waiting = [];
  vi.stubGlobal("requestAnimationFrame", (draw: FrameRequestCallback) =>
    waiting.push(draw),
  );
  vi.spyOn(console, "error").mockImplementation(() => {});
  rust = new Rust();
  const session = new Session(rust);
  const place = document.body.appendChild(document.createElement("div"));
  root = createRoot(place);
  // There is no WebGL here, so every test also shows that the rest works.
  await act(async () => root.render(<Shell session={session} />));
  await session.start();
});

afterEach(async () => {
  await act(async () => root.unmount());
  document.body.replaceChildren();
  vi.restoreAllMocks();
});

test("without WebGL the view says so", () => {
  expect(text("main")).toContain("has no WebGL");
});

test("the time and the count are those of the newest frame, and Rust is told", async () => {
  expect(text(".status")).toContain("Starting");
  rust.send(1, 6200, false);
  rust.send(2, 6210, false);
  await screen();
  expect(text("time")).toBe("00:12.420");
  expect(text(".status")).toContain("Running");
  expect(text(".status")).toContain("Step 6,210 of 2 ms");
  expect(rust.drawnFrames).toEqual([2]);
});

test("the button pauses and resumes, by what the frame says", async () => {
  rust.send(1, 5, false);
  await screen();
  await press("Pause");
  // Nothing is paused until Rust says so.
  expect(button("Pause").disabled).toBe(false);
  rust.send(2, 5, true);
  await screen();
  expect(text(".status")).toContain("Paused");
  await press("Resume");
  expect(rust.told).toEqual([{ clock: "pause" }, { clock: "resume" }]);
});

test("one step can be taken only while time stands still", async () => {
  rust.send(1, 5, false);
  await screen();
  expect(button("One step").disabled).toBe(true);
  rust.send(2, 5, true);
  await screen();
  await press("One step");
  expect(rust.told).toEqual([{ clock: { advance: 0.002 } }]);
});

test("an order that Rust refuses says why", async () => {
  rust.refuse = "time goes ahead by whole steps";
  rust.send(1, 5, false);
  await screen();
  await press("Pause");
  expect(text(".problem")).toBe("time goes ahead by whole steps");
});

test("a frame that cannot be read says why, and is not called drawn", async () => {
  rust.sendBytes(new ArrayBuffer(10));
  await screen();
  expect(text(".problem")).toContain("at least 72 bytes");
  expect(rust.drawnFrames).toEqual([]);
});

test("the theme is the system's at the start", async () => {
  for (const theme of ["light", "dark"]) {
    vi.stubGlobal("matchMedia", (asked: string) => ({
      matches: asked === `(prefers-color-scheme: ${theme})`,
    }));
    await act(async () =>
      root.render(<Shell key={theme} session={new Session(rust)} />),
    );
    expect(document.documentElement.dataset.theme).toBe(theme);
  }
});

test("the other theme is a press away", async () => {
  const theme = () => document.documentElement.dataset.theme;
  const first = theme();
  const other = first === "light" ? "dark" : "light";
  await press(`Switch to the ${other} theme`);
  expect(theme()).toBe(other);
  await press(`Switch to the ${first} theme`);
  expect(theme()).toBe(first);
});
