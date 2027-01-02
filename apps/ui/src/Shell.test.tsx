// @vitest-environment happy-dom
import { act } from "react";
import { createRoot, type Root } from "react-dom/client";
import { afterEach, beforeEach, expect, test, vi } from "vitest";
import type { Compared, Frame } from "./frame";
import { Shell } from "./Shell";
import { type Change, type Command, type Link, Session } from "./session";
import type { Driver, Stage } from "./stage";
import { bytesWith, quiet, storedStage } from "./stored";

vi.stubGlobal("IS_REACT_ACT_ENVIRONMENT", true);

/** Rust's end of the link: what it was told, and a way to send a frame. */
class Rust implements Link {
  drawnFrames: number[] = [];
  plotted: (number | null)[] = [];
  told: (Command | Change | "start again" | "compare" | "keep" | [number, Driver])[] =
    [];
  refuse: string | undefined;
  // `Scenarios.test.tsx` has what belongs to the files.
  preview = quiet.preview;
  watch = quiet.watch;
  lists = quiet.lists;
  look = quiet.look;
  playToEnd = quiet.playToEnd;
  play = quiet.play;
  // And `Replay.test.tsx` what belongs to recordings.
  replay = quiet.replay;
  playBack = quiet.playBack;
  pick = quiet.pick;
  choose = quiet.choose;
  save: Link["save"] = quiet.save;
  #send: Parameters<Link["open"]>[0] = () => {};

  async open(message: Parameters<Link["open"]>[0]) {
    this.#send = message;
    message({ stage: storedStage() });
  }
  async drawn(number: number) {
    this.drawnFrames.push(number);
  }
  async tell(command: Rust["told"][number]) {
    this.told.push(command);
    if (this.refuse) {
      // Tauri fails with the text itself, and not with an Error.
      throw this.refuse;
    }
  }
  handOver(robot: number, to: Driver) {
    return this.tell([robot, to]);
  }
  change(change: Change) {
    return this.tell(change);
  }
  startAgain() {
    return this.tell("start again");
  }
  async plot(robot: number | null) {
    this.plotted.push(robot);
  }
  compare() {
    return this.tell("compare");
  }
  keep() {
    return this.tell("keep");
  }

  /** Sends the stored frame with other values in it. */
  send(
    number: number,
    step: number,
    state: Frame["state"],
    changed: Partial<Frame> = {},
  ) {
    this.#send(bytesWith({ number, step, time: step * 0.002, state, ...changed }));
  }

  /** Sends the stage once more, after this was done to it. */
  again(change: (stage: Stage) => void) {
    const again = storedStage();
    change(again);
    this.#send({ again });
  }

  sendBytes(bytes: ArrayBuffer) {
    this.#send(bytes);
  }
}

let rust: Rust;
let session: Session;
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
/** What each of these says, in the order of the page. */
const texts = (selector: string) =>
  [...document.querySelectorAll(selector)].map(({ textContent }) => textContent);
/** Picks one line of the scene, by all that it says. */
const pick = (says: string) =>
  act(async () =>
    [...document.querySelectorAll<HTMLButtonElement>(".tree button")]
      .find(({ textContent }) => textContent === says)
      ?.click(),
  );
const input = (label: string) => {
  const found = document.querySelector<HTMLInputElement>(
    `input[aria-label="${label}"]`,
  );
  if (!found) {
    throw new Error(`there is nothing to put ${label} in`);
  }
  return found;
};
/** Types or moves it to this, as far as the page can tell. */
const enter = (label: string, value: string) =>
  act(async () => {
    // React looks out for who sets it in any other way.
    const { prototype } = HTMLInputElement;
    Object.getOwnPropertyDescriptor(prototype, "value")?.set?.call(input(label), value);
    input(label).dispatchEvent(new Event("input", { bubbles: true }));
  });
const letGo = (label: string) =>
  act(async () => input(label).dispatchEvent(new Event("change", { bubbles: true })));
/** The values at the right, by name. */
const values = () =>
  Object.fromEntries(
    [...document.querySelectorAll(".side.right .row")].map((row) => [
      row.firstChild?.textContent,
      row.lastChild?.textContent,
    ]),
  );

beforeEach(async () => {
  waiting = [];
  vi.stubGlobal("requestAnimationFrame", (draw: FrameRequestCallback) =>
    waiting.push(draw),
  );
  vi.spyOn(console, "error").mockImplementation(() => {});
  rust = new Rust();
  session = new Session(rust);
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
  rust.send(1, 6200, "running");
  rust.send(2, 6210, "running");
  await screen();
  expect(text("time")).toBe("00:12.420");
  expect(text(".status")).toContain("Running");
  expect(text(".status")).toContain("Step 6,210 of 2 ms");
  expect(rust.drawnFrames).toEqual([2]);
});

test("the button pauses and resumes, by what the frame says", async () => {
  rust.send(1, 5, "running");
  await screen();
  await press("Pause");
  // Nothing is paused until Rust says so.
  expect(button("Pause").disabled).toBe(false);
  rust.send(2, 5, "paused");
  await screen();
  expect(text(".status")).toContain("Paused");
  await press("Resume");
  expect(rust.told).toEqual([{ clock: "pause" }, { clock: "resume" }]);
});

test("one step can be taken only while time stands still", async () => {
  rust.send(1, 5, "running");
  await screen();
  expect(button("One step").disabled).toBe(true);
  rust.send(2, 5, "paused");
  await screen();
  await press("One step");
  expect(rust.told).toEqual([{ clock: { advance: 0.002 } }]);
});

test("the speed is picked from those of the shell", async () => {
  rust.send(1, 5, "running", { speed: 0.5 });
  await screen();
  const speeds = document.querySelector<HTMLSelectElement>('[aria-label="Speed"]');
  if (!speeds) {
    throw new Error("there is no speed to pick");
  }
  expect(speeds.selectedOptions[0]?.textContent).toBe("0.5×");
  expect(texts('[aria-label="Speed"] option').at(-1)).toBe("10×");
  await act(async () => {
    speeds.selectedIndex = speeds.options.length - 1;
    speeds.dispatchEvent(new Event("change", { bubbles: true }));
  });
  expect(rust.told).toEqual([{ clock: { speed: 10 } }]);
});

test("a run that has ended can only be started again", async () => {
  expect(button("Start again").disabled).toBe(true);
  rust.send(1, 2000, "passed");
  await screen();
  expect(button("Pause").disabled).toBe(true);
  expect(button("One step").disabled).toBe(true);
  await press("Start again");
  expect(rust.told).toEqual(["start again"]);
});

test("a run is recorded once, and the window says where", async () => {
  rust.send(1, 5, "running");
  await screen();
  expect(text(".status")).not.toContain("Record");
  await press("Record this run, from its start");
  expect(rust.told).toEqual(["keep"]);
  const recording = "C:\\Users\\a\\recordings\\route-1.tjlog";
  rust.send(2, 5, "running", { recording });
  await screen();
  expect(button("This run is recorded").disabled).toBe(true);
  expect(text(".status")).toContain("Recording to route-1.tjlog");
  expect(values()).toMatchObject({ Recording: recording });
  rust.send(3, 2000, "passed", { recording });
  await screen();
  expect(text(".status")).toContain("Recorded in route-1.tjlog");
});

test("an order that Rust refuses says why, until one is carried out", async () => {
  rust.refuse = "time goes ahead by whole steps";
  rust.send(1, 5, "running");
  await screen();
  await press("Pause");
  expect(text(".problem")).toBe("time goes ahead by whole steps");
  rust.refuse = undefined;
  await press("Pause");
  expect(text(".problem")).toBeUndefined();
});

test("a frame that cannot be read says why, and is not called drawn", async () => {
  rust.sendBytes(new ArrayBuffer(10));
  await screen();
  // An order that is carried out does not make it any better.
  await act(async () => session.tell({ clock: "pause" }));
  expect(text(".problem")).toContain("the window reads frames of version");
  expect(rust.drawnFrames).toEqual([]);
});

test("the scene lists the robots, each with its sensors", () => {
  expect(texts(".tree button")).toEqual([
    "World 4 shapes",
    "rover Differential drive",
    "wheels Wheel odometry, 50 Hz",
    "lidar Lidar 2D, 10 Hz",
    "car Ackermann steering",
    "imu IMU, 100 Hz",
    "platform Omnidirectional",
    "gps GPS, 2 Hz",
  ]);
  expect(texts('.tree [aria-pressed="true"]')).toEqual(["rover Differential drive"]);
});

test("the values are those of what is selected", async () => {
  // Before the first frame there is only what the scenario says.
  expect(values()).toMatchObject({ Robot: "rover", "Wheel base": "0.3 m" });
  expect(values()).not.toHaveProperty("Place");
  rust.send(1, 1000, "running");
  await screen();
  expect(values()).toMatchObject({
    Place: "5001.99, -3999.26 m",
    Heading: "0.46 rad (26°)",
    Speed: "0.99 m/s",
    Order: "1 m/s, turn 0.1 rad/s",
    Collisions: "0",
  });
  expect(texts(".side.right h2")).toEqual(["Selected", "wheels", "lidar", "Run"]);

  await pick("car Ackermann steering");
  expect(values()).toMatchObject({
    Robot: "car",
    Since: "00:01.000",
    "Max steering angle": "0.6 rad (34.4°)",
  });
  await pick("gps GPS, 2 Hz");
  expect(values()).toMatchObject({ Sensor: "gps", On: "platform", Rate: "2 Hz" });
  await pick("World 4 shapes");
  expect(values()).toMatchObject({
    Shapes: "4",
    Robots: "3",
    Size: "5 × 6.21 × 1.5 m",
    Middle: "5000.60, -3999.89 m",
  });
  // The run is there whatever is selected.
  expect(values()).toMatchObject({ Length: "4 s" });
  expect(input("Seed").value).toBe("18446744073709551615");
});

test("what goes wrong in the run is told, and what was refused before it", async () => {
  const problem = "the recording was cut off: the disk is full";
  rust.send(1, 5, "running", { problem });
  await screen();
  expect(text(".problem")).toBe(problem);
  rust.send(2, 6, "broken", { problem: "a robot goes too far" });
  await screen();
  expect(text(".problem")).toBe("a robot goes too far");
  expect(text(".top .badge")).toBe("Stopped");
  expect(button("Pause").disabled).toBe(true);
  rust.refuse = "the folder cannot be made";
  await press("Record this run, from its start");
  expect(text(".problem")).toBe("the folder cannot be made");
});

test("a side folds away and comes back", async () => {
  await press("Hide the scene");
  expect(document.querySelector(".tree")).toBeNull();
  await press("Show the scene");
  expect(document.querySelector(".tree")).not.toBeNull();
  await press("Hide the values");
  expect(values()).toEqual({});
});

test("the script shows the order that was given last", async () => {
  const given = () => texts(".script [aria-current] .order");
  expect(given()).toEqual([]);
  rust.send(1, 5, "running", { given: 0 });
  await screen();
  expect(given()).toEqual([]);
  // Rust says how many were, whatever the time is.
  rust.send(2, 5, "running", { given: 2 });
  await screen();
  expect(given()).toEqual(["0.2 m/s, sideways 0.4 m/s"]);
});

test("the person takes over the robot that is selected, and gives it back", async () => {
  await pick("car Ackermann steering");
  expect(texts(".side.right h3")).toEqual(["Who drives the car"]);
  const driver = () => text('[aria-label="Who drives"] [aria-pressed="true"]');
  expect(driver()).toBe("Script");
  expect(text(".status")).toContain("Orders from the script");
  await press("You, by the arrow keys");
  expect(rust.told).toEqual([[1, "person"]]);
  // Nobody else drives until Rust says so.
  expect(driver()).toBe("Script");
  await act(async () =>
    rust.again(({ robots, script }) => {
      for (const robot of robots.slice(1, 2)) {
        robot.driver = "person";
      }
      for (const line of script) {
        line.leftOut = line.robot === 1;
      }
    }),
  );
  expect(driver()).toBe("You, by the arrow keys");
  expect(text(".status")).toContain("Orders from you");
  expect(text(".note")).toContain("Shift");
  expect(texts(".left-out .order")).toEqual(["0.5 m/s, turn 0.3 rad/s"]);

  const arrow = new KeyboardEvent("keydown", { key: "ArrowUp" });
  await act(async () => window.dispatchEvent(arrow));
  await pick("rover Differential drive");
  expect(text(".status")).toContain("Orders from the script");
  await pick("car Ackermann steering");
  await act(async () =>
    document
      .querySelector<HTMLButtonElement>('[aria-label="Who drives"] button')
      ?.click(),
  );
  const order = (action: unknown) => ({ robot: { robot: 1, action } });
  const velocity = { forward: 0.5, sideways: 0, up: 0, turn: 0 };
  expect(rust.told.slice(1)).toEqual([
    order({ velocity }),
    order("stop"),
    [1, "script"],
  ]);
});

test("a slider sets what it says once it is let go", async () => {
  expect(input("Max speed")).toMatchObject({ min: "0.1", max: "2", step: "0.05" });
  await enter("Max speed", "1.2");
  await enter("Max speed", "1.5");
  expect(values()).toMatchObject({ "Max speed": "1.5 m/s" });
  expect(rust.told).toEqual([]);
  await letGo("Max speed");
  expect(rust.told).toEqual([{ robot: [0, "Max speed", 1.5] }]);
  // It is there before Rust says so, and is Rust's from then on.
  expect(values()).toMatchObject({ "Max speed": "1.5 m/s" });
  const speed = (stage: Stage, to: number) => {
    const fact = stage.robots[0]?.facts.find(({ name }) => name === "Max speed");
    fact?.value.splice(0, 1, to);
  };
  await act(async () => rust.again((stage) => speed(stage, 1.5)));
  expect(input("Max speed").value).toBe("1.5");
  await act(async () => rust.again((stage) => speed(stage, 1)));
  expect(input("Max speed").value).toBe("1");

  rust.refuse = "it goes too far";
  await enter("Max speed", "2");
  await letGo("Max speed");
  expect(text(".problem")).toBe("it goes too far");
  expect(values()).toMatchObject({ "Max speed": "1 m/s" });
});

test("a sensor and the run have sliders too", async () => {
  await pick("lidar Lidar 2D, 10 Hz");
  await enter("Beams", "90");
  await letGo("Beams");
  await enter("Length", "20");
  await letGo("Length");
  expect(rust.told).toEqual([{ sensor: [1, "Beams", 90] }, { length: 20 }]);
  // What nobody can change has none.
  expect(() => input("Min range")).toThrow();
});

test("a seed is typed, or the next one is taken", async () => {
  const leave = () => act(async () => input("Seed").blur());
  const press = (key: string) =>
    act(async () =>
      input("Seed").dispatchEvent(new KeyboardEvent("keydown", { key, bubbles: true })),
    );
  input("Seed").focus();
  await enter("Seed", "12");
  await press("Escape");
  expect(input("Seed").value).toBe("18446744073709551615");
  await enter("Seed", " 007 ");
  await press("Enter");
  expect(rust.told.splice(0)).toEqual([{ seed: "7" }]);
  await act(async () =>
    rust.again((stage) => {
      stage.seed = "7";
    }),
  );
  expect(input("Seed").value).toBe("7");
  // The same one is nothing new.
  input("Seed").focus();
  await enter("Seed", "07");
  await leave();
  expect(input("Seed").value).toBe("7");
  expect(rust.told).toEqual([]);

  rust.refuse = "a seed is a whole number";
  input("Seed").focus();
  await enter("Seed", "x");
  await leave();
  expect(rust.told.splice(0)).toEqual([{ seed: "x" }]);
  expect(input("Seed").value).toBe("7");
  expect(text(".problem")).toBe("a seed is a whole number");
  rust.refuse = undefined;
  await act(async () => button("Next seed").click());
  expect(rust.told).toEqual(["nextSeed"]);
});

/** What is not said of a comparison. */
const FOUND: Compared = {
  with: null,
  is: "busy",
  time: 0,
  step: 0,
  why: null,
  leftOut: [],
};

test("the run is compared with one without the window, and the window says how", async () => {
  const again = "Run headless and compare";
  const says = async (number: number, found: Partial<Compared> | null) => {
    const compared = found && { ...FOUND, ...found };
    rust.send(number, 6200, "running", { compared });
    await screen();
    return text(".side.right output.note");
  };
  expect(await says(1, null)).toBe("");
  await press(again);
  expect(rust.told).toEqual(["compare"]);
  expect(await says(2, { is: "busy" })).toContain("run again");
  expect(button(again).disabled).toBe(true);
  expect(await says(3, { is: "same", time: 12 })).toBe(
    "The same up to 00:12.000, run again without the window.",
  );
  expect(button(again).disabled).toBe(false);
  expect(await says(4, { is: "whole", time: 16 })).toBe(
    "The same to its end, run again without the window.",
  );
  const why = "the robots move in another way";
  expect(await says(5, { is: "different", time: 3.214, why })).toBe(
    "Another run from 00:03.214 on: the robots move in another way.",
  );
  expect(await says(6, { is: "failed", why: "its log is empty" })).toBe(
    "It can't be compared: its log is empty.",
  );
});

test("all settings go back to those of the file", async () => {
  const back = "Settings as in the file";
  expect(button(back).disabled).toBe(true);
  await act(async () =>
    rust.again((stage) => {
      stage.asInTheFile = false;
    }),
  );
  await press(back);
  expect(rust.told).toEqual(["asInTheFile"]);
});

test("each condition shows how it stands, and at the end the runner's words", async () => {
  expect(new Set(texts(".check .badge"))).toEqual(new Set(["Open"]));
  rust.send(1, 1000, "running");
  await screen();
  expect(texts(".check .badge")).toEqual(["Open", "Fail", "Pass", "So far", "Open"]);
  expect(texts(".check small")[0]).toBe("0.74 m away, at most 3 at the end");
  rust.send(2, 2000, "failed", {
    checks: [
      { is: "passed", value: 0.573, answer: "0.573 at 4 s, with 2.43 to spare" },
    ],
  });
  await screen();
  expect(texts(".check .badge")[0]).toBe("Pass");
  expect(texts(".check small")[0]).toBe(
    "0.573 at 4 s, with 2.43 to spare; at most 3 at the end",
  );
  expect(text(".top .badge")).toBe("Failed");
});

test("the plots are those of the selected robot, while they are looked at", async () => {
  await press("Plots");
  expect(rust.plotted).toEqual([0]);
  await pick("platform Omnidirectional");
  expect(rust.plotted).toEqual([0, 2]);
  rust.send(1, 1200, "running");
  await act(async () =>
    rust.again((stage) => {
      for (const robot of stage.robots) {
        robot.takenOver = [0.6];
      }
    }),
  );
  await screen();
  expect(texts(".plot h3")).toEqual([
    "Speed, m/s",
    "Turn, rad/s",
    "Off the true place, m",
  ]);
  expect(texts(".plot:first-child figcaption > span")).toEqual(["true", "ordered"]);
  expect(texts(".plot:first-child .height")).toEqual(["0", "0.2", "0.4", "0.6"]);
  expect(texts(".plot:first-child .time")).toEqual(["0", "1", "2 s"]);
  const way = (selector: string) =>
    document.querySelector(`.plot path${selector}`)?.getAttribute("d") ?? "";
  // The stored frame shows 2.4 s, and its first point is after a step of 2 ms.
  expect(way(".true")).toMatch(/^M0\.08 100\.00L0\.67 100\.00L/);
  // It stays at one height until it is told something else.
  expect(way(".ordered")).toMatch(/^M0\.08 100\.00H0\.67V100\.00H/);
  expect(document.querySelectorAll(".plot circle").length).toBe(4);
  expect(way(".taken")).toBe("M25 0V100");

  // The dots move on with the time, and none is made anew.
  const dots = [...document.querySelectorAll(".plot circle")];
  const at = dots.map((dot) => dot.getAttribute("cx"));
  rust.send(2, 2400, "running");
  await screen();
  expect([...document.querySelectorAll(".plot circle")]).toEqual(dots);
  expect(dots.every((dot) => dot.isConnected)).toBe(true);
  expect(dots.map((dot) => dot.getAttribute("cx"))).not.toEqual(at);

  await press("Log");
  expect(rust.plotted).toEqual([0, 2, null]);
});

test("what is on screen is saved as a scenario, and the window says where", async () => {
  const save = "Save as a scenario…";
  const says = () => texts("output.note").at(-1);
  // The person closes the dialog.
  await press(save);
  expect(says()).toBe("");
  rust.save = async () => "/home/a/route-2.toml";
  await press(save);
  expect(says()).toBe("Saved as route-2.toml.");
  rust.save = () => Promise.reject("/a/b.toml: the disk is full");
  await press(save);
  expect(text('.status [role="alert"]')).toBe("/a/b.toml: the disk is full");
});

test("a scenario without a robot has no plots, and nothing goes wrong", async () => {
  await act(async () =>
    rust.again((stage) => {
      stage.robots = [];
    }),
  );
  await press("Plots");
  expect(rust.plotted).toEqual([null]);
});

test("the log has what happened and the last reading of each sensor", async () => {
  await press("Log");
  expect(texts(".log ul li")[0]).toBe("--:--.--- rover/wheels ");
  rust.send(1, 1000, "running", { events: [{ time: 0.5, robot: 2, what: "stop" }] });
  await screen();
  expect(texts(".log ol li")).toEqual(["00:00.500 platform stop"]);
  expect(texts(".log ul li")[1]).toMatch(
    /^00:0\d\.\d00 rover\/lidar beams that hit 11, nearest \d\.\d\d m$/,
  );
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
