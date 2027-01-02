// @vitest-environment happy-dom
import { act } from "react";
import { createRoot, type Root } from "react-dom/client";
import { afterEach, beforeEach, expect, test, vi } from "vitest";
import type { Compared, Frame, Spot } from "./frame";
import { Shell } from "./Shell";
import { type Link, type Playback, Session } from "./session";
import type { Looks, Recording } from "./stage";
import { bytesWith, quiet, storedPast, storedStage } from "./stored";

vi.stubGlobal("IS_REACT_ACT_ENVIRONMENT", true);

/** What Rust was told about what, in order. */
let told: unknown[];

/** One end of Rust: the run's, or that of the recording. */
class End implements Playback {
  send: (message: Looks | ArrayBuffer) => void = () => {};

  async open(message: End["send"]) {
    this.send = message;
  }
  async drawn() {}
  async plot(robot: number | null) {
    told.push({ plot: robot });
  }
  async jump(to: unknown) {
    told.push(to);
  }
  async pace(command: unknown) {
    told.push(command);
  }
  async compare() {
    told.push("run again");
  }
  async compareWith() {
    told.push("ask for a log");
  }
}

/** What a comparison begins with. */
const FOUND: Compared = {
  with: null,
  is: "busy",
  time: 0,
  step: 0,
  why: null,
  leftOut: [],
};

let run: End;
let replay: End;
let playBack: Link["playBack"];
let root: Root;
let waiting: FrameRequestCallback[];

const show = (end: End, looks: Looks) => act(async () => end.send(looks));
/** A frame comes, and is drawn. */
const frame = (end: End, changed: Partial<Frame>) =>
  act(async () => {
    end.send(bytesWith(changed));
    for (const draw of waiting.splice(0)) {
      draw(0);
    }
  });
/** What fits in the view that is shown. The others are there as well. */
const all = <E extends HTMLElement>(selector: string) =>
  [...document.querySelectorAll<E>(selector)].filter((it) => !it.closest("[hidden]"));
const text = (selector: string) => all(selector)[0]?.textContent;
const button = (label: string) => {
  const [found] = all<HTMLButtonElement>(`button[aria-label="${label}"]`);
  if (!found) {
    throw new Error(`there is no button ${label}`);
  }
  return found;
};
const press = (label: string) => act(async () => button(label).click());
const key = (key: string, on: EventTarget = window) =>
  act(async () =>
    on.dispatchEvent(
      new KeyboardEvent("keydown", { key, bubbles: true, cancelable: true }),
    ),
  );
const view = () => text('[aria-label="Views"] [aria-pressed="true"]');
const selected = () => text('.tree [aria-pressed="true"]');
/** Selects the robot or the sensor whose line begins so. */
const select = (name: string) =>
  act(async () =>
    all(".tree button")
      .find(({ textContent }) => textContent?.startsWith(name))
      ?.click(),
  );
/** What is said of the recording, by name. */
const about = () =>
  Object.fromEntries(
    all('[aria-label="This recording"] .row').map((row) => [
      row.firstChild?.textContent,
      row.lastChild?.textContent,
    ]),
  );

/** Opens the window, with this in World and in Replay. */
async function start(inWorld: Looks, inReplay: Looks) {
  const session = new Session({
    ...quiet,
    open: (message) => run.open(message),
    replay,
    plot: (robot) => run.plot(robot),
    async watch(part) {
      told.push({ watch: part });
    },
    playBack: (file) => playBack(file),
  });
  await act(async () => root.render(<Shell session={session} />));
  await session.start();
  await show(run, inWorld);
  await show(replay, inReplay);
  told.length = 0;
}

beforeEach(() => {
  waiting = [];
  vi.stubGlobal("requestAnimationFrame", (draw: FrameRequestCallback) =>
    waiting.push(draw),
  );
  // There is no WebGL here, and three.js says so at length.
  vi.spyOn(console, "error").mockImplementation(() => {});
  [run, replay, told] = [new End(), new End(), []];
  playBack = async (file) => {
    told.push({ playBack: file });
    replay.send({ stage: storedPast() });
  };
  root = createRoot(document.body.appendChild(document.createElement("div")));
});

afterEach(async () => {
  await act(async () => root.unmount());
  document.body.replaceChildren();
  vi.restoreAllMocks();
});

test("the run in World is played back, with what is selected there", async () => {
  await start({ stage: storedStage() }, "nothing");
  await frame(run, { time: 12.3, state: "running" });
  const last = storedStage().robots.at(-1)?.name ?? "";
  await select(`${last} `);
  const before = selected();
  await press("Replay");
  expect(told).toEqual([{ playBack: null }, { watch: "replay" }]);
  expect(view()).toBe("Replay");
  expect(selected()).toBe(before);
  expect(text(".status")).toContain("World waits at 00:12.300");
  expect(text(".top .badge")).toBe("Replay");

  // Something else is selected here, and World stays as it was.
  await select("World");
  await press("World");
  expect(told.at(-1)).toEqual({ watch: "run" });
  expect(selected()).toBe(before);
  // Each time it is the run that is there now.
  await press("Replay");
  expect(told.filter((what) => "playBack" in Object(what))).toHaveLength(2);
  expect(selected()).toBe(before);
});

test("from the files, what was played back last is there again", async () => {
  await start({ stage: storedStage() }, "nothing");
  await press("Scenarios");
  await press("Replay");
  expect(told).toContainEqual({ playBack: null });
  await select("World");
  const before = selected();
  told.length = 0;
  await press("Scenarios");
  await press("Replay");
  expect(told).toEqual([{ watch: null }, { watch: "replay" }]);
  expect(selected()).toBe(before);
});

test("a scenario that is refused can't be played back", async () => {
  await start({ refused: "line 3" }, "nothing");
  expect(button("Replay").disabled).toBe(true);
  // But what was played back before is there still.
  await show(replay, { stage: storedPast() });
  told.length = 0;
  await press("Replay");
  expect(told).toEqual([{ watch: "replay" }]);
});

test("the window begins with the recording that it is opened with", async () => {
  await start("nothing", { stage: storedPast() });
  expect(view()).toBe("Replay");
  expect(button("World").disabled).toBe(true);
  expect(text(".status")).not.toContain("World waits");
});

test("one that can't be read says why", async () => {
  await start("nothing", { refused: "old.tjlog: this is no log" });
  expect(view()).toBe("Replay");
  expect(text("main")).toContain("old.tjlog: this is no log");
  expect(button("Play").disabled).toBe(true);
  expect(button("To the next mark").disabled).toBe(true);
});

test("nothing can be set in a recording", async () => {
  await start("nothing", { stage: storedPast() });
  for (const name of storedStage().sensors.map(({ name }) => name)) {
    await select(`${name} `);
    expect(all('input[type="range"]')).toEqual([]);
  }
  expect(all('[aria-label="Run"]')).toEqual([]);
  expect(text('[aria-label="Layers"]')).toContain("Path to come");
});

const WHOLE: Partial<Recording> = { is: "passed", file: "C:\\logs\\route-1.tjlog" };

test.each<[string, Partial<Recording>, Record<string, string>]>([
  [
    "a whole one",
    WHOLE,
    { File: "route-1.tjlog", Length: "4 s, whole", Verdict: "pass, 2 of 5" },
  ],
  [
    "one that was cut off",
    { is: "cut_off", results: [], length: 1.5 },
    {
      File: "the run in World",
      Length: "1.5 s of 4 s",
      Verdict: "no verdict, for its end is missing",
    },
  ],
])("the panel says what is known of %s", async (_, changed, says) => {
  await start("nothing", { stage: storedPast(changed) });
  const { thunderjaw, builtFor } = storedPast().recording ?? {};
  expect(about()).toEqual({
    Seed: storedStage().seed,
    "Written by": `Thunderjaw ${thunderjaw}`,
    On: builtFor,
    ...says,
  });
  const name = changed.file ? "route-1.tjlog" : storedStage().name;
  expect(text(".name")).toBe(`${name} · seed ${storedStage().seed}`);
});

test("it is played, paused and slowed down by the buttons", async () => {
  await start("nothing", { stage: storedPast() });
  await frame(replay, { step: 500, state: "paused" });
  expect(text(".status")).toContain("Step 500 of 2,000");
  await press("Play");
  await frame(replay, { step: 510, state: "running" });
  await press("Pause");
  const [speed] = all<HTMLSelectElement>('[aria-label="Speed"]');
  await act(async () => {
    if (speed) {
      speed.selectedIndex = 0;
      speed.dispatchEvent(new Event("change", { bubbles: true }));
    }
  });
  expect(told).toEqual(["resume", "pause", { speed: storedStage().speeds[0] }]);
});

test("the marks of the selected robot can be gone to, and the ends", async () => {
  await start("nothing", { stage: storedPast() });
  // The rover has an order at the start and a collision, and the conditions
  // are decided by its collision or at the end.
  const { orders, collisions, steps } = storedPast().recording ?? {};
  const [order, hit] = [orders?.[0]?.step ?? 0, collisions?.[0]?.step ?? 0];
  const to = async (label: string, from: number) => {
    await frame(replay, { step: from, state: "running" });
    told.length = 0;
    await press(label);
    return told;
  };
  expect(await to("To the next mark", 0)).toEqual(["pause", { to: order }]);
  expect(await to("To the next mark", order)).toEqual(["pause", { to: hit }]);
  expect(await to("To the next mark", hit)).toEqual(["pause", { to: steps }]);
  expect(await to("To the mark before", hit + 1)).toEqual(["pause", { to: hit }]);
  expect(await to("To the mark before", order)).toEqual(["pause", { to: 0 }]);
  await frame(replay, { step: 0 });
  expect(button("To the mark before").disabled).toBe(true);
  await frame(replay, { step: steps ?? 0 });
  expect(button("To the next mark").disabled).toBe(true);
  // Another robot has other marks.
  await select(`${storedStage().robots[1]?.name} `);
  expect(await to("To the next mark", 0)).toEqual(["pause", { to: orders?.[2]?.step }]);
});

test("the keys play it and go about in it, and only while it is shown", async () => {
  await start({ stage: storedStage() }, "nothing");
  await key("ArrowRight");
  await key(" ");
  expect(told).toEqual([]);
  await press("Replay");
  await frame(replay, { step: 500, state: "paused" });
  told.length = 0;
  await key(" ");
  await frame(replay, { step: 510, state: "running" });
  const play = button("Pause");
  for (const name of [" ", "ArrowLeft", "ArrowRight", "Home", "End"]) {
    await key(name);
  }
  expect(told).toEqual([
    "resume",
    "pause",
    { by: -1 },
    { by: 1 },
    { to: 0 },
    { to: 2000 },
  ]);
  told.length = 0;
  // A button that was clicked does not keep the focus, unlike one that the
  // keyboard pressed.
  const click = (detail: number) =>
    act(async () => {
      play.focus();
      play.dispatchEvent(new MouseEvent("click", { bubbles: true, detail }));
    });
  await click(0);
  expect(document.activeElement).toBe(play);
  await click(1);
  expect(document.activeElement).toBe(document.body);
  told.length = 0;
  // These do something else with the keys.
  await key(" ", play);
  await key(" ", all('[aria-label="Layers"] input')[0]);
  await key("ArrowLeft", all('[aria-label="Speed"]')[0]);
  expect(told).toEqual([]);
  await press("Scenarios");
  told.length = 0;
  await key(" ");
  expect(told).toEqual([]);
});

test("its plots are asked for, and show the moment in the whole of it", async () => {
  await start("nothing", { stage: storedPast() });
  await press("Plots");
  expect(told).toEqual([{ plot: 0 }]);
  const lines = [{ name: "true", kind: "true" }] as const;
  const plot = { name: "Speed", unit: "m/s", heights: [0, 1], times: [0, 2, 4] };
  const plots = [{ ...plot, lines: [...lines] }];
  await frame(replay, { time: 1 });
  expect(all(".plot")).toEqual([]);
  const spots: Spot[] = [
    [0, 0],
    [2, 1],
    [4, 0.5],
  ];
  await show(replay, { again: storedPast({ plots, lines: [spots] }) });
  const way = () => all(".plot path.true")[0]?.getAttribute("d");
  expect(way()).toBe("M0.00 100.00L50.00 0.00L100.00 50.00");
  expect(all(".plot .time").map(({ style }) => style.left)).toEqual([
    "0%",
    "50%",
    "100%",
  ]);
  expect(all(".plot .now").map((line) => line.getAttribute("d"))).toEqual([
    "M25 0V100",
  ]);
  await frame(replay, { time: 4 });
  expect(all(".plot .now")).toEqual([]);
  expect(way()).toContain("L50.00 0.00");
});

test("a press on the timeline goes there, or to the mark it is close to", async () => {
  await start("nothing", { stage: storedPast() });
  await frame(replay, { time: 1, step: 500 });
  const [cursor] = all(".cursor");
  if (!cursor) {
    throw new Error("there is no timeline");
  }
  expect(cursor.getAttribute("aria-valuetext")).toBe("00:01.000");
  expect(all(".cursor .line")[0]?.style.left).toBe("25%");
  // A pixel is four steps.
  const box = { left: 100, width: 500 } as DOMRect;
  vi.spyOn(cursor, "getBoundingClientRect").mockReturnValue(box);
  cursor.setPointerCapture = () => {};
  const point = (what: string, clientX: number, button = 0) =>
    act(async () =>
      cursor.dispatchEvent(
        new PointerEvent(what, { clientX, button, pointerId: 1, bubbles: true }),
      ),
    );
  await point("pointermove", 300);
  await point("pointerdown", 300, 2);
  expect(told).toEqual([]);
  await point("pointerdown", 300);
  await point("pointerup", 300);
  expect(told).toEqual([{ to: 800 }]);

  // The rover ran into something at 3.216 s, which is at 402 pixels.
  told.length = 0;
  const hit = { to: storedPast().recording?.collisions[0]?.step };
  await point("pointerdown", 497);
  await point("pointermove", 499);
  expect(told).toEqual([hit]);
  // Once it drags, every pixel counts, up to the ends.
  await point("pointermove", 503);
  await point("pointermove", 502);
  await point("pointermove", 900);
  await point("pointermove", -900);
  await point("pointerup", -900);
  await point("pointermove", 300);
  const moments = [1612, 1608, 2000, 0].map((to) => ({ to }));
  expect(told).toEqual([hit, ...moments]);
});

test("while Rust goes to a moment, only the newest of the next ones counts", async () => {
  await start("nothing", { stage: storedPast() });
  let done = () => {};
  replay.jump = (to) => {
    told.push(to);
    return new Promise((resolve) => {
      done = resolve;
    });
  };
  const [cursor] = all(".cursor");
  const box = { left: 0, width: 2000 } as DOMRect;
  vi.spyOn(cursor as Element, "getBoundingClientRect").mockReturnValue(box);
  (cursor as Element).setPointerCapture = () => {};
  const point = (what: string, clientX: number) =>
    act(async () =>
      cursor?.dispatchEvent(new PointerEvent(what, { clientX, bubbles: true })),
    );
  await point("pointerdown", 500);
  await point("pointermove", 600);
  await point("pointermove", 700);
  expect(told).toEqual([{ to: 500 }]);
  await act(async () => done());
  expect(told).toEqual([{ to: 500 }, { to: 700 }]);
  await act(async () => done());
  expect(told).toHaveLength(2);
});

/** What is in a lane of the timeline. */
const lane = (name: string) => all(`.lane[aria-label="${name}"] .track > *`);

test("the timeline has what the selected robot was told and ran into", async () => {
  const stage = storedPast();
  await start("nothing", { stage });
  const { orders = [], collisions = [] } = stage.recording ?? {};
  expect(lane("Orders").map(({ textContent }) => textContent)).toEqual([
    orders[0]?.what,
  ]);
  const [hit] = lane("Collisions");
  expect(hit?.textContent).toBe(collisions[0]?.what);
  expect(Number.parseFloat(hit?.style.left ?? "")).toBeCloseTo(80.4);
  // The platform had two orders, each until the next, and met nothing.
  await select(`${stage.robots[2]?.name} `);
  expect(lane("Orders").map(({ style }) => [style.left, style.right])).toEqual([
    ["12.5%", "25%"],
    ["75%", "0%"],
  ]);
  expect(lane("Collisions")[0]?.textContent).toBe("none");
});

test("several that are too close say how many they were", async () => {
  const mark = { time: 1, step: 500, robot: 0, what: "stop", count: 7 };
  await start("nothing", { stage: storedPast({ orders: [mark] }) });
  expect(lane("Orders")[0]?.textContent).toBe("stop (the last of 7)");
});

test("each condition has its result where it was decided, and leads there", async () => {
  const stage = storedPast();
  await start("nothing", { stage });
  for (const [index, { name }] of stage.checks.entries()) {
    const result = stage.recording?.results[index];
    const [said] = lane(name);
    const badge = button(`What decided ${name}`);
    expect(said?.textContent).toBe(
      `${result?.passed ? "Pass" : "Fail"}${result?.reason}`,
    );
    expect(badge.disabled).toBe(result?.step === null);
    told.length = 0;
    await press(`What decided ${name}`);
    expect(told).toEqual(badge.disabled ? [] : [{ to: result?.step }]);
  }
});

test("without a verdict each condition says why there is none", async () => {
  const stage = storedPast({ is: "stopped", results: [] });
  await start("nothing", { stage });
  const [said] = lane(stage.checks[0]?.name ?? "");
  expect(said?.textContent).toBe("no verdict, for it was stopped before its end");
});

test("it is compared, and the moment where the two part is marked", async () => {
  await start("nothing", { stage: storedPast() });
  const note = () => text('[aria-label="This recording"] output.note');
  const compared = (changed: Partial<Compared>) =>
    frame(replay, {
      step: 0,
      compared: { ...FOUND, ...changed },
    });
  await press("Run again and compare");
  await press("Compare with another log…");
  expect(told).toEqual(["run again", "ask for a log"]);
  await compared({});
  expect(note()).toBe("It is run again without the window.");
  expect(button("Run again and compare").disabled).toBe(true);
  expect(button("Compare with another log…").disabled).toBe(true);
  await compared({ is: "whole", time: 4, with: "/a/b.tjlog" });
  expect(note()).toBe("The same as b.tjlog to its end.");
  await compared({ is: "whole", time: 4, leftOut: ["rover/mine"] });
  expect(note()).toBe(
    "The same to its end, run again without the window. Not compared: rover/mine.",
  );
  expect(all(".cursor .other")).toEqual([]);

  // They part before the first thing that happened after the start.
  const part = { time: 0.006, step: 10, why: "an order to rover" };
  await compared({ is: "different", ...part, with: "/a/b.tjlog" });
  expect(note()).toBe("Another run than b.tjlog from 00:00.006 on: an order to rover.");
  expect(all(".cursor .other")[0]?.style.left).toBe("0.15%");
  told.length = 0;
  await press("Go to where they part");
  await press("To the next mark");
  expect(told).toEqual([{ to: 10 }, "pause", { to: 10 }]);
  // From there, the mark before is another one.
  told.length = 0;
  const there = { ...FOUND, is: "different", ...part } as const;
  await frame(replay, { time: 0.02, step: 10, compared: there });
  await press("To the mark before");
  expect(told).toEqual(["pause", { to: 0 }]);

  // The other log goes on behind the end of this one.
  const behind = { ...there, time: 4.002, step: 2000 };
  await frame(replay, { time: 4, step: 2000, compared: behind });
  expect(all(".cursor .other")[0]?.style.left).toBe("100%");
  expect(button("To the next mark").disabled).toBe(true);
});
