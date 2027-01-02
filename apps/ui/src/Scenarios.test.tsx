// @vitest-environment happy-dom
import { act } from "react";
import { createRoot, type Root } from "react-dom/client";
import { afterEach, beforeEach, expect, test, vi } from "vitest";
import type { Frame } from "./frame";
import type { File, Lists } from "./library";
import { Shell } from "./Shell";
import { type Link, Session, type Source } from "./session";
import type { Looks } from "./stage";
import { bytesWith, quiet, storedStage } from "./stored";

vi.stubGlobal("IS_REACT_ACT_ENVIRONMENT", true);

/** One end of Rust, which the run has, and the preview as well. */
class End implements Source {
  send: (message: Looks | ArrayBuffer) => void = () => {};

  async open(message: End["send"]) {
    this.send = message;
  }
  async drawn() {}
}

const LISTS: Lists = {
  examples: [
    {
      name: "route.toml",
      robots: ["Differential drive"],
      length: 16,
      shows: "A robot drives down a corridor",
      refused: null,
    },
  ],
  folder: {
    path: "/home/a/mine",
    problem: null,
    files: [
      { name: "wrong.toml", robots: [], length: 0, shows: null, refused: "line 3: no" },
    ],
  },
  recordings: [
    { name: "route-2.tjlog", at: 1, length: 4, is: "failed", why: "gets there: 2 m" },
    { name: "route-1.tjlog", at: 0, length: 2, is: "stopped", why: null },
  ],
  recent: [
    { path: "/home/a/old.toml", name: "old.toml", isRecording: false, at: 0 },
    { path: "/home/a/old.tjlog", name: "old.tjlog", isRecording: true, at: 0 },
  ],
  problem: null,
};
const ROUTE: File = { list: "examples", name: "route.toml" };

let run: End;
let preview: End;
/** What Rust was asked for, in order. */
let asked: unknown[];
let lists: Lists;
/** What Rust does when a file is played, and when the person picks one. */
let play: () => Promise<void>;
let pick: Link["pick"];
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
const show = (end: End, looks: Looks) => act(async () => end.send(looks));
const frame = async (end: End, changed: Partial<Frame>) => {
  end.send(bytesWith(changed));
  await screen();
};
const text = (selector: string) => document.querySelector(selector)?.textContent;
const texts = (selector: string) =>
  [...document.querySelectorAll(selector)].map(({ textContent }) => textContent);
const button = (label: string) => {
  const found = document.querySelector<HTMLButtonElement>(
    `button[aria-label="${label}"]`,
  );
  if (!found) {
    throw new Error(`there is no button ${label}`);
  }
  return found;
};
const press = (label: string) => act(async () => button(label).click());
const pressTwice = (label: string) =>
  act(async () =>
    button(label).dispatchEvent(new MouseEvent("dblclick", { bubbles: true })),
  );
const isWorldShown = () =>
  !document.querySelector<HTMLElement>(".middle:not(.scenarios)")?.hidden;
/** What the preview says of the file, by name. */
const about = () =>
  Object.fromEntries(
    [...document.querySelectorAll('[aria-label="preview"] .row')].map((row) => [
      row.firstChild?.textContent,
      row.lastChild?.textContent,
    ]),
  );

beforeEach(async () => {
  waiting = [];
  vi.stubGlobal("requestAnimationFrame", (draw: FrameRequestCallback) =>
    waiting.push(draw),
  );
  // There is no WebGL here, and three.js says so at length.
  vi.spyOn(console, "error").mockImplementation(() => {});
  [run, preview, asked, lists] = [new End(), new End(), [], LISTS];
  play = async () => run.send({ stage: storedStage() });
  pick = async () => null;
  const note = async (what: unknown) => {
    asked.push(what);
  };
  session = new Session({
    ...quiet,
    open: (message) => run.open(message),
    preview,
    lists: async () => lists,
    tell: note,
    wait: (waits) => note({ waits }),
    look: (file) => note({ look: file }),
    async play(file) {
      await note({ play: file });
      await play();
    },
    playToEnd: () => note("to its end"),
    pick: () => pick(),
    choose: async () => true,
  });
  root = createRoot(document.body.appendChild(document.createElement("div")));
  await act(async () => root.render(<Shell session={session} />));
  await session.start();
  await show(run, "nothing");
});

afterEach(async () => {
  await act(async () => root.unmount());
  document.body.replaceChildren();
  vi.restoreAllMocks();
});

test("without a scenario the files are shown, and the first is looked at", async () => {
  expect(isWorldShown()).toBe(false);
  expect(button("World").disabled).toBe(true);
  expect(text(".name")).toBe("No scenario open");
  expect(text(".top .badge")).toBe("Idle");
  expect(button("Start again").disabled).toBe(true);
  expect(asked).toContainEqual({ look: ROUTE });
  expect(button("route.toml").getAttribute("aria-pressed")).toBe("true");
  expect(text(".status")).toContain("1 example · 1 in your folder · 2 recordings");
});

test("one press looks into a file, and two play it", async () => {
  asked.length = 0;
  await press("route-1.tjlog");
  const looked = { list: "recordings", name: "route-1.tjlog" };
  expect(asked).toEqual([{ look: looked }]);
  expect(isWorldShown()).toBe(false);
  await pressTwice("route-1.tjlog");
  expect(asked.slice(1)).toEqual([{ play: looked }, { waits: false }]);
  expect(isWorldShown()).toBe(true);
});

test("the run waits while the files are shown, and then goes on", async () => {
  await show(run, { stage: storedStage() });
  await frame(run, { state: "running" });
  asked.length = 0;
  await press("Scenarios");
  expect(asked[0]).toEqual({ waits: true });
  expect(text(".top .badge")).toBe("Waits");
  expect(button("Pause").disabled).toBe(true);
  asked.length = 0;
  await press("World");
  expect(asked).toEqual([{ waits: false }]);
  expect(text(".top .badge")).toBe("Running");
  expect(button("Pause").disabled).toBe(false);
});

test("a key that is held is let go, and no key drives behind the files", async () => {
  const stage = storedStage();
  for (const robot of stage.robots) {
    robot.driver = "person";
  }
  await show(run, { stage });
  asked.length = 0;
  const hold = () =>
    act(async () =>
      window.dispatchEvent(
        new KeyboardEvent("keydown", { key: "ArrowUp", cancelable: true }),
      ),
    );
  await hold();
  await press("Scenarios");
  await hold();
  expect(asked.slice(1, 3)).toEqual([
    { robot: { robot: 0, action: "stop" } },
    { waits: true },
  ]);
  expect(asked.slice(3).filter((what) => "robot" in Object(what))).toEqual([]);
});

test("another scenario has its first robot selected again", async () => {
  await show(run, { stage: storedStage() });
  const selected = () => text('.tree [aria-pressed="true"]');
  const first = selected();
  const last = storedStage().robots.at(-1)?.name;
  await act(async () =>
    [...document.querySelectorAll<HTMLButtonElement>(".tree button")]
      .find(({ textContent }) => textContent?.startsWith(`${last} `))
      ?.click(),
  );
  expect(selected()).not.toBe(first);
  // Only something was set, so nothing else is selected.
  await show(run, { again: storedStage() });
  expect(selected()).not.toBe(first);
  await show(run, { stage: storedStage() });
  expect(selected()).toBe(first);
});

test("the preview says what is in a file and what is asked of its run", async () => {
  await show(preview, { stage: storedStage() });
  const { robots, seed, checks } = storedStage();
  expect(about()).toMatchObject({ Seed: seed, "Headless run": "none yet" });
  expect(texts('[aria-label="preview"] .row')).toContain(
    `Robot${robots[0]?.name} · ${robots[0]?.kind}`,
  );
  expect(texts(".conditions li")).toHaveLength(checks.length);
  expect(text(".conditions .badge")).toBe("1");

  await press("Run headless");
  expect(asked.at(-1)).toBe("to its end");
  await frame(preview, { state: "behind" });
  expect(button("Run headless").disabled).toBe(true);
  await frame(preview, { state: "failed", problem: null });
  expect(about()).toMatchObject({ "Headless run": "failed" });
  expect(text(".conditions .badge")).not.toBe("1");
  // The run that waits in the other view has nothing to do with it.
  expect(text(".name")).toBe("No scenario open");
});

test("a mistake is said where it is, and there is nothing to open", async () => {
  expect(text('[aria-label="wrong.toml"]')).toContain("Refused line 3: no");
  await press("wrong.toml");
  await show(preview, { refused: "wrong.toml: line 3: no\n3 | duraton" });
  expect(text(".mistake")).toBe("wrong.toml: line 3: no\n3 | duraton");
  expect(document.querySelector('[aria-label="Open"]')).toBeNull();
});

test("a file that can't be played leaves everything as it is", async () => {
  play = () => Promise.reject("route.toml is gone");
  await show(preview, { stage: storedStage() });
  await press("Open");
  expect(isWorldShown()).toBe(false);
  expect(text('.status [role="alert"]')).toBe("route.toml is gone");
});

test("a recording has its verdict, and its scenario can be played", async () => {
  expect(text('[aria-label="route-2.tjlog"]')).toContain("Fail gets there: 2 m");
  expect(text('[aria-label="route-1.tjlog"]')).toContain("Stopped no verdict");
  await press("route-1.tjlog");
  await show(preview, { stage: storedStage() });
  await press("Open its scenario");
  expect(asked).toContainEqual({ play: { list: "recordings", name: "route-1.tjlog" } });
});

test("a recent file is a recording if Rust says so", async () => {
  await show(preview, { stage: storedStage() });
  await press("Recent: old.toml");
  expect(button("Open")).toBeDefined();
  await press("Recent: old.tjlog");
  expect(button("Open its scenario")).toBeDefined();
});

test("the library shows one list or all", async () => {
  const shelves = () =>
    [...document.querySelectorAll(".shelf")].map((shelf) =>
      shelf.getAttribute("aria-label"),
    );
  const choose = (name: string) =>
    act(async () =>
      [...document.querySelectorAll<HTMLButtonElement>('[aria-label="library"] button')]
        .find(({ textContent }) => textContent?.startsWith(name))
        ?.click(),
    );
  expect(shelves()).toHaveLength(3);
  await choose("Recordings");
  expect(shelves()).toEqual(["Recordings"]);
  expect(texts(".shelf li strong")).toEqual(["route-2.tjlog", "route-1.tjlog"]);
  await choose("All");
  expect(shelves()).toHaveLength(3);
});

test("what was opened last can be opened again, by its path", async () => {
  await pressTwice("Recent: old.toml");
  expect(asked).toContainEqual({ play: { list: "recent", name: "/home/a/old.toml" } });
});

test("files are listed anew when the person comes back to the window", async () => {
  lists = { ...LISTS, examples: [], folder: null, recordings: [], recent: [] };
  await act(async () => window.dispatchEvent(new Event("focus")));
  expect(text(".status")).toContain("0 examples · 0 recordings");
  expect(texts(".shelf .note")).toEqual([
    "The scenarios of one folder of yours are listed here.",
    "A run that you record is listed here, with its verdict.",
  ]);
  expect(button("Choose a folder…")).toBeDefined();
});

test("a dialog is asked for once, and holds up no order", async () => {
  let answer: (isPlayed: boolean | null) => void = () => {};
  let dialogs = 0;
  pick = () => {
    dialogs += 1;
    return new Promise((resolve) => {
      answer = resolve;
    });
  };
  await press("Open a file…");
  await press("Open a file…");
  expect(dialogs).toBe(1);
  expect(await session.tell({ clock: "pause" })).toBe(true);
  // The person closes it without a file.
  await act(async () => answer(null));
  expect(isWorldShown()).toBe(false);
  expect(button("route.toml").getAttribute("aria-pressed")).toBe("true");
  // Then they pick one with a mistake in it, and then a good one.
  await press("Open a file…");
  await act(async () => answer(false));
  expect(isWorldShown()).toBe(false);
  expect(button("route.toml").getAttribute("aria-pressed")).toBe("false");
  await press("Open a file…");
  await act(async () => {
    run.send({ stage: storedStage() });
    answer(true);
  });
  expect(isWorldShown()).toBe(true);
});
