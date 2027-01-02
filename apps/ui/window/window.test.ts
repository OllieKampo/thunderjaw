import { spawnSync } from "node:child_process";
import { mkdirSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { join } from "node:path";
import { setTimeout as sleep } from "node:timers/promises";
import { PNG } from "pngjs";
import { afterAll, beforeAll, expect, test } from "vitest";
import { built, Driver } from "./driver";

/** Where the pictures go, which CI keeps. Git ignores it. */
const pictures = join(import.meta.dirname, "../../../target/window");
const scenarios = join(import.meta.dirname, "../../../scenarios");

let window: Driver;

beforeAll(async () => {
  mkdirSync(pictures, { recursive: true });
  // The gate's scenario, but it does not end while it is looked at.
  const route = readFileSync(join(scenarios, "route.toml"), "utf8");
  const file = join(pictures, "long.toml");
  writeFileSync(file, route.replace(/^duration = .*$/m, "duration = 3600.0"));
  window = await Driver.start(file);
}, 60_000);

afterAll(() => window?.stop());

/** The seconds that the clock shows. */
async function time(): Promise<number> {
  const [minutes = Number.NaN, seconds = Number.NaN] = (await window.text("time"))
    .split(":")
    .map(Number);
  return 60 * minutes + seconds;
}

/** The colours of the palette that the window has on, by name. */
function palette(...names: string[]): Promise<string[]> {
  return window.page(
    `const style = getComputedStyle(document.documentElement);
     return arguments[0].map((name) => style.getPropertyValue("--" + name).trim());`,
    names,
  );
}

/**
 * Takes a picture, keeps it, and gives the share of the view that each of
 * these colours has, and how many rows of pixels the view is high. Colours
 * that are close count as the same, because a screen may have a colour profile
 * of its own.
 */
async function shares(
  name: string,
  colours: string[],
): Promise<{ found: number[]; rows: number }> {
  const bytes = await window.picture();
  writeFileSync(join(pictures, `${process.platform}-${name}.png`), bytes);
  const picture = PNG.sync.read(bytes);
  const [x, y, width, height] = await window.page<[number, number, number, number]>(
    `const { x, y, width, height } = document.querySelector("main").getBoundingClientRect();
     return [x, y, width, height].map((length) =>
       Math.floor((length * arguments[0]) / innerWidth));`,
    picture.width,
  );
  const wanted = colours.map((colour) =>
    [1, 3, 5].map((at) => Number.parseInt(colour.slice(at, at + 2), 16)),
  );
  const counts = colours.map(() => 0);
  for (let row = y; row < y + height; row++) {
    for (let column = x; column < x + width; column++) {
      const at = 4 * (row * picture.width + column);
      const near = wanted.findIndex((channels) =>
        channels.every(
          (value, index) => Math.abs(value - (picture.data[at + index] ?? 0)) <= 12,
        ),
      );
      if (near >= 0) {
        counts[near] = (counts[near] ?? 0) + 1;
      }
    }
  }
  return { found: counts.map((count) => count / (width * height)), rows: height };
}

/**
 * Holds the picture to what the scene has: the floor, its lines, the walls and
 * their edges, and the robot with its path and the hits of its lidar.
 */
async function expectTheScene(name: string): Promise<void> {
  const colours = await palette("background", "line", "panel", "muted", "cyan");
  const { found, rows } = await shares(name, colours);
  const [floor, line, wall, edge, live] = found;
  const all = `${name}: ${found}`;
  expect(floor, all).toBeGreaterThan(0.5);
  // Thin lines, which fill about 20 rows at most if laid side by side. Much
  // more of their colour would be wide bands. It is counted in rows, because a
  // line is as thin in a small window, and so takes a larger share of it.
  for (const thin of [line, edge, live]) {
    expect(thin, all).toBeGreaterThan(0.0001);
    expect(Number(thin) * rows, all).toBeLessThan(40);
  }
  expect(wall, all).toBeGreaterThan(0.01);
}

test("it draws the frames that Rust sends", async () => {
  await window.until("time passes", async () => (await time()) > 0.1);
  expect(await window.text(".status")).toContain("Running");
  await expectTheScene("first");
  expect(await window.text(".problem")).toBe("");
});

test("time passes as it does on the wall", async () => {
  const [before, began] = [await time(), performance.now()];
  await sleep(2_000);
  const [after, ended] = [await time(), performance.now()];
  const real = (ended - began) / 1000;
  // A busy computer may fall behind, but never run ahead.
  expect(after - before).toBeGreaterThan(0.5 * real);
  expect(after - before).toBeLessThan(real + 0.2);
});

test("it can be paused, taken one step ahead and resumed", async () => {
  await window.press("Pause");
  await window.until("it is paused", async () =>
    (await window.text(".status")).includes("Paused"),
  );
  const held = await time();
  await sleep(300);
  expect(await time()).toBe(held);

  await window.press("One step");
  await window.until("it took the step", async () => (await time()) !== held);
  await sleep(300);
  expect(await time()).toBeCloseTo(held + 0.002, 6);

  await window.press("Resume");
  await window.until("time passes again", async () => (await time()) > held + 0.1);
});

test("it has another theme", async () => {
  const [first] = await palette("background");
  const dark =
    (await window.page("return document.documentElement.dataset.theme")) === "dark";
  await window.press(`Switch to the ${dark ? "light" : "dark"} theme`);
  expect(await palette("background")).not.toEqual([first]);
  // One more frame, so that the picture is of the new theme.
  await sleep(300);
  await expectTheScene("other-theme");
});

test("it can be looked at in 3D", async () => {
  await window.press("3D");
  await sleep(300);
  await expectTheScene("space");
});

/** Starts the runner with these words, and waits for its answer. */
function runner(...words: string[]) {
  const program = built("thunderjaw-run", "debug");
  const { status, stdout, stderr } = spawnSync(program, words, { encoding: "utf8" });
  return { status, said: stdout + stderr };
}

// The gate of release 0.2.0. What every speed and every moment of a new start
// leave in the log is checked without a window, in `apps/shell`.
test("the gate: the window's log of the route is the runner's", async () => {
  const route = join(scenarios, "route.toml");
  const [ours, theirs] = [join(pictures, "gate"), join(pictures, "runner.tjlog")];
  rmSync(ours, { recursive: true, force: true });
  const other = await Driver.start(route, { THUNDERJAW_DATA: ours });
  try {
    await other.until("it drives", async () =>
      (await other.text(".side.right")).includes("0.50 m/s"),
    );
    await other.press("Start again");
    await other.pick("Speed", "10×");
    await other.press("Record this run, from its start");
    await other.until("the run is over", async () =>
      /Passed|Failed|Stopped/.test(await other.text(".status")),
    );
    expect(await other.text(".status")).toMatch(
      /^PassedStep 8,000 .*Recorded in route-1\.tjlog/,
    );
    writeFileSync(join(pictures, `${process.platform}-end.png`), await other.picture());
  } finally {
    await other.stop();
  }
  expect(runner(route, "--log", theirs)).toMatchObject({ status: 0 });
  const compared = runner("--compare", join(ours, "recordings/route-1.tjlog"), theirs);
  expect(compared).toMatchObject({ status: 0 });
});

test("a person takes the robot over, drives it by the arrow keys, and sets it", async () => {
  const folder = join(pictures, "by-hand");
  rmSync(folder, { recursive: true, force: true });
  const file = join(pictures, "long.toml");
  mkdirSync(folder);
  const other = await Driver.start(file, {
    THUNDERJAW_DATA: folder,
    THUNDERJAW_ANSWERS: folder,
  });
  const goes = (speed: string) =>
    other.until(`it goes at ${speed}`, async () =>
      (await other.text(".side.right")).includes(`Speed${speed} m/s`),
    );
  try {
    await goes("0.50");
    await other.press("Record this run, from its start");
    await other.press("You, by the arrow keys");
    await goes("0.00");
    await other.hold("ArrowUp");
    await goes("0.50");
    await other.hold("Shift");
    await goes("1.00");
    await other.letGo("Shift");
    await other.letGo("ArrowUp");
    await goes("0.00");
    // Back the way it came, where no wall is near.
    await other.hold("ArrowDown");
    await goes("0.50");
    await other.letGo("ArrowDown");
    await goes("0.00");

    // A list takes the arrows for itself.
    const focus = "document.querySelector(arguments[0]).focus()";
    await other.page(focus, 'select[aria-label="Speed"]');
    await other.hold("ArrowUp");
    await sleep(300);
    await other.letGo("ArrowUp");
    await goes("0.00");
    await other.page("document.activeElement.blur()");

    // Whoever goes to another window leaves no robot on its way.
    await other.hold("ArrowLeft");
    await other.hold("ArrowUp");
    await goes("0.50");
    await other.page('window.dispatchEvent(new Event("blur"))');
    await goes("0.00");

    // At its fastest it is now half as fast, and the run goes on.
    await other.put("Max speed", "0.5");
    await other.hold("Shift");
    await other.hold("ArrowUp");
    await goes("0.50");
    await other.letGo("ArrowUp");
    await other.letGo("Shift");
    await other.press("Next seed");
    await other.until("it has the next seed", async () =>
      (await other.text(".top")).includes("seed 21"),
    );
    await other.until("its log has a second", async () =>
      /0[3-9]\.\d{3}/.test(await other.text(".top")),
    );
    await other.press("Run headless and compare");
    const found = await other.until("it was run again", async () => {
      const says = await other.text("output.note");
      return says !== "It is run again without the window." && says;
    });
    expect(found).toContain("The same up to 00:0");
    await other.press("Plots");
    await other.until("it plots how the robot went", async () => {
      const way = "return document.querySelector('.plot path.true')?.getAttribute('d')";
      return String(await other.page(way)).length > 1_000;
    });
    expect(await other.text(".plots")).toContain("Turn, rad/s");
    const picture = await other.picture();
    writeFileSync(join(pictures, `${process.platform}-by-hand.png`), picture);
    await other.press("Save as a scenario…");
    await other.until("it is saved", async () =>
      (await other.text('[aria-label="Run"]')).includes("Saved as long-2.toml."),
    );
    await other.press("Settings as in the file");
    await other.until("it has the seed of the file", async () =>
      (await other.text(".top")).includes("seed 20"),
    );
    await other.close();
  } finally {
    await other.stop();
  }
  // That it gives the same run by itself is checked in `apps/shell`.
  const saved = readFileSync(join(folder, "long-2.toml"), "utf8");
  expect(saved).toContain("# `long` as it was set and driven by hand in the app.");
  expect(saved).toContain("seed = 21");
  // The first has the run up to where the person took over, and each of the
  // next up to where something was set.
  for (const number of [1, 2, 3, 4, 5]) {
    const again = runner("--again", join(folder, `recordings/long-${number}.tjlog`));
    expect(again, `${number}`).toMatchObject({ status: 0 });
  }
});

test("a recording is whole when the window is closed in the middle of it", async () => {
  const folder = join(pictures, "closed");
  rmSync(folder, { recursive: true, force: true });
  const file = join(pictures, "long.toml");
  const other = await Driver.start(file, { THUNDERJAW_DATA: folder });
  try {
    await other.press("Record this run, from its start");
    await other.until("it records", async () =>
      (await other.text(".status")).includes("Recording to long-1.tjlog"),
    );
    await other.close();
  } finally {
    await other.stop();
  }
  // It answers 1 for a log that was cut off.
  const again = runner("--again", join(folder, "recordings/long-1.tjlog"));
  expect(again).toMatchObject({ status: 0 });
});

test("a scenario is opened from the lists, and the run waits behind them", async () => {
  const folder = join(pictures, "scenarios");
  const [data, mine] = [join(folder, "data"), join(folder, "mine")];
  rmSync(folder, { recursive: true, force: true });
  mkdirSync(mine, { recursive: true });
  const wrong = "format = 1\nseed = 2\nduraton = 3.0\n";
  writeFileSync(join(mine, "wrong.toml"), wrong);
  writeFileSync(join(mine, "good.toml"), readFileSync(join(scenarios, "parking.toml")));
  // What the person picks with "Open a file…".
  writeFileSync(join(mine, "opened.toml"), wrong);
  const other = await Driver.start(undefined, {
    THUNDERJAW_DATA: data,
    THUNDERJAW_ANSWERS: mine,
  });
  const says = (what: string, where: string) =>
    other.until(`${where} says ${what}`, async () =>
      (await other.text(where)).includes(what),
    );
  const clock = () => other.text("time");
  try {
    // Without a file there is nothing to play, and the first example to see.
    await says("No scenario open", ".top");
    await says("rover · Differential drive", '[aria-label="preview"]');
    await other.press("everything.toml");
    await says("car · Ackermann steering", '[aria-label="preview"]');
    await other.press("Run headless");
    await says("Headless runpassed", '[aria-label="preview"]');

    await other.press("route.toml");
    await says("gets there", '[aria-label="preview"]');
    await other.press("Open");
    await says("Running", ".status");
    await other.press("You, by the arrow keys");
    await other.press("Record this run, from its start");
    await says("Recording to route-1.tjlog", ".status");
    await other.hold("ArrowUp");
    await says("Speed0.50 m/s", '[aria-label="values"]');

    await other.press("Scenarios");
    await says("Waits", ".top");
    await says("the run goes on", '[aria-label="route-1.tjlog"]');
    // A picture or two may be on their way still.
    const held = await other.until("time stands still", async () => {
      const before = await clock();
      await sleep(300);
      return (await clock()) === before && before;
    });

    await other.press("Choose a folder…");
    await says("line 3", '[aria-label="wrong.toml"]');
    await says("1 · Ackermann steering", '[aria-label="good.toml"]');
    await other.pressTwice("wrong.toml");
    await says("wrong.toml: line 3", '.status [role="alert"]');
    expect(await other.text(".name")).toBe("route · seed 20");
    await other.press("Open a file…");
    await says("unknown field `duraton`", '[aria-label="preview"] [role="alert"]');
    writeFileSync(
      join(pictures, `${process.platform}-scenarios.png`),
      await other.picture(),
    );
    // The mistake left the run as it was, and the key no longer drives it.
    expect(await other.text(".name")).toBe("route · seed 20");
    expect(await clock()).toBe(held);
    await other.press("World");
    await says("Running", ".status");
    await says("Speed0.00 m/s", '[aria-label="values"]');
    await other.letGo("ArrowUp");

    writeFileSync(
      join(mine, "opened.toml"),
      readFileSync(join(scenarios, "parking.toml")),
    );
    await other.press("Scenarios");
    await other.press("Open a file…");
    await says("opened · seed 20", ".top");
    await says("Running", ".status");
    await other.press("Scenarios");
    // Its recording ended as another file was opened.
    await says("stopped before its end", '[aria-label="route-1.tjlog"]');
    await says("opened.toml", '[aria-label="library"]');
  } finally {
    await other.stop();
  }
  const again = runner("--again", join(data, "recordings/route-1.tjlog"));
  expect(again).toMatchObject({ status: 0 });
}, 60_000);

test("a run and a recording are played back, from any moment", async () => {
  const mine = join(pictures, "past");
  const data = join(pictures, "past-data");
  for (const folder of [mine, data]) {
    rmSync(folder, { recursive: true, force: true });
    mkdirSync(folder);
  }
  const environment = { THUNDERJAW_DATA: data, THUNDERJAW_ANSWERS: mine };
  const recording = join(data, "recordings/route-1.tjlog");
  const route = join(scenarios, "route.toml");
  const log = join(mine, "other.tjlog");
  expect(runner(route, "--seed", "7", "--log", log)).toMatchObject({ status: 0 });
  let other = await Driver.start(route, environment);
  const says = (what: string, where: string) =>
    other.until(`${where} says ${what}`, async () =>
      (await other.text(where)).includes(what),
    );
  const clock = () => other.text("time");
  const press = async (key: Parameters<Driver["hold"]>[0]) => {
    await other.hold(key);
    await other.letGo(key);
  };
  try {
    await other.press("Record this run, from its start");
    await says("rover · x", ".pose");
    await other.press("3D");
    await other.press("Follow");
    await other.until("the robot drives", async () => (await clock()) > "00:01");
    await other.press("Replay");
    await says("World waits at", ".status");
    // It stands at the very moment where the run is.
    await other.until("both are at one moment", async () =>
      (await other.text(".status")).includes(`World waits at ${await clock()}`),
    );
    const held = await clock();
    expect(held > "00:01").toBe(true);
    await says("Stands", ".status");
    const pressed = () => other.text('[aria-label="Camera"] [aria-pressed="true"]');
    expect(await pressed()).toBe("Follow");
    await says("the run in World", '[aria-label="This recording"]');
    await says("the run goes on", '[aria-label="This recording"]');

    await press("ArrowLeft");
    await other.until("it goes back", async () => (await clock()) < held);
    await press("Home");
    await says("00:00.000", "time");
    await press("ArrowRight");
    await says("00:00.020", "time");
    await press("Space");
    await says("Plays", ".status");
    await other.until("time passes", async () => (await clock()) > "00:00.3");
    await other.press("Pause");
    await says("Stands", ".status");
    await says("0.5 m/s", '[aria-label="Orders"]');
    await other.pressAt('[aria-label="Moment"]', 0.5);
    await other.until("it is in the middle", async () => {
      const half = Number(held.slice(3)) / 2;
      return Math.abs(Number((await clock()).slice(3)) - half) < 0.1;
    });
    await other.press("Plots");
    // The moment in all three, and how it went in two.
    await other.until("the plots show the whole and the moment", async () => {
      const lines =
        "return document.querySelectorAll('.plot .now, .plot path.true').length";
      return Number(await other.page(lines)) === 5;
    });

    // World is where it was, and goes on.
    await other.press("World");
    await says("Running", ".status");
    await other.until("the run goes on", async () => (await clock()) > held);

    await other.press("Scenarios");
    await other.pressTwice("route-1.tjlog");
    await says("route-1.tjlog · seed 20", ".top");
    expect(await pressed()).toBe("Top");
    // It plays from its start to its end, and stands still there.
    await other.until("it is at its end", async () => (await clock()) > "00:00.9");
    await says("Stands", ".status");
    const note = '[aria-label="This recording"] output.note';
    await other.press("Run again and compare");
    await says("The same up to 00:0", note);
    await other.press("Compare with another log…");
    await says("Another run than other.tjlog from 00:00.0", note);
    await press("End");
    await other.press("Go to where they part");
    await other.until("it is there", async () => (await clock()) < "00:00.1");
    writeFileSync(
      join(pictures, `${process.platform}-replay.png`),
      await other.picture(),
    );
    await other.press("To the mark before");
    await other.until(
      "it is at the start",
      async () => (await clock()) === "00:00.000",
    );

    // One that can't be read says why, and leaves this one alone.
    writeFileSync(join(mine, "opened.tjlog"), "this is no log");
    await other.press("Scenarios");
    await other.press("Open a file…");
    await says("opened.tjlog", '[aria-label="preview"] [role="alert"]');
    writeFileSync(join(mine, "opened.tjlog"), readFileSync(recording));
    await other.press("Replay");
    await says("route-1.tjlog · seed 20", ".top");
    await other.press("Scenarios");
    await other.press("Open a file…");
    await says("opened.tjlog · seed 20", ".top");
  } finally {
    await other.stop();
  }
  other = await Driver.start(recording, environment);
  try {
    await says("route-1.tjlog · seed 20", ".top");
    await says("Replay", ".badge");
  } finally {
    await other.stop();
  }
}, 90_000);

test("a mistake in the file is shown with its line", async () => {
  const file = join(pictures, "mistake.toml");
  writeFileSync(file, "format = 1\nseed = 2\nduraton = 3.0\n");
  const other = await Driver.start(file);
  try {
    await other.until("it says what is wrong", async () =>
      (await other.text("main")).includes("can't be played"),
    );
    const said = await other.text("main");
    expect(said).toContain("mistake.toml");
    expect(said).toContain("line 3");
    expect(said).toContain("duraton");
  } finally {
    await other.stop();
  }
});
