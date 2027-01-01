import { mkdirSync, writeFileSync } from "node:fs";
import { join } from "node:path";
import { setTimeout as sleep } from "node:timers/promises";
import { PNG } from "pngjs";
import { afterAll, beforeAll, expect, test } from "vitest";
import { Driver } from "./driver";

/** Where the pictures go, which CI keeps. Git ignores it. */
const pictures = join(import.meta.dirname, "../../../target/window");

let window: Driver;

beforeAll(async () => {
  mkdirSync(pictures, { recursive: true });
  window = await Driver.start();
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
 * these colours has. Colours that are close count as the same, because a
 * screen may have a colour profile of its own.
 */
async function shares(name: string, colours: string[]): Promise<number[]> {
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
  return counts.map((count) => count / (width * height));
}

/** Holds the picture to what the scene has: a floor, its lines and a marker. */
async function expectTheScene(name: string): Promise<void> {
  const colours = await palette("background", "line", "cyan");
  const [background, line, marker] = await shares(name, colours);
  expect(background).toBeGreaterThan(0.8);
  // Thin lines all over. Much more of their colour would be a wide band.
  expect(line).toBeGreaterThan(0.005);
  expect(line).toBeLessThan(0.1);
  // An arrowhead about 45 pixels long, and flatter the further off it is.
  expect(marker).toBeGreaterThan(0.00005);
  expect(marker).toBeLessThan(0.002);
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
