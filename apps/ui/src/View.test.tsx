// @vitest-environment happy-dom
import { act, createRef } from "react";
import { createRoot, type Root } from "react-dom/client";
import { type Camera, type Scene, Vector3 } from "three";
import { afterEach, beforeEach, expect, test, vi } from "vitest";
import { LAYERS, type Layers } from "./scene";
import { type Link, Session } from "./session";
import { quiet, storedBytes, storedPast, storedStage } from "./stored";
import { type Stand, View } from "./View";

/** What was drawn: for each time, how many things there were and the camera. */
const drawn = vi.hoisted(() => [] as { things: number; camera: string }[]);
/** Gives back the room that a drawing has on the graphics card. */
const giveBack = vi.hoisted(() => vi.fn());

// There is no graphics here, so what draws only takes notes.
vi.mock("three", async (original) => ({
  ...(await original<typeof import("three")>()),
  WebGLRenderer: class {
    domElement = document.createElement("canvas");
    setPixelRatio() {}
    setSize() {}
    dispose() {}
    forceContextLoss = giveBack;
    render(scene: Scene, camera: Camera) {
      let things = 0;
      scene.traverseVisible(() => {
        things++;
      });
      drawn.push({ things, camera: camera.type });
    }
  },
}));

vi.stubGlobal("IS_REACT_ACT_ENVIRONMENT", true);

let root: Root;
let session: Session;
let waiting: FrameRequestCallback[];
let send: Parameters<Link["open"]>[0];
/** What moves the camera by itself. */
let zoom: () => void;

/** The screen is drawn anew, and with it all that waits for that. */
const screen = () =>
  act(async () => {
    for (const draw of waiting.splice(0)) {
      draw(0);
    }
  });

const show = (layers: Layers) =>
  act(async () =>
    root.render(<View session={session} theme="light" layers={layers} selected={0} />),
  );
const pressed = () =>
  [...document.querySelectorAll('[aria-pressed="true"]')].map(
    ({ textContent }) => textContent,
  );
const text = () => document.querySelector("main")?.textContent;
const press = (label: string) =>
  act(async () =>
    document.querySelector<HTMLButtonElement>(`[aria-label="${label}"]`)?.click(),
  );

beforeEach(async () => {
  waiting = [];
  vi.stubGlobal("requestAnimationFrame", (draw: FrameRequestCallback) =>
    waiting.push(draw),
  );
  session = new Session({
    ...quiet,
    async open(message) {
      send = message;
    },
  });
  await session.start();
  root = createRoot(document.body.appendChild(document.createElement("div")));
  await show(LAYERS);
  const canvas = document.querySelector("canvas");
  zoom = () => canvas?.dispatchEvent(new WheelEvent("wheel", { deltaY: 100 }));
  await act(async () => send({ stage: storedStage() }));
  await screen();
  drawn.length = 0;
});

afterEach(async () => {
  await act(async () => root.unmount());
  document.body.replaceChildren();
});

test("it draws when a frame came or the camera moved, and not otherwise", async () => {
  await screen();
  expect(drawn).toHaveLength(0);
  send(storedBytes().buffer);
  await screen();
  expect(drawn).toHaveLength(1);
  await act(async () => {
    zoom();
    zoom();
  });
  await screen();
  await screen();
  const count = drawn.length;
  await screen();
  expect(drawn).toHaveLength(count);
});

test("it draws once if the camera moved and a frame came, in either order", async () => {
  await press("Free");
  await screen();
  drawn.length = 0;
  send(storedBytes().buffer);
  zoom();
  await screen();
  expect(drawn).toHaveLength(1);
  zoom();
  send(storedBytes().buffer);
  await screen();
  expect(drawn).toHaveLength(2);
});

test("the robots are there from the first frame on", async () => {
  await press("3D");
  await screen();
  const without = drawn.at(-1)?.things ?? 0;
  send(storedBytes().buffer);
  await screen();
  expect(drawn.at(-1)?.things).toBeGreaterThan(without);
  expect(document.querySelector("output")?.textContent).toMatch(
    /^rover · x \d+\.\d\d m/,
  );
});

test("the route can come later, and the robots stay where they are", async () => {
  const whole = storedStage();
  const robots = whole.robots.map((robot) => ({ ...robot, route: [], marks: [] }));
  await act(async () => send({ stage: { ...whole, robots } }));
  send(storedBytes().buffer);
  await screen();
  const without = drawn.at(-1)?.things ?? 0;
  const pose = () => document.querySelector("output")?.textContent;
  const before = pose();
  await act(async () => send({ again: whole }));
  await screen();
  expect(drawn.at(-1)?.things).toBeGreaterThan(without);
  expect(pose()).toBe(before);
});

test("a layer that is off is neither drawn nor explained", async () => {
  send(storedBytes().buffer);
  await screen();
  const all = drawn.at(-1)?.things ?? 0;
  const legend = () => document.querySelector(".legend")?.textContent;
  expect(legend()).toContain("Driven path");
  await show({ ...LAYERS, driven: false });
  await screen();
  expect(drawn.at(-1)?.things).toBeLessThan(all);
  expect(legend()).not.toContain("Driven path");
});

test("the view from the top is free once the mouse moves it", async () => {
  expect(pressed()).toEqual(["2D", "Top"]);
  await act(async () => zoom());
  expect(pressed()).toEqual(["2D", "Free"]);
  await press("Follow");
  await act(async () => zoom());
  expect(pressed()).toEqual(["2D", "Follow"]);
});

test("in 3D it is drawn by the other camera", async () => {
  await press("3D");
  await screen();
  expect(drawn.at(-1)?.camera).toBe("PerspectiveCamera");
  await press("2D");
  await screen();
  expect(drawn.at(-1)?.camera).toBe("OrthographicCamera");
});

test("a scenario that was refused says why in place of the world", async () => {
  await act(async () => send({ refused: "route.toml: line 3: no" }));
  expect(document.querySelector('[role="alert"]')?.textContent).toContain(
    "route.toml: line 3: no",
  );
  expect(pressed()).toEqual([]);
});

test("a drawing that is gone gives its room on the graphics card back", async () => {
  giveBack.mockClear();
  await screen();
  expect(giveBack).not.toHaveBeenCalled();
  await act(async () => root.render(null));
  expect(giveBack).toHaveBeenCalledOnce();
});

test("a recording is seen from where the run was, and its way is known", async () => {
  await press("3D");
  await press("Follow");
  const stand = createRef<() => Stand>();
  const view = { session, theme: "light", layers: LAYERS, selected: 0 } as const;
  await act(async () => root.render(<View {...view} ref={stand} />));
  const from = stand.current?.();
  expect(from?.look).toEqual({ flat: false, way: "follow" });
  expect(text()).toContain("Scripted route");

  await act(async () => send({ stage: storedPast() }));
  await act(async () =>
    root.render(<View key="past" {...view} from={from} ref={stand} />),
  );
  expect(pressed()).toEqual(["3D", "Follow"]);
  const { target, from: way } = stand.current?.().spot ?? {};
  expect(target).toEqual(from?.spot?.target);
  expect(way?.distanceTo(from?.spot?.from ?? new Vector3())).toBeLessThan(1e-9);
  expect(text()).toContain("Path to come");
});
