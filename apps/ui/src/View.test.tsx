// @vitest-environment happy-dom
import { act } from "react";
import { createRoot, type Root } from "react-dom/client";
import { Points, type Scene } from "three";
import { afterEach, beforeEach, expect, test, vi } from "vitest";
import { Session } from "./session";
import { storedBytes } from "./stored-frame";
import { View } from "./View";

/** What was drawn: for each time, where the first of its points is. */
const drawn = vi.hoisted(() => [] as (number | undefined)[]);

// There is no graphics here, so what draws only takes notes.
vi.mock("three", async (original) => ({
  ...(await original<typeof import("three")>()),
  WebGLRenderer: class {
    domElement = document.createElement("canvas");
    setPixelRatio() {}
    setSize() {}
    dispose() {}
    render(scene: Scene) {
      const points = scene.children.find((thing) => thing instanceof Points);
      drawn.push(points?.geometry.getAttribute("position")?.getX(0));
    }
  },
}));

vi.stubGlobal("IS_REACT_ACT_ENVIRONMENT", true);

let root: Root;
let waiting: FrameRequestCallback[];
let send: () => void;
/** What moves the camera by itself. */
let zoom: () => void;

/** The screen is drawn anew, and with it all that waits for that. */
const screen = () =>
  act(async () => {
    for (const draw of waiting.splice(0)) {
      draw(0);
    }
  });

beforeEach(async () => {
  waiting = [];
  vi.stubGlobal("requestAnimationFrame", (draw: FrameRequestCallback) =>
    waiting.push(draw),
  );
  const session = new Session({
    async open(frame) {
      send = () => frame(storedBytes().buffer);
    },
    async drawn() {},
    async tell() {},
  });
  await session.start();
  root = createRoot(document.body.appendChild(document.createElement("div")));
  await act(async () => root.render(<View session={session} theme="light" />));
  const canvas = document.querySelector("canvas");
  zoom = () => canvas?.dispatchEvent(new WheelEvent("wheel", { deltaY: 100 }));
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
  send();
  await screen();
  expect(drawn).toHaveLength(1);
  zoom();
  zoom();
  await screen();
  expect(drawn).toHaveLength(2);
  await screen();
  expect(drawn).toHaveLength(2);
});

test("it draws once if the camera moved and a frame came, in either order", async () => {
  send();
  zoom();
  await screen();
  expect(drawn).toHaveLength(1);
  zoom();
  send();
  await screen();
  expect(drawn).toHaveLength(2);
  expect(drawn[1]).toBeDefined();
});
