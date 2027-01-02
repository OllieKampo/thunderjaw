// @vitest-environment happy-dom
import { Box3, Vector3 } from "three";
import { expect, test, vi } from "vitest";
import { Camera, type Look } from "./camera";

const [WIDE, HIGH] = [900, 600];

/** A camera for a view of this size, with a mouse that moves it. */
function camera(look: Look, [width, height] = [WIDE, HIGH]) {
  const place = document.createElement("canvas");
  Object.defineProperty(place, "clientWidth", { value: width });
  Object.defineProperty(place, "clientHeight", { value: height });
  const moved = vi.fn();
  const camera = new Camera(place, moved);
  camera.resize(width, height);
  camera.look = look;
  const wheel = (deltaY: number) =>
    place.dispatchEvent(new WheelEvent("wheel", { deltaY }));
  // happy-dom lacks these.
  place.setPointerCapture = () => {};
  place.releasePointerCapture = () => {};
  const drag = (x: number, y: number, button: number) => {
    const mouse = { pointerId: 1, pointerType: "mouse", button };
    const on = document.body.appendChild(place);
    on.dispatchEvent(
      new PointerEvent("pointerdown", { ...mouse, clientX: 0, clientY: 0 }),
    );
    const there = { ...mouse, clientX: x, clientY: y, bubbles: true };
    on.dispatchEvent(new PointerEvent("pointermove", there));
    on.dispatchEvent(new PointerEvent("pointerup", there));
  };
  /** Where a place is in the view, from -1 to 1 across and up. */
  const at = (x: number, y: number, z = 0) => {
    camera.now.updateMatrixWorld();
    return new Vector3(x, y, z).project(camera.now);
  };
  return { camera, moved, wheel, drag, at };
}

const box = new Box3(new Vector3(-10, 2, 0), new Vector3(30, 20, 3));

test.each([
  [true, "2D"],
  [false, "3D"],
])("the whole world is in the view from the top, and fills it, in 2D: %s", (flat) => {
  for (const size of [
    [900, 600],
    [300, 800],
    [2000, 300],
  ]) {
    const { camera: top, at } = camera({ flat, way: "top" }, size as [number, number]);
    top.bounds = box;
    let furthest = 0;
    for (const x of [box.min.x, box.max.x]) {
      for (const y of [box.min.y, box.max.y]) {
        for (const z of [box.min.z, box.max.z]) {
          const corner = at(x, y, z);
          expect(Math.abs(corner.z)).toBeLessThan(1);
          const off = Math.max(Math.abs(corner.x), Math.abs(corner.y));
          furthest = Math.max(furthest, off);
        }
      }
    }
    expect(furthest).toBeLessThan(1);
    expect(furthest).toBeGreaterThan(0.6);
  }
});

test.each([true, false])("x goes to the right and y up, in 2D: %s", (flat) => {
  const { at } = camera({ flat, way: "top" });
  const middle = at(0, 0);
  expect(at(1, 0).x).toBeGreaterThan(middle.x + 0.05);
  expect(at(1, 0).y).toBeCloseTo(middle.y);
  expect(at(0, 1).y).toBeGreaterThan(middle.y + 0.05);
  expect(at(0, 1).x).toBeCloseTo(middle.x);
  // In 3D what is higher up is further up in the view.
  expect(at(0, 0, 1).y > middle.y + 0.05).toBe(!flat);
});

test.each([true, false])("a robot is followed wherever it goes, in 2D: %s", (flat) => {
  const { camera: follow, moved, wheel, at } = camera({ flat, way: "follow" });
  follow.robot = new Vector3(3, 4, 0);
  const before = follow.pixelsPerMetre(follow.target);
  wheel(100);
  const scale = follow.pixelsPerMetre(follow.target);
  expect(scale).toBeLessThan(before);
  expect(moved).toHaveBeenCalled();
  for (const [x, y] of [
    [3, 4],
    [-500, 900],
  ] as const) {
    follow.robot = new Vector3(x, y, 0);
    expect(at(x, y).x).toBeCloseTo(0, 4);
    expect(at(x, y).y).toBeCloseTo(0, 4);
    expect(follow.pixelsPerMetre(follow.target)).toBeCloseTo(scale, 3);
  }
});

test("a large world is seen closer around a robot", () => {
  const { camera: look } = camera({ flat: true, way: "top" });
  look.bounds = new Box3(new Vector3(-500, -500, 0), new Vector3(500, 500, 0));
  expect(look.pixelsPerMetre(look.target)).toBeLessThan(1);
  look.look = { flat: true, way: "follow" };
  expect(look.pixelsPerMetre(look.target)).toBeCloseTo(HIGH / 12);
});

test("between 2D and 3D it looks at the same place from as near", () => {
  const { camera: look, wheel } = camera({ flat: true, way: "top" });
  look.bounds = box;
  look.look = { flat: true, way: "free" };
  wheel(-100);
  const [target, scale] = [look.target.clone(), look.pixelsPerMetre(look.target)];
  for (const flat of [false, true]) {
    look.look = { flat, way: "free" };
    expect(look.target.distanceTo(target)).toBeLessThan(1e-6);
    expect(look.pixelsPerMetre(target)).toBeCloseTo(scale, 4);
  }
});

test("only the mouse is told of, and not what the camera does by itself", () => {
  const { camera: look, moved, wheel } = camera({ flat: true, way: "top" });
  look.bounds = box;
  look.look = { flat: false, way: "top" };
  look.robot = new Vector3(1, 1, 0);
  look.resize(300, 300);
  expect(moved).not.toHaveBeenCalled();
  wheel(100);
  expect(moved).toHaveBeenCalledOnce();
});

test("in 3D the camera stays above the floor, wherever the mouse drags it", () => {
  const { camera: look, moved, drag } = camera({ flat: false, way: "free" });
  for (const [x, y, button] of [
    [0, -2_000, 0],
    [0, -2_000, 2],
    [900, 3_000, 2],
    [-700, -1_000, 0],
  ] as const) {
    drag(x, y, button);
    expect(look.target.z).toBeCloseTo(0);
    expect(look.now.position.z).toBeGreaterThan(0);
  }
  expect(moved).toHaveBeenCalled();
  expect(look.target.length()).toBeGreaterThan(5);
});

test("in 2D both buttons of the mouse move the view along, and none turns it", () => {
  for (const button of [0, 2]) {
    const { camera: look, drag } = camera({ flat: true, way: "free" });
    const scale = look.pixelsPerMetre(look.target);
    drag(-100, 50, button);
    expect(look.target.x).toBeCloseTo(100 / scale);
    expect(look.target.y).toBeCloseTo(50 / scale);
    const down = look.now.getWorldDirection(new Vector3());
    expect(down.z).toBeCloseTo(-1);
  }
});

test.each([
  { flat: true, way: "free" },
  { flat: false, way: "free" },
  { flat: true, way: "follow" },
  { flat: false, way: "follow" },
] as const)("another camera can stand where one stands, $flat, $way", (look) => {
  const one = camera(look);
  one.camera.bounds = box;
  one.camera.robot = new Vector3(3, 4, 0);
  one.wheel(-500);
  one.drag(40, 30, 2);
  one.drag(70, 20, 0);
  // The other one has no size yet when it is told.
  const other = camera(look, [1, 1]);
  other.camera.bounds = box;
  other.camera.spot = one.camera.spot;
  other.camera.resize(WIDE, HIGH);
  other.camera.robot = new Vector3(3, 4, 0);
  for (const [x, y] of [
    [0, 0],
    [7, -3],
    [20, 15],
  ] as const) {
    expect(other.at(x, y).distanceTo(one.at(x, y))).toBeLessThan(1e-9);
  }
  expect(other.moved).not.toHaveBeenCalled();
});
