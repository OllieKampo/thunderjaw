import { Mesh, Points, Vector3 } from "three";
import { expect, test } from "vitest";
import type { Frame } from "./frame";
import { AXES, WorldScene } from "./scene";

/** A frame with one marker, at this place and with this heading. */
function frame(x: number, y: number, heading: number): Frame {
  const turn = [0, 0, Math.sin(heading / 2), Math.cos(heading / 2)];
  return {
    number: 1,
    step: 0,
    time: 0,
    stepLength: 0.002,
    paused: false,
    origin: [0, 0, 0],
    markers: new Float32Array([x, y, 0, ...turn]),
    points: new Float32Array(),
  };
}

function marker(world: WorldScene): Mesh {
  let found: Mesh | undefined;
  world.scene.traverseVisible((thing) => {
    found = thing instanceof Mesh ? thing : found;
  });
  if (!found) {
    throw new Error("there is no marker");
  }
  found.updateWorldMatrix(true, false);
  return found;
}

test("z is up on the screen, and y is to the left of x", () => {
  const world = new WorldScene();
  world.resize(800, 600);
  const [x, y, z] = AXES.map(([, way]) => world.letter(way));
  const middle = world.letter(new Vector3());
  expect(z?.x).toBeCloseTo(middle.x);
  expect(z?.y).toBeGreaterThan(middle.y + 0.1);
  expect(y?.x).toBeLessThan(middle.x - 0.1);
  expect(x?.x).toBeGreaterThan(middle.x + 0.1);
});

test("a positive heading turns the marker anticlockwise, seen from above", () => {
  const world = new WorldScene();
  world.camera.up.set(1, 0, 0);
  world.camera.position.set(0, 0, 10);
  world.camera.lookAt(0, 0, 0);
  world.camera.updateMatrixWorld();
  // With x up the screen, y is to its left, and so is a quarter turn.
  world.show(frame(1, 2, Math.PI / 2));
  const shape = marker(world);
  const at = shape.localToWorld(new Vector3());
  const tip = shape.localToWorld(new Vector3(1, 0, 0));
  expect(at.toArray()).toEqual([1, 2, 0]);
  expect(tip.y).toBeCloseTo(3);
  expect(tip.x).toBeCloseTo(1);
  expect(tip.project(world.camera).x).toBeLessThan(at.project(world.camera).x - 0.1);
});

test("the shape of a marker points along its own x", () => {
  const world = new WorldScene();
  world.show(frame(0, 0, 0));
  const { geometry } = marker(world);
  geometry.computeBoundingBox();
  const box = geometry.boundingBox;
  expect(box?.max.x).toBeGreaterThan(-(box?.min.x ?? 0));
  expect(box?.max.y).toBeCloseTo(-(box?.min.y ?? 0));
  expect(box?.min.z).toBe(0);
});

test("the axes stay at the world's origin, however far it is", () => {
  const world = new WorldScene();
  world.show({ ...frame(0, 0, 0), origin: [1000, -2000, 0] });
  // The grid comes first, and the axes after it.
  const [, axes] = world.scene.children.filter(({ type }) => type === "LineSegments");
  expect(axes?.position.toArray()).toEqual([-1000, 2000, -0]);
});

test("markers and points that are gone are no longer shown", () => {
  const world = new WorldScene();
  const many = frame(0, 0, 0);
  world.show({
    ...many,
    markers: new Float32Array([...many.markers, ...many.markers]),
    points: new Float32Array([1, 2, 3, 4, 5, 6]),
  });
  const shown = () => {
    let count = 0;
    world.scene.traverseVisible((thing) => {
      count += Number(thing instanceof Mesh || thing.type === "Points");
    });
    return count;
  };
  expect(shown()).toBe(3);
  world.show(many);
  expect(shown()).toBe(1);
});

test("three.js has no need to read the points by itself", () => {
  const world = new WorldScene();
  for (let count = 1; count <= 2; count++) {
    world.show({ ...frame(0, 0, 0), points: new Float32Array(3 * count) });
    const points = world.scene.children.find((thing) => thing instanceof Points);
    // Without this it works the sphere out from all of them, for each frame.
    expect(points?.geometry.boundingSphere).toBeTruthy();
  }
});
