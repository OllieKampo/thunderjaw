import {
  Box3,
  type BufferAttribute,
  LineSegments,
  Mesh,
  type Object3D,
  Vector3,
} from "three";
import { expect, test } from "vitest";
import { LAYERS, type Layers, WorldScene } from "./scene";
import { place, solid } from "./solids";
import type { Part, Shape } from "./stage";
import { storedFrame, storedStage } from "./stored";

/** The stored world, as it is drawn at the stored moment. */
function world() {
  const world = new WorldScene();
  world.build(storedStage());
  world.show(storedFrame());
  world.scene.updateMatrixWorld();
  return world;
}

/** What is seen of a scene: each thing with a shape, if nothing hides it. */
function seen({ scene }: WorldScene): Set<Object3D> {
  const things = new Set<Object3D>();
  scene.traverseVisible((thing) => {
    if ("geometry" in thing) {
      things.add(thing);
    }
  });
  return things;
}

test("a solid is drawn as large as it is, in its place", () => {
  const upright: Part["at"] = [1, 2, 3, 0, 0, 0, 1];
  const shapes: [Shape, number[]][] = [
    [{ box: { size: [0.2, 6, 1] } }, [0.1, 3, 0.5]],
    [{ sphere: { radius: 0.4 } }, [0.4, 0.4, 0.4]],
    [{ cylinder: { radius: 0.2, height: 1.5 } }, [0.2, 0.2, 0.75]],
    [{ capsule: { radius: 0.15, height: 1 } }, [0.15, 0.15, 0.5]],
  ];
  const { edge, face } = {
    edge: new LineSegments().material,
    face: new Mesh().material,
  };
  for (const [shape, half] of shapes) {
    const drawn = solid({ shape, at: upright }, face as never, edge as never);
    // Its faces and its edges each fill the same box.
    for (const part of drawn.children) {
      const box = new Box3().setFromObject(part, true);
      const middle = box.getCenter(new Vector3()).toArray();
      const size = box.getSize(new Vector3()).toArray();
      for (const axis of [0, 1, 2] as const) {
        expect(middle[axis]).toBeCloseTo(upright[axis], 6);
        expect(size[axis]).toBeCloseTo(2 * (half[axis] ?? 0), 3);
      }
    }
  }
});

test("a solid that is turned is drawn turned", () => {
  // A quarter of a round about z: what was long along x is now along y.
  const at: Part["at"] = [0, 0, 0, 0, 0, Math.SQRT1_2, Math.SQRT1_2];
  const box = new Mesh();
  place(box, at);
  box.updateMatrixWorld();
  const tip = box.localToWorld(new Vector3(2, 0, 0)).toArray();
  expect(tip[0]).toBeCloseTo(0);
  expect(tip[1]).toBeCloseTo(2);
});

test("a robot is an arrowhead as large as its body, where that is", () => {
  const scene = world();
  const { poses } = storedFrame();
  const arrows = [...seen(scene)].filter(
    (thing): thing is Mesh => thing instanceof Mesh && Array.isArray(thing.material),
  );
  expect(arrows).toHaveLength(3);
  for (const [index, { body }] of storedStage().robots.entries()) {
    const arrow = arrows[index] as Mesh;
    const [x = 0, y = 0] = poses.slice(7 * index);
    const yaw = storedFrame().robots[index]?.yaw ?? Number.NaN;
    // The middle of a car is ahead of its frame.
    const ahead = body[0]?.at[0] ?? Number.NaN;
    expect(ahead).toBe(index === 1 ? 0.25 : 0);
    const at = arrow.localToWorld(new Vector3());
    expect(at.x).toBeCloseTo(x + ahead * Math.cos(yaw), 5);
    expect(at.y).toBeCloseTo(y + ahead * Math.sin(yaw), 5);

    const shape = body[0]?.shape ?? { sphere: { radius: 0 } };
    const long =
      "cylinder" in shape
        ? 2 * shape.cylinder.radius
        : "box" in shape
          ? shape.box.size[0]
          : 0;
    const tip = arrow.localToWorld(new Vector3(0.5, 0, 0)).sub(at);
    expect(tip.length()).toBeCloseTo(long / 2);
    // Ahead is the way of its yaw, anticlockwise from x.
    expect(Math.atan2(tip.y, tip.x)).toBeCloseTo(yaw, 5);
  }
});

test("each beam goes from where the lidar was to where it ends", () => {
  const [rays] = [...seen(world())].filter(
    (thing): thing is LineSegments =>
      thing instanceof LineSegments && thing.material.opacity < 1,
  );
  const [scan] = storedFrame().scans;
  if (!rays || !scan) {
    throw new Error("there is no scan");
  }
  const places = rays.geometry.getAttribute("position") as BufferAttribute;
  const { count } = rays.geometry.drawRange;
  expect(count).toBe(2 * 24);
  const ends = [];
  for (let end = 0; end < count; end++) {
    const place = new Vector3().fromBufferAttribute(
      places,
      rays.geometry.index?.getX(end) ?? -1,
    );
    ends.push(...place.toArray());
  }
  const [x, y, z, ...rest] = scan.points;
  const wanted = [];
  for (let beam = 0; beam < rest.length; beam += 3) {
    wanted.push(x, y, z, ...rest.slice(beam, beam + 3));
  }
  expect(ends).toEqual(wanted);
});

test("each layer hides something, and nothing of another", () => {
  const scene = world();
  const names = Object.keys(LAYERS) as (keyof Layers)[];
  const all = Object.fromEntries(
    names.map((name) => [name, true]),
  ) as unknown as Layers;
  scene.layers = all;
  const whole = seen(scene);
  const hidden = new Set<Object3D>();
  for (const name of names) {
    scene.layers = { ...all, [name]: false };
    const left = seen(scene);
    const gone = [...whole].filter((thing) => !left.has(thing));
    expect(gone.length, name).toBeGreaterThan(0);
    for (const thing of gone) {
      expect(hidden.has(thing), name).toBe(false);
      hidden.add(thing);
    }
  }
  // The solids and the robots are in no layer.
  scene.layers = Object.fromEntries(
    names.map((name) => [name, false]),
  ) as unknown as Layers;
  expect(seen(scene).size).toBe(whole.size - hidden.size);
  expect(seen(scene).size).toBe(2 * 4 + 3);
});

test("what is gone in the next frame is no longer shown", () => {
  const scene = world();
  const before = seen(scene).size;
  scene.show(storedFrame({ paths: [], scans: [] }));
  // Three paths, and the rays and the dots of one scan.
  expect(seen(scene).size).toBe(before - 5);
  scene.show(storedFrame());
  expect(seen(scene).size).toBe(before);
});

test("the axes stay at the world's origin, however far it is", () => {
  const scene = world();
  const origin = new Vector3(-5000, 4000, 0);
  expect(scene.letter(new Vector3()).distanceTo(origin)).toBe(0);
});

test("another scenario takes the place of the one before", () => {
  const scene = world();
  const before = seen(scene).size;
  scene.build(storedStage());
  scene.show(storedFrame());
  expect(seen(scene).size).toBe(before);
});
