import {
  BoxGeometry,
  BufferAttribute,
  BufferGeometry,
  CapsuleGeometry,
  CylinderGeometry,
  EdgesGeometry,
  Group,
  LineSegments,
  type Material,
  Mesh,
  SphereGeometry,
} from "three";
import type { Part, Place, Shape } from "./stage";

/** How many corners a round shape is drawn with. */
const ROUND = 48;

/** A solid with its edges, in its place. */
export function solid(part: Part, face: Material, edge: Material): Group {
  const body = new Mesh(faces(part.shape), face);
  place(body, part.at);
  return new Group().add(body, outline(part, edge));
}

/** The edges of a solid alone, in its place. */
export function outline(part: Part, edge: Material): LineSegments {
  const edges = new LineSegments(edgesOf(part.shape), edge);
  place(edges, part.at);
  return edges;
}

/** Puts something at a place with seven numbers. */
export function place(thing: Mesh | LineSegments | Group, at: Place): void {
  thing.position.set(at[0], at[1], at[2]);
  thing.quaternion.set(at[3], at[4], at[5], at[6]);
}

/** A post of three.js stands along y, and one of ours along z. */
const UPRIGHT = Math.PI / 2;

function faces(shape: Shape): BufferGeometry {
  if ("box" in shape) {
    return new BoxGeometry(...shape.box.size);
  }
  if ("sphere" in shape) {
    return new SphereGeometry(shape.sphere.radius, ROUND, ROUND / 2);
  }
  if ("cylinder" in shape) {
    const { radius, height } = shape.cylinder;
    return new CylinderGeometry(radius, radius, height, ROUND).rotateX(UPRIGHT);
  }
  const { radius, height } = shape.capsule;
  // three.js leaves the round ends out of the height.
  const post = height - 2 * radius;
  return new CapsuleGeometry(radius, post, ROUND / 4, ROUND).rotateX(UPRIGHT);
}

function edgesOf(shape: Shape): BufferGeometry {
  if ("box" in shape) {
    const box = new BoxGeometry(...shape.box.size);
    const edges = new EdgesGeometry(box);
    box.dispose();
    return edges;
  }
  // What is round has no edges. These are the lines that show its form, so that
  // it also has an outline seen from above and from the side.
  const points: number[] = [];
  if ("cylinder" in shape) {
    const { radius, height } = shape.cylinder;
    const end = height / 2;
    for (const z of [end, -end]) {
      arc(points, (cos, sin) => [radius * cos, radius * sin, z]);
    }
    for (const [x, y] of [
      [radius, 0],
      [0, radius],
      [-radius, 0],
      [0, -radius],
    ] as const) {
      points.push(x, y, end, x, y, -end);
    }
  } else {
    const { radius, height } =
      "sphere" in shape
        ? { ...shape.sphere, height: 2 * shape.sphere.radius }
        : shape.capsule;
    const end = height / 2 - radius;
    for (const z of new Set([end, -end])) {
      arc(points, (cos, sin) => [radius * cos, radius * sin, z]);
    }
    // Round the post and both its ends, in two ways.
    const along = (sin: number) => radius * sin + (sin < 0 ? -end : end);
    arc(points, (cos, sin) => [radius * cos, 0, along(sin)]);
    arc(points, (cos, sin) => [0, radius * cos, along(sin)]);
  }
  const edges = new BufferGeometry();
  return edges.setAttribute(
    "position",
    new BufferAttribute(new Float32Array(points), 3),
  );
}

/** Adds a closed line, whose points are given by the cosine and the sine. */
function arc(points: number[], at: (cos: number, sin: number) => number[]): void {
  for (let corner = 0; corner < ROUND; corner++) {
    for (const end of [corner, corner + 1]) {
      const angle = (2 * Math.PI * (end % ROUND)) / ROUND;
      points.push(...at(Math.cos(angle), Math.sin(angle)));
    }
  }
}
