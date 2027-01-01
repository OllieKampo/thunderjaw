import {
  BufferAttribute,
  BufferGeometry,
  type LineBasicMaterial,
  LineSegments,
  Vector3,
} from "three";

/** The axes, as the letter and the way of each. */
export const AXES = [
  ["x", new Vector3(1, 0, 0)],
  ["y", new Vector3(0, 1, 0)],
  ["z", new Vector3(0, 0, 1)],
] as const;

/** The three axes of a frame, as lines of this length in metres. */
export class Axes extends LineSegments<BufferGeometry, LineBasicMaterial> {
  constructor(length: number, material: LineBasicMaterial) {
    const ends = AXES.flatMap(([, way]) => [0, 0, 0, ...way.toArray()]);
    const lines = new BufferGeometry();
    lines.setAttribute("position", new BufferAttribute(new Float32Array(ends), 3));
    super(lines, material);
    this.scale.setScalar(length);
  }
}
