import {
  BufferAttribute,
  BufferGeometry,
  DataTexture,
  DynamicDrawUsage,
  LinearFilter,
  Sphere,
} from "three";

/**
 * A shape whose points change with every frame. Its buffer only ever grows, so
 * that the graphics card need not make a new one each time.
 */
export class Changing extends BufferGeometry {
  constructor() {
    super();
    this.#hold(64);
    // three.js sorts what it draws by the middle of this, and would read every
    // point to find it. Where the points are does not matter here.
    this.boundingSphere = new Sphere();
  }

  get points(): BufferAttribute {
    return this.getAttribute("position") as BufferAttribute;
  }

  /** Takes these points in place of those before, three numbers each. */
  fill(points: Float32Array): void {
    if (points.length > this.points.array.length) {
      this.dispose();
      this.#hold((2 * points.length) / 3);
    }
    this.points.array.set(points);
    this.points.needsUpdate = true;
  }

  #hold(count: number): void {
    const points = new BufferAttribute(new Float32Array(3 * count), 3);
    this.setAttribute("position", points.setUsage(DynamicDrawUsage));
  }
}

/**
 * A picture for points that are drawn as small marks. `inside` says how far
 * into the mark a place is, in pixels, where the picture goes from -1 to 1.
 */
export function mark(inside: (x: number, y: number) => number): DataTexture {
  const size = 32;
  const pixels = new Uint8Array(4 * size * size).fill(255);
  for (let row = 0; row < size; row++) {
    for (let column = 0; column < size; column++) {
      const [x, y] = [column, row].map((at) => (2 * at + 1) / size - 1) as [
        number,
        number,
      ];
      const cover = Math.min(Math.max(inside(x, y) * (size / 2) + 0.5, 0), 1);
      pixels[4 * (row * size + column) + 3] = 255 * cover;
    }
  }
  const picture = new DataTexture(pixels, size, size);
  picture.magFilter = LinearFilter;
  picture.minFilter = LinearFilter;
  picture.needsUpdate = true;
  return picture;
}
