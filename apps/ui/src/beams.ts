import { BufferAttribute, Group, LineSegments, Points } from "three";
import type { Scan } from "./frame";
import type { Paint } from "./paint";
import { Changing } from "./points";

/** What the lidars saw last: a faint line for each beam, a dot for each hit. */
export class Beams extends Group {
  #paint: Paint;

  constructor(paint: Paint) {
    super();
    this.#paint = paint;
  }

  show(scans: Scan[]): void {
    while (this.children.length < scans.length) {
      this.add(new Seen(this.#paint));
    }
    for (const [index, seen] of (this.children as Seen[]).entries()) {
      const scan = scans[index];
      seen.visible = scan !== undefined;
      if (scan) {
        seen.show(scan);
      }
    }
  }
}

/** One scan. */
class Seen extends Group {
  #rays: LineSegments<Changing>;
  #hits: Points<Changing>;

  constructor(paint: Paint) {
    super();
    this.#rays = new LineSegments(new Changing(), paint.ray);
    this.#hits = new Points(new Changing(), paint.hit);
    this.#rays.frustumCulled = false;
    this.#hits.frustumCulled = false;
    this.add(this.#rays, this.#hits);
  }

  show({ hits, points }: Scan): void {
    const rays = this.#rays.geometry;
    const beams = points.length / 3 - 1;
    rays.fill(points);
    if ((rays.index?.count ?? 0) < 2 * beams) {
      // From the first point, where the lidar was, to each of the others.
      const ends = new Uint32Array(2 * beams);
      for (let beam = 0; beam < beams; beam++) {
        ends[2 * beam + 1] = beam + 1;
      }
      rays.setIndex(new BufferAttribute(ends, 1));
    }
    rays.setDrawRange(0, 2 * beams);
    this.#hits.geometry.fill(points.subarray(3, 3 + 3 * hits));
    this.#hits.geometry.setDrawRange(0, hits);
  }
}
