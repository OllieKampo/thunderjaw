import {
  DynamicDrawUsage,
  Group,
  InstancedInterleavedBuffer,
  InterleavedBufferAttribute,
  Points,
  Sphere,
} from "three";
import type { LineMaterial } from "three/addons/lines/LineMaterial.js";
import { LineSegments2 } from "three/addons/lines/LineSegments2.js";
import { LineSegmentsGeometry } from "three/addons/lines/LineSegmentsGeometry.js";
import type { Paint } from "./paint";
import { Changing } from "./points";
import type { Robot } from "./stage";

/** How far above the floor the lines on it are, in metres. */
const ABOVE = 0.004;

/** The ways that the robots went, each three numbers a point. */
export class DrivenPaths extends Group {
  #paint: Paint;

  constructor(paint: Paint) {
    super();
    this.#paint = paint;
    this.position.z = 2 * ABOVE;
  }

  show(paths: Float32Array[]): void {
    while (this.children.length < paths.length) {
      this.add(new Way(this.#paint.driven));
    }
    for (const [index, way] of (this.children as Way[]).entries()) {
      way.show(paths[index] ?? new Float32Array());
    }
  }
}

/**
 * One line with a breadth in pixels, which a plain line cannot have. Each
 * stretch of it is drawn from its own point and the next one in the same
 * buffer, so the points need not be there twice.
 */
class Way extends LineSegments2 {
  #points = new InstancedInterleavedBuffer(new Float32Array(), 3);

  constructor(material: LineMaterial) {
    super(new LineSegmentsGeometry(), material);
    this.frustumCulled = false;
    this.geometry.boundingSphere = new Sphere();
  }

  show(points: Float32Array): void {
    const count = points.length / 3;
    this.visible = count > 1;
    if (!this.visible) {
      return;
    }
    if (points.length > this.#points.array.length) {
      this.geometry.dispose();
      const room = new Float32Array(2 * points.length);
      this.#points = new InstancedInterleavedBuffer(room, 3);
      this.#points.setUsage(DynamicDrawUsage);
      const from = (offset: number) =>
        new InterleavedBufferAttribute(this.#points, 3, offset);
      this.geometry.setAttribute("instanceStart", from(0));
      this.geometry.setAttribute("instanceEnd", from(3));
    }
    this.#points.array.set(points);
    this.#points.needsUpdate = true;
    this.geometry.instanceCount = count - 1;
  }
}

/** The way that the script takes each robot, with a mark at each order. */
export class ScriptedRoutes extends Group {
  constructor(robots: Robot[], paint: Paint) {
    super();
    this.position.z = ABOVE;
    for (const { route, marks } of robots) {
      if (route.length > 1) {
        const ends = route
          .slice(1)
          .flatMap((point, before) => [...(route[before] ?? point), ...point]);
        const line = new LineSegments2(new LineSegmentsGeometry(), paint.route);
        line.geometry.setPositions(ends);
        line.computeLineDistances();
        this.add(line);
      }
      const orders = new Changing();
      orders.fill(new Float32Array(marks.flat()));
      orders.setDrawRange(0, marks.length);
      const points = new Points(orders, paint.order);
      points.frustumCulled = false;
      this.add(points);
    }
  }
}
