import { Box3, ExtrudeGeometry, Group, Mesh, Shape, Vector3 } from "three";
import { Axes } from "./axes";
import { POSE } from "./frame";
import type { Paint } from "./paint";
import { outline, place } from "./solids";
import type { Robot, Sensor } from "./stage";

/** How long the arrowhead of a robot is at the least, in pixels. */
const SMALLEST = 20;

/**
 * The robots: each an arrowhead of its size that points the way it faces,
 * with its own frame and those of its sensors, and what it runs into things
 * with.
 */
export class Robots extends Group {
  #paint: Paint;
  #robots: Drawn[];

  constructor(robots: Robot[], sensors: Sensor[], paint: Paint) {
    super();
    this.#paint = paint;
    this.#robots = robots.map((robot, index) => {
      const on = sensors.filter((sensor) => sensor.robot === index);
      return new Drawn(robot, on, paint);
    });
    for (const robot of this.#robots) {
      this.add(robot);
    }
  }

  /** Puts each where it is, seven numbers a robot. */
  show(poses: Float32Array): void {
    for (const [index, robot] of this.#robots.entries()) {
      robot.position.fromArray(poses, index * POSE);
      robot.quaternion.fromArray(poses, index * POSE + 3);
    }
  }

  /** Where this one is. */
  at(index: number): Vector3 | undefined {
    return this.#robots[index]?.position;
  }

  select(index: number): void {
    for (const [other, robot] of this.#robots.entries()) {
      const isIt = other === index;
      robot.arrow.material = isIt ? this.#paint.selected : this.#paint.others;
    }
  }

  /** Shows or hides the frames, and what the robots run into things with. */
  reveal(frames: boolean, bodies: boolean): void {
    for (const robot of this.#robots) {
      robot.frames.visible = frames;
      robot.body.visible = bodies;
    }
  }

  /**
   * Draws a robot that is small on the screen larger than it is, so that it is
   * never lost.
   */
  keepInSight(pixelsPerMetre: (at: Vector3) => number): void {
    for (const robot of this.#robots) {
      const long = robot.size.x * pixelsPerMetre(robot.position);
      robot.arrow.scale
        .copy(robot.size)
        .multiplyScalar(Math.max(1, SMALLEST / Math.max(long, 1e-6)));
    }
  }
}

class Drawn extends Group {
  readonly size: Vector3;
  readonly arrow: Mesh<ExtrudeGeometry, Paint["selected"]>;
  readonly frames = new Group();
  readonly body = new Group();

  constructor(robot: Robot, sensors: Sensor[], paint: Paint) {
    super();
    for (const part of robot.body) {
      this.body.add(outline(part, paint.body));
    }
    const box = new Box3().setFromObject(this.body);
    this.size = box.getSize(new Vector3());
    this.arrow = new Mesh(arrowhead(), paint.others);
    this.arrow.scale.copy(this.size);
    // A car's own frame is at its rear axle, and not in its middle.
    box.getCenter(this.arrow.position).setZ(0);
    this.frames.add(new Axes(0.9 * this.size.x, paint.frame));
    for (const { at } of sensors) {
      const frame = new Group().add(new Axes(0.3 * this.size.x, paint.frame));
      place(frame, at);
      this.frames.add(frame);
    }
    this.add(this.arrow, this.frames, this.body);
  }
}

/**
 * An arrowhead that points along x and fits into a box of one metre, and into
 * a round post as well. It stands on the floor.
 */
function arrowhead(): ExtrudeGeometry {
  const shape = new Shape();
  shape.moveTo(0.5, 0);
  shape.lineTo(-0.35, 0.35);
  shape.lineTo(-0.16, 0);
  shape.lineTo(-0.35, -0.35);
  shape.closePath();
  return new ExtrudeGeometry(shape, { depth: 1, bevelEnabled: false });
}
