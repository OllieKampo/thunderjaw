import {
  Box3,
  MOUSE,
  OrthographicCamera,
  PerspectiveCamera,
  type Camera as ThreeCamera,
  TOUCH,
  Vector3,
} from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";

/** How the world is looked at. */
export interface Look {
  /** In 2D, straight from above, or in 3D. */
  flat: boolean;
  way: Way;
}

/**
 * `top` shows the whole world, `follow` keeps the selected robot in the
 * middle, and `free` goes with the mouse.
 */
export type Way = "top" | "follow" | "free";

/** So many pixels at each side, and above and below. */
export interface Edge {
  x: number;
  y: number;
}

/** Where a camera is. */
export interface Spot {
  /** The place on the floor that it looks at. */
  target: Vector3;
  /** Where it is, measured from there. */
  from: Vector3;
  /** How many pixels a metre takes in 2D. */
  zoom: number;
}

/**
 * How much of the view's edge stays free round the world, in pixels: room for
 * what lies over the view.
 */
const EDGE: Edge = { x: 28, y: 52 };
/** How much of the world is seen around a robot at the most, in metres. */
const AROUND = 12;
/** From where the world is seen in 3D: from the south, and from high up. */
const FROM = new Vector3(0, -1, 1.5).normalize();
/** How high the camera in 2D is, above everything there is. */
const HIGH = 1_000;

/**
 * The two cameras, and the mouse that moves them.
 *
 * In 2D, x goes to the right and y up the screen, and both are measured alike.
 * In 3D, z goes up. What both look at is a place on the floor.
 */
export class Camera {
  #flat = new OrthographicCamera(-1, 1, 1, -1, 0, 2 * HIGH);
  #deep = new PerspectiveCamera(50);
  #over: OrbitControls;
  #round: OrbitControls;
  #look: Look = { flat: true, way: "top" };
  #bounds = new Box3(new Vector3(), new Vector3());
  #robot = new Vector3();
  #size = { x: 1, y: 1 };
  #edge: Edge;
  /** Whether the camera is being moved by this, and not by the mouse. */
  #isMine = false;

  /**
   * `moved` is called when the mouse moved the camera. `edge` is what stays
   * free round the world, in pixels.
   */
  constructor(place: HTMLElement, moved: () => void, edge = EDGE) {
    this.#edge = edge;
    this.#deep.up.set(0, 0, 1);
    this.#over = new OrbitControls(this.#flat, place);
    this.#over.enableRotate = false;
    this.#over.mouseButtons.LEFT = MOUSE.PAN;
    this.#over.touches.ONE = TOUCH.PAN;
    this.#round = new OrbitControls(this.#deep, place);
    // What it looks at moves along the floor alone, and it never goes down to
    // the height of that. So it stays above the floor.
    this.#round.screenSpacePanning = false;
    this.#round.maxPolarAngle = Math.PI / 2 - 0.02;
    this.#round.minDistance = 0.5;
    this.#round.maxDistance = 5_000;
    for (const controls of [this.#over, this.#round]) {
      controls.addEventListener("change", () => {
        this.#clip();
        if (!this.#isMine) {
          moved();
        }
      });
    }
    this.look = this.#look;
  }

  /** What the world is drawn with now. */
  get now(): OrthographicCamera | PerspectiveCamera {
    return this.#look.flat ? this.#flat : this.#deep;
  }

  /** The place on the floor that it looks at. */
  get target(): Vector3 {
    return this.#controls.target;
  }

  /** How far it sees, in metres. */
  get reach(): number {
    return this.#look.flat
      ? Math.hypot(this.#size.x, this.#size.y) / this.#flat.zoom
      : Math.min(200 * this.#distance, 20_000);
  }

  get #controls(): OrbitControls {
    return this.#look.flat ? this.#over : this.#round;
  }

  get #distance(): number {
    return this.#deep.position.distanceTo(this.#round.target);
  }

  /** How many pixels high something of one metre is from one metre away. */
  get #focus(): number {
    return this.#size.y / (2 * Math.tan((this.#deep.fov * Math.PI) / 360));
  }

  /** How many pixels a metre takes at this place. */
  readonly pixelsPerMetre = (at: Vector3): number => {
    if (this.#look.flat) {
      return this.#flat.zoom;
    }
    const ahead = this.#deep.getWorldDirection(new Vector3());
    const away = ahead.dot(at.clone().sub(this.#deep.position));
    return this.#focus / Math.max(away, this.#deep.near);
  };

  get look(): Look {
    return this.#look;
  }

  /** Changes how the world is looked at, and keeps what it can of the view. */
  set look(look: Look) {
    const [target, scale] = [this.target.clone(), this.pixelsPerMetre(this.target)];
    const wasFlat = this.#look.flat;
    this.#look = look;
    this.#over.enabled = look.flat;
    this.#round.enabled = !look.flat;
    this.#over.enablePan = this.#round.enablePan = look.way !== "follow";
    if (look.way === "top") {
      this.#showAll();
      return;
    }
    if (look.way === "follow") {
      target.copy(this.#robot);
    }
    const near = look.way === "follow" ? this.#size.y / AROUND : 0;
    this.#aim(target, Math.max(scale, near), wasFlat !== look.flat);
  }

  get spot(): Spot {
    const { target, now } = this;
    const from = now.position.clone().sub(target);
    return { target: target.clone(), from, zoom: this.#flat.zoom };
  }

  /** Goes where another one was that looks at the world in the same way. */
  set spot({ target, from, zoom }: Spot) {
    this.#flat.zoom = zoom;
    this.#move(this.now, target, from);
  }

  /** What there is to see, for `top`. */
  set bounds(bounds: Box3) {
    this.#bounds = bounds;
    if (this.#look.way === "top") {
      this.#showAll();
    }
  }

  /** Where the selected robot is, for `follow`. */
  set robot(at: Vector3) {
    this.#robot.copy(at);
    if (this.#look.way === "follow") {
      this.#aim(at, this.pixelsPerMetre(this.target), false);
    }
  }

  /** Fits the picture into a view of this size. */
  resize(width: number, height: number): void {
    this.#size = { x: width, y: height };
    Object.assign(this.#flat, {
      left: -width / 2,
      right: width / 2,
      top: height / 2,
      bottom: -height / 2,
    });
    this.#deep.aspect = width / height;
    for (const camera of [this.#flat, this.#deep]) {
      camera.updateProjectionMatrix();
    }
    if (this.#look.way === "top") {
      this.#showAll();
    }
  }

  dispose(): void {
    this.#over.dispose();
    this.#round.dispose();
  }

  /** Looks at a place on the floor, with so many pixels for a metre of it. */
  #aim(target: Vector3, scale: number, anew: boolean): void {
    const at = new Vector3(target.x, target.y, 0);
    if (this.#look.flat) {
      this.#flat.zoom = scale;
      this.#move(this.#flat, at, new Vector3(0, 0, HIGH));
      return;
    }
    const from = this.#deep.position.clone().sub(this.#round.target);
    const way = anew ? FROM : from.normalize();
    this.#move(this.#deep, at, way.clone().multiplyScalar(this.#focus / scale));
  }

  /** Looks at the whole world, as close as it fits. */
  #showAll(): void {
    const middle = this.#bounds.getCenter(new Vector3());
    const room = {
      x: Math.max(this.#size.x - 2 * this.#edge.x, this.#size.x / 2),
      y: Math.max(this.#size.y - 2 * this.#edge.y, this.#size.y / 2),
    };
    if (this.#look.flat) {
      const size = this.#bounds.getSize(new Vector3());
      // A world without anything in it is shown a few metres wide.
      const [x, y] = [Math.max(size.x, 4), Math.max(size.y, 4)];
      this.#aim(middle, Math.min(room.x / x, room.y / y), false);
      return;
    }
    // From how far away each corner is inside the view, seen along the same
    // line. `right`, `up` and `FROM` are the axes of the camera.
    const right = new Vector3(0, 0, 1).cross(FROM).normalize();
    const up = FROM.clone().cross(right);
    const focus = this.#focus;
    let away = 4;
    for (let corner = 0; corner < 8; corner++) {
      const at = new Vector3(
        corner & 1 ? this.#bounds.min.x : this.#bounds.max.x,
        corner & 2 ? this.#bounds.min.y : this.#bounds.max.y,
        corner & 4 ? this.#bounds.min.z : this.#bounds.max.z,
      );
      at.sub(new Vector3(middle.x, middle.y, 0));
      const across = Math.max(
        Math.abs(at.dot(right)) / (room.x / 2),
        Math.abs(at.dot(up)) / (room.y / 2),
      );
      away = Math.max(away, across * focus + at.dot(FROM));
    }
    this.#aim(middle, focus / away, true);
  }

  #move(camera: ThreeCamera, target: Vector3, from: Vector3): void {
    this.#isMine = true;
    const controls = this.#controls;
    controls.target.copy(target);
    camera.position.copy(target).add(from);
    controls.update();
    this.#isMine = false;
    this.#clip();
  }

  /**
   * Cuts off what is nearer and further than it has to see, by how far away
   * it looks. Depth has few digits, and what lies close would flicker.
   */
  #clip(): void {
    this.#deep.near = this.#distance / 100;
    this.#deep.far = this.#distance * 1_000;
    this.#deep.updateProjectionMatrix();
    this.#flat.updateProjectionMatrix();
  }
}
