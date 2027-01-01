import {
  BufferAttribute,
  BufferGeometry,
  Color,
  ExtrudeGeometry,
  Fog,
  Group,
  LineBasicMaterial,
  LineSegments,
  Mesh,
  MeshBasicMaterial,
  PerspectiveCamera,
  Points,
  PointsMaterial,
  Scene,
  Shape,
  Sphere,
  Vector3,
} from "three";
import { type Frame, MARKER } from "./frame";

/** The colours that the scene takes from the palette. */
export interface SceneColours {
  background: string;
  text: string;
  line: string;
  cyan: string;
  indigo: string;
}

/** How far the grid reaches to each side, in metres. Fog hides its end. */
const REACH = 40;
/**
 * How far the camera may go from what it looks at, in metres. Well before the
 * fog is complete, or it would hide everything.
 */
export const FURTHEST = 20;
const AXIS = 1.5;

/** The axes, as the letter and the way of each. */
export const AXES = [
  ["x", new Vector3(1, 0, 0)],
  ["y", new Vector3(0, 1, 0)],
  ["z", new Vector3(0, 0, 1)],
] as const;

/**
 * What there is to see, without the drawing of it, so that a test needs no
 * graphics.
 *
 * It lies in the world's own axes, x forward, y left and z up, where three.js
 * by itself has y up. Places are measured from the frame's origin, as they
 * came, for an `f32` in the graphics card holds no more.
 */
export class WorldScene {
  readonly scene = new Scene();
  readonly camera = new PerspectiveCamera(50, 1, 0.1, 500);

  #grid = new LineSegments(gridLines(), new LineBasicMaterial());
  #axes = new LineSegments(new BufferGeometry(), new LineBasicMaterial());
  #markers = new Group();
  #markerShape = markerShape();
  #markerColours = [new MeshBasicMaterial(), new MeshBasicMaterial()];
  #points = new Points(new BufferGeometry(), new PointsMaterial({ size: 0.04 }));

  constructor() {
    this.camera.up.set(0, 0, 1);
    this.camera.position.set(-6, -8, 7);
    this.camera.lookAt(0, 0, 0);
    const ends = AXES.flatMap(([, way]) => [0, 0, 0, ...way.toArray()]);
    this.#axes.geometry.setAttribute(
      "position",
      new BufferAttribute(new Float32Array(ends), 3),
    );
    this.#axes.scale.setScalar(AXIS);
    // Just above the grid, or the two would flicker through each other.
    this.#axes.renderOrder = 1;
    this.#axes.material.depthTest = false;
    this.#points.frustumCulled = false;
    this.scene.fog = new Fog(0, 14, REACH);
    this.scene.add(this.#grid, this.#axes, this.#markers, this.#points);
  }

  /** Takes on the colours of a theme. */
  paint(colours: SceneColours): void {
    const background = new Color(colours.background);
    this.scene.background = background;
    this.scene.fog?.color.copy(background);
    this.#grid.material.color.set(colours.line);
    this.#axes.material.color.set(colours.text);
    const [top, side] = this.#markerColours as [MeshBasicMaterial, MeshBasicMaterial];
    top.color.set(colours.cyan);
    side.color.set(colours.cyan).lerp(background, 0.45);
    this.#points.material.color.set(colours.indigo);
  }

  /** Puts everything where the frame says. */
  show(frame: Frame): void {
    // The grid's lines are on whole metres, and so is every origin.
    this.#axes.position.fromArray(frame.origin).negate();
    const count = frame.markers.length / MARKER;
    while (this.#markers.children.length < count) {
      this.#markers.add(new Mesh(this.#markerShape, this.#markerColours));
    }
    for (const [index, marker] of this.#markers.children.entries()) {
      marker.visible = index < count;
      if (marker.visible) {
        marker.position.fromArray(frame.markers, index * MARKER);
        marker.quaternion.fromArray(frame.markers, index * MARKER + 3);
      }
    }
    if (frame.points.length > 0 || this.#points.visible) {
      this.#points.visible = frame.points.length > 0;
      this.#points.geometry.dispose();
      this.#points.geometry = new BufferGeometry();
      this.#points.geometry.setAttribute(
        "position",
        new BufferAttribute(frame.points, 3),
      );
      // three.js sorts what it draws by the middle of this, and would read
      // every point twice to find it. Where the points come does not matter.
      this.#points.geometry.boundingSphere = new Sphere();
    }
  }

  /** Fits the picture into a view of this size. */
  resize(width: number, height: number): void {
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
  }

  /** Where the letter of an axis belongs, from -1 to 1 across and up the view. */
  letter(way: Vector3): Vector3 {
    this.camera.updateMatrixWorld();
    const place = way.clone().multiplyScalar(AXIS * 1.12);
    return place.add(this.#axes.position).project(this.camera);
  }

  /** Lets go of what the graphics card holds. */
  dispose(): void {
    this.#grid.geometry.dispose();
    this.#grid.material.dispose();
    this.#axes.geometry.dispose();
    this.#axes.material.dispose();
    this.#markerShape.dispose();
    for (const colour of this.#markerColours) {
      colour.dispose();
    }
    this.#points.geometry.dispose();
    this.#points.material.dispose();
  }
}

/**
 * A line on the floor at each whole metre, both ways.
 *
 * Each is cut at every metre. A long line that passes by the camera ends
 * hundreds of thousands of pixels off the screen, and where a processor draws
 * in place of a graphics card, as in CI, that came out as wide bands.
 */
function gridLines(): BufferGeometry {
  const ends: number[] = [];
  for (let across = -REACH; across <= REACH; across++) {
    for (let along = -REACH; along < REACH; along++) {
      ends.push(along, across, 0, along + 1, across, 0);
      ends.push(across, along, 0, across, along + 1, 0);
    }
  }
  const lines = new BufferGeometry();
  return lines.setAttribute("position", new BufferAttribute(new Float32Array(ends), 3));
}

/** An arrowhead that lies on the floor and points along x. */
function markerShape(): ExtrudeGeometry {
  const outline = new Shape();
  outline.moveTo(0.4, 0);
  outline.lineTo(-0.28, 0.26);
  outline.lineTo(-0.12, 0);
  outline.lineTo(-0.28, -0.26);
  outline.closePath();
  return new ExtrudeGeometry(outline, { depth: 0.12, bevelEnabled: false });
}
