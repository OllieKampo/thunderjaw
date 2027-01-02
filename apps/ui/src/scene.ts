import {
  Box3,
  type BufferGeometry,
  Color,
  Group,
  HemisphereLight,
  Scene,
  Vector3,
} from "three";
import { Axes } from "./axes";
import { Beams } from "./beams";
import type { Camera } from "./camera";
import type { Frame } from "./frame";
import { Grid } from "./grid";
import { Paint, type SceneColours } from "./paint";
import { DrivenPaths, ScriptedRoutes } from "./paths";
import { Robots } from "./robots";
import { solid } from "./solids";
import type { Stage } from "./stage";

/** What is drawn, each of which can be hidden. */
export interface Layers {
  grid: boolean;
  /** The world's axes, and the frames of the robots and their sensors. */
  axes: boolean;
  driven: boolean;
  route: boolean;
  rays: boolean;
  /** What the robots run into things with. */
  bodies: boolean;
}

/** What is drawn at the start. */
export const LAYERS: Layers = {
  grid: true,
  axes: true,
  driven: true,
  route: true,
  rays: true,
  bodies: false,
};

/** How long the world's axes are, in metres. */
const AXIS = 1;

/**
 * What there is to see, without the drawing of it, so that a test needs no
 * graphics.
 *
 * It lies in the world's own axes, x forward, y left and z up, where three.js
 * by itself has y up. Places are measured from the stage's origin, as they
 * came, for an `f32` in the graphics card holds no more.
 */
export class WorldScene {
  readonly scene = new Scene();

  #paint = new Paint();
  #grid = new Grid(this.#paint.grid);
  #axes = new Axes(AXIS, this.#paint.axes);
  #driven = new DrivenPaths(this.#paint);
  #beams = new Beams(this.#paint);
  /** What is of one scenario, and is made anew for another. */
  #set = new Group();
  #robots = new Robots([], [], this.#paint);
  #routes = new ScriptedRoutes([], this.#paint);
  #layers = LAYERS;
  #selected = 0;

  constructor() {
    // A side that faces up has its own colour, and the others are darker.
    const light = new HemisphereLight("#ffffff", "#888888", Math.PI);
    light.position.set(0, 0, 1);
    this.scene.add(light, this.#grid, this.#set, this.#driven, this.#beams, this.#axes);
  }

  /** Takes on the colours of a theme. */
  take(colours: SceneColours): void {
    this.scene.background = new Color(colours.background);
    this.#paint.take(colours);
  }

  /** Builds what stands still, in place of what stood there. */
  build(stage: Stage): void {
    release(this.#set);
    this.#set.clear();
    this.#robots = new Robots(stage.robots, stage.sensors, this.#paint);
    this.#routes = new ScriptedRoutes(stage.robots, this.#paint);
    const { face, edge } = this.#paint;
    const solids = stage.solids.map((part) => solid(part, face, edge));
    this.#set.add(...solids, this.#routes, this.#robots);
    // The grid's lines are on whole metres, and so is every origin.
    this.#axes.position.fromArray(stage.origin).negate();
    this.select(this.#selected);
    this.show(undefined);
    this.layers = this.#layers;
  }

  /** Puts everything where the frame says. */
  show(frame: Frame | undefined): void {
    this.#driven.show(frame?.paths ?? []);
    this.#beams.show(frame?.scans ?? []);
    this.#robots.visible = frame !== undefined;
    if (frame) {
      this.#robots.show(frame.poses);
    }
  }

  set layers(layers: Layers) {
    this.#layers = layers;
    this.#grid.visible = layers.grid;
    this.#axes.visible = layers.axes;
    this.#driven.visible = layers.driven;
    this.#routes.visible = layers.route;
    this.#beams.visible = layers.rays;
    this.#robots.reveal(layers.axes, layers.bodies);
  }

  /** The robot of this place in the list stands out. */
  select(robot: number): void {
    this.#selected = robot;
    this.#robots.select(robot);
  }

  /** Where a robot is drawn. */
  robot(index: number): Vector3 | undefined {
    return this.#robots.at(index);
  }

  /** Fits what has a size on the screen to what the camera sees. */
  fit(camera: Camera): void {
    const { target, reach } = camera;
    this.#grid.lieUnder(target.x, target.y, reach);
    this.#paint.fit(camera.pixelsPerMetre(target), camera.look.flat);
    this.#robots.keepInSight(camera.pixelsPerMetre);
  }

  /** The place beside the end of a world's axis, for its letter. */
  letter(way: Vector3): Vector3 {
    return way.clone().multiplyScalar(AXIS).add(this.#axes.position);
  }

  /** Lets go of what the graphics card holds. */
  dispose(): void {
    release(this.scene);
    this.#paint.dispose();
  }
}

/** The box of a stage that holds all there is to see. */
export function boundsOf({ bounds: [from, to] }: Stage): Box3 {
  return new Box3(new Vector3(...from), new Vector3(...to));
}

/** Lets go of the shapes in a part of the scene. */
function release(part: Group | Scene): void {
  part.traverse((thing) => {
    if ("geometry" in thing) {
      (thing.geometry as BufferGeometry).dispose();
    }
  });
}
