import {
  Color,
  LineBasicMaterial,
  type Material,
  MeshBasicMaterial,
  MeshLambertMaterial,
  PointsMaterial,
} from "three";
import { LineMaterial } from "three/addons/lines/LineMaterial.js";
import { gridMaterial } from "./grid";
import { mark } from "./points";

/** The colours that the scene takes from the palette. */
export interface SceneColours {
  background: string;
  panel: string;
  text: string;
  muted: string;
  line: string;
  cyan: string;
}

/** Everything that the scene is drawn with, in the colours of a theme. */
export class Paint {
  readonly grid = gridMaterial();
  /** The sides and the edges of what stands in the world. */
  readonly face = new MeshLambertMaterial({
    // A little further away than they are, or they would cut up their edges.
    polygonOffset: true,
    polygonOffsetFactor: 1,
    polygonOffsetUnits: 1,
  });
  readonly edge = new LineBasicMaterial();
  /** Axes show through what they are in. */
  readonly axes = new LineBasicMaterial({ depthTest: false, transparent: true });
  readonly frame = new LineBasicMaterial({ depthTest: false, transparent: true });
  /** An arrowhead: its top, then its sides. */
  readonly selected = [new MeshBasicMaterial(), new MeshBasicMaterial()];
  readonly others = [new MeshBasicMaterial(), new MeshBasicMaterial()];
  /** What a robot runs into things with. */
  readonly body = new LineBasicMaterial({ depthTest: false, transparent: true });
  readonly driven = new LineMaterial({ linewidth: 2.4 });
  readonly route = new LineMaterial({
    linewidth: 1.6,
    dashed: true,
    dashSize: 5,
    gapSize: 4,
  });
  /** An order, as the outline of a square that stands on a corner. */
  readonly order = new PointsMaterial({
    ...SPOT,
    size: 14,
    map: mark((x, y) => 0.09 - Math.abs(Math.abs(x) + Math.abs(y) - 0.85)),
  });
  readonly ray = new LineBasicMaterial({
    transparent: true,
    opacity: 0.2,
    depthWrite: false,
  });
  readonly hit = hitMaterial();

  take(colours: SceneColours): void {
    const { background, panel, text, muted, line, cyan } = colours;
    this.grid.uniforms.colour?.value.set(line);
    this.face.color.set(panel);
    this.edge.color.set(muted);
    this.axes.color.set(text);
    this.frame.color.set(text);
    this.body.color.set(text);
    this.route.color.set(muted);
    this.order.color.set(muted);
    for (const live of [this.driven, this.ray, this.hit]) {
      live.color.set(cyan);
    }
    // The sides of an arrowhead are fainter than its top, and so is one that
    // is not selected.
    const behind = new Color(background);
    for (const [material, faint] of [
      [this.selected[0], 0],
      [this.selected[1], 0.45],
      [this.others[0], 0.45],
      [this.others[1], 0.7],
    ] as const) {
      material?.color.set(cyan).lerp(behind, faint);
    }
  }

  /**
   * Fits it to the camera: dashes stay as long as they are, where so many
   * pixels are a metre, and from straight above a hit is seen in spite of the
   * wall that it is on.
   */
  fit(pixelsPerMetre: number, isFlat: boolean): void {
    this.route.dashScale = pixelsPerMetre;
    this.hit.depthTest = !isFlat;
  }

  dispose(): void {
    for (const material of Object.values(this).flat() as Material[]) {
      if (material instanceof PointsMaterial) {
        material.map?.dispose();
      }
      material.dispose();
    }
  }
}

/** A mark that is as large from near and from far. */
const SPOT = { sizeAttenuation: false, transparent: true, depthWrite: false };

/**
 * A hit, as a dot. It may be a little inside what it is on, by the noise of
 * the range, so its depth is that of a place 6 cm nearer to the camera.
 */
function hitMaterial(): PointsMaterial {
  const material = new PointsMaterial({
    ...SPOT,
    size: 4.5,
    map: mark((x, y) => 1 - Math.hypot(x, y)),
  });
  material.onBeforeCompile = (shader) => {
    shader.vertexShader = shader.vertexShader.replace(
      "#include <project_vertex>",
      `#include <project_vertex>
      vec4 nearer = projectionMatrix * (mvPosition + vec4(0.0, 0.0, 0.06, 0.0));
      gl_Position.z = nearer.z / nearer.w * gl_Position.w;`,
    );
  };
  return material;
}
