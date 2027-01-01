import type { PerspectiveCamera } from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { FURTHEST } from "./scene";

/** Lets the person turn, move and zoom the camera with the mouse. */
export function orbit(camera: PerspectiveCamera, place: HTMLElement): OrbitControls {
  const controls = new OrbitControls(camera, place);
  // The camera stays above the floor: what it looks at moves along the floor
  // alone, and it never goes down to the height of that.
  controls.screenSpacePanning = false;
  controls.maxPolarAngle = Math.PI / 2 - 0.02;
  controls.minDistance = 1;
  controls.maxDistance = FURTHEST;
  return controls;
}
