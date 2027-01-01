// @vitest-environment happy-dom
import { type Fog, MathUtils } from "three";
import { expect, test } from "vitest";
import { orbit } from "./orbit";
import { WorldScene } from "./scene";

/** The world, and its camera under the controls of a view 800 pixels high. */
function controlled() {
  const world = new WorldScene();
  const place = document.createElement("canvas");
  Object.defineProperty(place, "clientHeight", { value: 800 });
  const controls = orbit(world.camera, place);
  controls.listenToKeyEvents(place);
  return { world, place, controls };
}

test("nothing that the camera looks at is lost in the fog, however far it goes", () => {
  const { world, place, controls } = controlled();
  for (let turn = 0; turn < 200; turn++) {
    place.dispatchEvent(new WheelEvent("wheel", { deltaY: 100 }));
  }
  const away = world.camera.position.distanceTo(controls.target);
  expect(away).toBeGreaterThan(15);
  const fog = world.scene.fog as Fog;
  // As three.js works the fog out, from 0 for clear to 1 for hidden.
  expect(MathUtils.smoothstep(away, fog.near, fog.far)).toBeLessThan(0.25);
});

test("the camera stays above the floor, wherever it is moved", () => {
  for (const code of ["ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight"]) {
    const { world, place, controls } = controlled();
    for (let press = 0; press < 400; press++) {
      place.dispatchEvent(new KeyboardEvent("keydown", { code }));
    }
    expect(controls.target.length()).toBeGreaterThan(5);
    expect(controls.target.z).toBeCloseTo(0);
    expect(world.camera.position.z).toBeCloseTo(7);
  }
});
