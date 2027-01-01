import { Color, Mesh, PlaneGeometry, ShaderMaterial, Uniform } from "three";

/**
 * Lines on the floor at each whole metre, as far as one can see.
 *
 * They are one pixel wide at any distance. Where they would come closer than
 * a few pixels they fade away, and those at every 10 and every 100 m stay. So
 * a large world has its grid too, and far away it is no grey haze. The floor
 * is one large square, and the graphics card works out for each pixel how far
 * it is from a line.
 */
export class Grid extends Mesh<PlaneGeometry, ShaderMaterial> {
  constructor(material: ShaderMaterial) {
    super(new PlaneGeometry(2, 2), material);
    this.frustumCulled = false;
    // Everything else on the floor is drawn over it.
    this.renderOrder = -1;
  }

  /** Lies under what the camera looks at, and reaches as far as it sees. */
  lieUnder(x: number, y: number, reach: number): void {
    this.position.set(x, y, 0);
    this.scale.setScalar(reach);
  }
}

/** What the grid is drawn with. Its colour is the uniform `colour`. */
export function gridMaterial(): ShaderMaterial {
  return new ShaderMaterial({
    uniforms: { colour: new Uniform(new Color()) },
    transparent: true,
    depthWrite: false,
    vertexShader: `
      varying highp vec2 place;
      void main() {
        vec4 world = modelMatrix * vec4(position, 1.0);
        place = world.xy;
        gl_Position = projectionMatrix * viewMatrix * world;
      }`,
    fragmentShader: `
      varying highp vec2 place;
      uniform vec3 colour;
      float lines(float apart) {
        highp vec2 at = place / apart;
        // How much of a cell a pixel covers, and how many pixels it is off.
        vec2 pixel = fwidth(at);
        vec2 off = abs(fract(at - 0.5) - 0.5) / pixel;
        vec2 line = clamp(1.25 - off, 0.0, 1.0) * (1.0 - smoothstep(0.06, 0.2, pixel));
        return max(line.x, line.y);
      }
      void main() {
        gl_FragColor = vec4(colour, max(lines(1.0), max(lines(10.0), lines(100.0))));
        #include <colorspace_fragment>
      }`,
  });
}
