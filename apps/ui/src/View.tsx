import {
  type ReactNode,
  type Ref,
  useEffect,
  useImperativeHandle,
  useRef,
  useState,
} from "react";
import { type Vector3, WebGLRenderer } from "three";
import { AXES } from "./axes";
import { Camera, type Edge, type Look, type Spot, type Way } from "./camera";
import { Choice } from "./parts";
import { boundsOf, type Layers, WorldScene } from "./scene";
import { useSession, type Watched } from "./session";
import { formatPose } from "./text";
import type { Theme } from "./theme";

interface PictureProps {
  session: Watched;
  theme: Theme;
  layers: Layers;
}

interface Props extends PictureProps {
  /** Which robot is selected, by its place in the list. */
  selected: number;
  /** From where the world is seen at first, if not from the top. */
  from?: Stand | undefined;
  /** Gives from where it is seen now. */
  ref?: Ref<() => Stand> | undefined;
}

/** How somebody looks at a world, and where their camera is. */
export interface Stand {
  look: Look;
  /** None without a camera. */
  spot: Spot | undefined;
}

const WAYS: [Way, string, string][] = [
  ["top", "Top", "The whole world"],
  ["follow", "Follow", "The selected robot in the middle"],
  ["free", "Free", "Where the mouse takes you"],
];

/** What is drawn of a world, and from where. */
interface Drawn {
  theme: Theme;
  layers: Layers;
  selected: number;
  look: Look;
  /** What stays free round the world, if other than usual. It never changes. */
  edge?: Edge;
  /** Where the camera is at first. It never changes either. */
  spot?: Spot | undefined;
}

/**
 * Draws a world into the element that this gives a place for. It is drawn
 * outside React, and only when it changed. Gives why it can't be, if so.
 */
function useDrawing(
  session: Watched,
  { theme, layers, selected, look, edge, spot }: Drawn,
  moved: () => void,
) {
  const place = useRef<HTMLDivElement>(null);
  const drawing = useRef<Drawing>(null);
  const [problem, setProblem] = useState<string>();
  const tell = useRef(moved);
  tell.current = moved;

  useEffect(() => {
    if (!place.current) {
      return;
    }
    try {
      drawing.current = new Drawing(place.current, session, () => tell.current(), edge);
    } catch (reason) {
      // Without WebGL there is nothing to draw with. The rest works.
      setProblem(reason instanceof Error ? reason.message : String(reason));
      return;
    }
    return () => {
      drawing.current?.dispose();
      drawing.current = null;
    };
  }, [session, edge]);

  // biome-ignore lint/correctness/useExhaustiveDependencies: the theme sets the page's colours, which are read here, and a session has its own drawing
  useEffect(() => drawing.current?.take(), [theme, session]);
  // biome-ignore lint/correctness/useExhaustiveDependencies: a session has its own drawing
  useEffect(() => drawing.current?.show(layers), [layers, session]);
  // biome-ignore lint/correctness/useExhaustiveDependencies: a session has its own drawing
  useEffect(() => drawing.current?.select(selected), [selected, session]);
  // biome-ignore lint/correctness/useExhaustiveDependencies: a session has its own drawing
  useEffect(() => drawing.current?.look(look), [look, session]);
  // It comes last, for the way to look would move the camera.
  useEffect(() => {
    if (spot) {
      drawing.current?.stand(spot);
    }
  }, [spot]);
  return { place, problem, drawing };
}

const ABOVE: Look = { flat: true, way: "top" };
/** Nothing lies over a picture. */
const NARROW: Edge = { x: 10, y: 10 };

/** The world of a preview from above, which nobody moves. */
export function Picture({ session, theme, layers }: PictureProps) {
  const drawn = { theme, layers, selected: 0, look: ABOVE, edge: NARROW };
  const { place } = useDrawing(session, drawn, () => {});
  return (
    <div className="picture" ref={place} role="img" aria-label="The world from above" />
  );
}

/** The world in 2D or 3D. */
export function View({ session, theme, layers, selected, from, ref }: Props) {
  const [first] = useState(from);
  const [look, setLook] = useState(first?.look ?? ABOVE);
  const refused = useSession(session, ({ refused }) => refused);
  // Another world is seen whole at first.
  const openings = useSession(session, ({ openings }) => openings);
  const [seen, see] = useState(openings);
  if (seen !== openings) {
    see(openings);
    setLook({ ...look, way: "top" });
  }
  const isPast = useSession(session, ({ stage }) => Boolean(stage?.recording));
  const drawn = { theme, layers, selected, look, spot: first?.spot };
  const { place, problem, drawing } = useDrawing(session, drawn, () =>
    // Who moves the camera wants it to stay there.
    setLook((look) => (look.way === "top" ? { ...look, way: "free" } : look)),
  );
  useImperativeHandle(ref, () => () => ({ look, spot: drawing.current?.spot }), [
    look,
    drawing,
  ]);

  return (
    <main className="view" ref={place} aria-label="World">
      {AXES.map(([letter]) => (
        <span className="letter" key={letter} aria-hidden="true" hidden>
          {letter}
        </span>
      ))}
      {refused ? (
        <Instead>
          <p>This can't be played.</p>
          <pre>{refused}</pre>
        </Instead>
      ) : problem ? (
        <Instead>
          <p>
            The world can't be drawn, because this computer's web view has no WebGL. A
            newer graphics driver may bring it. The run goes on all the same.
          </p>
          <p>{problem}</p>
        </Instead>
      ) : (
        <>
          <div className="over looks">
            <Choice
              label="Dimensions"
              options={[
                [true, "2D", "From straight above"],
                [false, "3D", "In space"],
              ]}
              chosen={look.flat}
              choose={(flat) => setLook({ ...look, flat })}
            />
            <Choice
              label="Camera"
              options={WAYS}
              chosen={look.way}
              choose={(way) => setLook({ ...look, way })}
            />
          </div>
          <Pose session={session} robot={selected} />
          <Legend layers={layers} isPast={isPast} />
        </>
      )}
    </main>
  );
}

/**
 * What the dashed line is: the way that the script would take a robot, or the
 * one that it took, which is then known.
 */
export function nameOfRoute(isPast: boolean): string {
  return isPast ? "Path to come" : "Scripted route";
}

/** What is there in place of the world. */
function Instead({ children }: { children: ReactNode }) {
  return (
    <div className="without" role="alert">
      {children}
    </div>
  );
}

/** Where the selected robot is. */
function Pose({ session, robot }: { session: Watched; robot: number }) {
  const name = useSession(session, ({ stage }) => stage?.robots[robot]?.name);
  const pose = useSession(session, ({ frame }) => {
    const moving = frame?.robots[robot];
    return moving && formatPose(moving);
  });
  return (
    pose && (
      <output className="over pose">
        {name} · {pose}
      </output>
    )
  );
}

function Legend({ layers, isPast }: { layers: Layers; isPast: boolean }) {
  return (
    <div className="over legend">
      {layers.driven && (
        <span>
          <i className="key" /> Driven path
        </span>
      )}
      {layers.route && (
        <span>
          <i className="key route" /> {nameOfRoute(isPast)}
        </span>
      )}
      {layers.rays && (
        <span>
          <i className="key hits" /> Lidar hits
        </span>
      )}
    </div>
  );
}

/** What draws the world into one element of the page. */
class Drawing {
  #place: HTMLElement;
  #letters: HTMLElement[];
  #world = new WorldScene();
  #renderer: WebGLRenderer;
  #camera: Camera;
  #size: ResizeObserver;
  #stop: () => void;
  #session: Watched;
  #stage: Watched["stage"];
  #selected = 0;
  #areAxesShown = true;
  #due = false;

  constructor(place: HTMLElement, session: Watched, moved: () => void, edge?: Edge) {
    this.#renderer = new WebGLRenderer({ antialias: true });
    this.#place = place;
    this.#session = session;
    this.#letters = [...place.querySelectorAll<HTMLElement>(".letter")];
    // More than twice as fine is not seen, and costs as much again.
    this.#renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    place.prepend(this.#renderer.domElement);
    this.#camera = new Camera(
      this.#renderer.domElement,
      () => {
        moved();
        this.#ask();
      },
      edge,
    );
    this.#size = new ResizeObserver(() => this.#resize());
    this.#size.observe(place);
    this.#stop = session.subscribe(() => {
      this.#follow();
      this.#draw();
    });
    this.#follow();
    this.#resize();
  }

  /** Takes the colours of the page. */
  take(): void {
    const style = getComputedStyle(document.documentElement);
    const colour = (name: string) => style.getPropertyValue(`--${name}`).trim();
    this.#world.take({
      background: colour("background"),
      panel: colour("panel"),
      text: colour("text"),
      muted: colour("muted"),
      line: colour("line"),
      cyan: colour("cyan"),
    });
    this.#ask();
  }

  show(layers: Layers): void {
    this.#world.layers = layers;
    this.#areAxesShown = layers.axes;
    this.#ask();
  }

  select(robot: number): void {
    this.#selected = robot;
    this.#world.select(robot);
    this.#aim();
    this.#ask();
  }

  look(look: Look): void {
    this.#camera.look = look;
    this.#ask();
  }

  get spot(): Spot {
    return this.#camera.spot;
  }

  /** Looks at the world from there. */
  stand(spot: Spot): void {
    this.#camera.spot = spot;
    this.#ask();
  }

  dispose(): void {
    this.#stop();
    this.#size.disconnect();
    this.#camera.dispose();
    this.#world.dispose();
    this.#renderer.dispose();
    // A web view has room for some 16 of these, and takes back the oldest, which
    // is that of World. Each recording that is opened has a new one.
    this.#renderer.forceContextLoss();
    this.#renderer.domElement.remove();
  }

  /** Takes what is new in the session. */
  #follow(): void {
    const { stage, frame } = this.#session;
    if (stage && stage !== this.#stage) {
      this.#stage = stage;
      this.#world.build(stage);
      this.#camera.bounds = boundsOf(stage);
    }
    if (frame) {
      this.#world.show(frame);
      this.#aim();
    }
  }

  #aim(): void {
    const robot = this.#world.robot(this.#selected);
    if (robot) {
      this.#camera.robot = robot;
    }
  }

  #resize(): void {
    const { clientWidth: width, clientHeight: height } = this.#place;
    if (width > 0 && height > 0) {
      this.#renderer.setSize(width, height);
      this.#camera.resize(width, height);
      // At once, for a canvas is empty after it changed its size.
      this.#draw();
    }
  }

  /** Draws when the screen is next drawn, once however often it is asked. */
  #ask(): void {
    if (!this.#due) {
      this.#due = true;
      requestAnimationFrame(() => {
        const due = this.#due;
        this.#due = false;
        // A frame that waits is shown in this same moment, and drawn then.
        if (due && !this.#session.waiting) {
          this.#draw();
        }
      });
    }
  }

  #draw(): void {
    this.#due = false;
    this.#world.fit(this.#camera);
    this.#renderer.render(this.#world.scene, this.#camera.now);
    const middle = this.#onScreen(this.#world.letter(AXES[0][1].clone().setScalar(0)));
    for (const [index, [, way]] of AXES.entries()) {
      const letter = this.#letters[index];
      if (letter) {
        const end = this.#onScreen(this.#world.letter(way));
        const [x, y] = [end.x - middle.x, end.y - middle.y];
        const long = Math.hypot(x, y);
        // An axis that points at the camera is not seen, and has no letter.
        letter.hidden = !this.#areAxesShown || long < 4 || Math.abs(end.z) > 1;
        const beyond = 1 + 9 / long;
        letter.style.transform = `translate(${middle.x + beyond * x}px, ${middle.y + beyond * y}px) translate(-50%, -50%)`;
      }
    }
  }

  /** Where a place is drawn, in pixels from the corner at the top left. */
  #onScreen(place: Vector3): Vector3 {
    const at = place.project(this.#camera.now);
    at.x = ((1 + at.x) / 2) * this.#place.clientWidth;
    at.y = ((1 - at.y) / 2) * this.#place.clientHeight;
    return at;
  }
}
