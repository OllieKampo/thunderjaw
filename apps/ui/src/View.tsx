import { type ReactNode, useEffect, useRef, useState } from "react";
import { type Vector3, WebGLRenderer } from "three";
import { AXES } from "./axes";
import { Camera, type Look, type Way } from "./camera";
import { boundsOf, type Layers, WorldScene } from "./scene";
import { type Session, useSession } from "./session";
import { formatPose } from "./text";
import type { Theme } from "./theme";

interface Props {
  session: Session;
  theme: Theme;
  layers: Layers;
  /** Which robot is selected, by its place in the list. */
  selected: number;
}

const WAYS: [Way, string, string][] = [
  ["top", "Top", "The whole world"],
  ["follow", "Follow", "The selected robot in the middle"],
  ["free", "Free", "Where the mouse takes you"],
];

/** The world in 2D or 3D. It is drawn outside React, and only when it changed. */
export function View({ session, theme, layers, selected }: Props) {
  const place = useRef<HTMLDivElement>(null);
  const drawing = useRef<Drawing>(null);
  const [problem, setProblem] = useState<string>();
  const [look, setLook] = useState<Look>({ flat: true, way: "top" });
  const refused = useSession(session, ({ refused }) => refused);

  useEffect(() => {
    if (!place.current) {
      return;
    }
    try {
      drawing.current = new Drawing(place.current, session, () =>
        // Who moves the camera wants it to stay there.
        setLook((look) => (look.way === "top" ? { ...look, way: "free" } : look)),
      );
    } catch (reason) {
      // Without WebGL there is nothing to draw with. The rest works.
      setProblem(reason instanceof Error ? reason.message : String(reason));
      return;
    }
    return () => {
      drawing.current?.dispose();
      drawing.current = null;
    };
  }, [session]);

  // biome-ignore lint/correctness/useExhaustiveDependencies: the theme sets the page's colours, which are read here, and a session has its own drawing
  useEffect(() => drawing.current?.take(), [theme, session]);
  // biome-ignore lint/correctness/useExhaustiveDependencies: a session has its own drawing
  useEffect(() => drawing.current?.show(layers), [layers, session]);
  // biome-ignore lint/correctness/useExhaustiveDependencies: a session has its own drawing
  useEffect(() => drawing.current?.select(selected), [selected, session]);
  // biome-ignore lint/correctness/useExhaustiveDependencies: a session has its own drawing
  useEffect(() => drawing.current?.look(look), [look, session]);

  return (
    <main className="view" ref={place} aria-label="World">
      {AXES.map(([letter]) => (
        <span className="letter" key={letter} aria-hidden="true" hidden>
          {letter}
        </span>
      ))}
      {refused ? (
        <Instead>
          <p>This scenario can't be played.</p>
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
          <Legend layers={layers} />
        </>
      )}
    </main>
  );
}

/** What is there in place of the world. */
function Instead({ children }: { children: ReactNode }) {
  return (
    <div className="without" role="alert">
      {children}
    </div>
  );
}

interface ChoiceProps<T> {
  label: string;
  /** Each with what it says, and what it does. */
  options: [T, string, string][];
  chosen: T;
  choose: (option: T) => void;
}

/** A few buttons, one of which is on. */
function Choice<T>({ label, options, chosen, choose }: ChoiceProps<T>) {
  return (
    <fieldset className="choice" aria-label={label}>
      {options.map(([option, name, what]) => (
        <button
          type="button"
          key={name}
          aria-label={name}
          aria-pressed={option === chosen}
          title={what}
          onClick={() => choose(option)}
        >
          {name}
        </button>
      ))}
    </fieldset>
  );
}

/** Where the selected robot is. */
function Pose({ session, robot }: { session: Session; robot: number }) {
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

function Legend({ layers }: { layers: Layers }) {
  return (
    <div className="over legend">
      {layers.driven && (
        <span>
          <i className="key" /> Driven path
        </span>
      )}
      {layers.route && (
        <span>
          <i className="key route" /> Scripted route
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
  #session: Session;
  #stage: Session["stage"];
  #selected = 0;
  #areAxesShown = true;
  #due = false;

  constructor(place: HTMLElement, session: Session, moved: () => void) {
    this.#renderer = new WebGLRenderer({ antialias: true });
    this.#place = place;
    this.#session = session;
    this.#letters = [...place.querySelectorAll<HTMLElement>(".letter")];
    // More than twice as fine is not seen, and costs as much again.
    this.#renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    place.prepend(this.#renderer.domElement);
    this.#camera = new Camera(this.#renderer.domElement, () => {
      moved();
      this.#ask();
    });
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

  dispose(): void {
    this.#stop();
    this.#size.disconnect();
    this.#camera.dispose();
    this.#world.dispose();
    this.#renderer.dispose();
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
