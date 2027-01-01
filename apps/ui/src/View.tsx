import { useEffect, useRef, useState } from "react";
import { WebGLRenderer } from "three";
import type { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { orbit } from "./orbit";
import { AXES, WorldScene } from "./scene";
import type { Session } from "./session";
import type { Theme } from "./theme";

interface Props {
  session: Session;
  theme: Theme;
}

/** The world in 3D. It is drawn outside React, and only when it changed. */
export function View({ session, theme }: Props) {
  const place = useRef<HTMLDivElement>(null);
  const drawing = useRef<Drawing>(null);
  const [problem, setProblem] = useState<string>();

  useEffect(() => {
    if (!place.current) {
      return;
    }
    try {
      drawing.current = new Drawing(place.current, session);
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

  // biome-ignore lint/correctness/useExhaustiveDependencies: the theme sets the page's colours, which are read here
  useEffect(() => drawing.current?.paint(), [theme, session]);

  return (
    <main className="view" ref={place} aria-label="World">
      {problem ? (
        <div className="without" role="alert">
          <p>
            The world can't be drawn, because this computer's web view has no WebGL. A
            newer graphics driver may bring it. The run goes on all the same.
          </p>
          <p>{problem}</p>
        </div>
      ) : (
        AXES.map(([letter]) => (
          <span className="letter" key={letter} aria-hidden="true">
            {letter}
          </span>
        ))
      )}
    </main>
  );
}

/** What draws the world into one element of the page. */
class Drawing {
  #place: HTMLElement;
  #letters: HTMLElement[];
  #world = new WorldScene();
  #renderer: WebGLRenderer;
  #controls: OrbitControls;
  #size: ResizeObserver;
  #stop: () => void;
  #session: Session;
  #due = false;

  constructor(place: HTMLElement, session: Session) {
    this.#renderer = new WebGLRenderer({ antialias: true });
    this.#place = place;
    this.#session = session;
    this.#letters = [...place.querySelectorAll<HTMLElement>(".letter")];
    // More than twice as fine is not seen, and costs as much again.
    this.#renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    place.prepend(this.#renderer.domElement);
    this.#controls = orbit(this.#world.camera, this.#renderer.domElement);
    this.#controls.addEventListener("change", () => this.#ask());
    this.#size = new ResizeObserver(() => this.#resize());
    this.#size.observe(place);
    const take = () => {
      if (session.frame) {
        this.#world.show(session.frame);
      }
    };
    this.#stop = session.subscribe(() => {
      take();
      this.#draw();
    });
    take();
    this.#resize();
  }

  /** Takes the colours of the page. */
  paint(): void {
    const style = getComputedStyle(document.documentElement);
    const colour = (name: string) => style.getPropertyValue(`--${name}`).trim();
    this.#world.paint({
      background: colour("background"),
      text: colour("text"),
      line: colour("line"),
      cyan: colour("cyan"),
      indigo: colour("indigo"),
    });
    this.#ask();
  }

  dispose(): void {
    this.#stop();
    this.#size.disconnect();
    this.#controls.dispose();
    this.#world.dispose();
    this.#renderer.dispose();
    this.#renderer.domElement.remove();
  }

  #resize(): void {
    const { clientWidth: width, clientHeight: height } = this.#place;
    if (width > 0 && height > 0) {
      this.#renderer.setSize(width, height);
      this.#world.resize(width, height);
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
    this.#renderer.render(this.#world.scene, this.#world.camera);
    const { clientWidth: width, clientHeight: height } = this.#place;
    for (const [index, [, way]] of AXES.entries()) {
      const letter = this.#letters[index];
      const at = this.#world.letter(way);
      if (letter) {
        letter.hidden = Math.abs(at.z) > 1;
        const x = ((1 + at.x) / 2) * width;
        const y = ((1 - at.y) / 2) * height;
        letter.style.transform = `translate(${x}px, ${y}px) translate(-50%, -50%)`;
      }
    }
  }
}
