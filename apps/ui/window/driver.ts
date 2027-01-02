/**
 * Starts the app and works its window as a person would.
 *
 * The app answers WebDriver (https://www.w3.org/TR/webdriver2/) by itself if
 * it was built with its feature `driver`, and is told a port. This speaks the
 * few words of it that are needed. It is the same on every system.
 */
import { type ChildProcess, execFileSync, spawn } from "node:child_process";
import { existsSync, mkdtempSync, rmSync } from "node:fs";
import { createServer } from "node:net";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { setTimeout as sleep } from "node:timers/promises";

/**
 * The app or the runner as Cargo built it, for the test or as people start
 * it. Cargo says where, for a person can have it build in another folder, and
 * an old build in the usual one would be tested in place of the new.
 */
export function built(
  name: "thunderjaw-app" | "thunderjaw-run",
  profile: "debug" | "release",
): string {
  const asked = ["metadata", "--format-version=1", "--no-deps"];
  const answer = execFileSync("cargo", asked, { cwd: import.meta.dirname });
  const folder = JSON.parse(answer.toString()).target_directory as string;
  const program = process.platform === "win32" ? `${name}.exe` : name;
  const path = join(folder, profile, program);
  if (!existsSync(path)) {
    throw new Error(`there is no ${path}; \`just check-app\` builds it`);
  }
  return path;
}

/** How long anything may take to come, in milliseconds. */
const PATIENCE = 30_000;

/** By which WebDriver names an element in its answers. */
const ELEMENT = "element-6066-11e4-a52e-4f735466cecf";

/** What WebDriver calls these keys. */
const KEYS = {
  ArrowLeft: "\uE012",
  ArrowUp: "\uE013",
  ArrowRight: "\uE014",
  ArrowDown: "\uE015",
  Shift: "\uE008",
  Home: "\uE011",
  End: "\uE010",
  Space: "\uE00D",
};

/**
 * What fits this and is in the view that is shown. World and Replay have the
 * same buttons, and the one that is not shown is there as well.
 */
const shown = (selector: string) => `:is(${selector}):not([hidden], [hidden] *)`;

export class Driver {
  #app: ChildProcess;
  #address: string;
  #session = "";
  /** What the app printed, for when something goes wrong. */
  log = "";

  private constructor(app: ChildProcess, port: number) {
    this.#app = app;
    this.#address = `http://127.0.0.1:${port}`;
    const keep = (text: Buffer) => {
      this.log += text;
    };
    app.stdout?.on("data", keep);
    app.stderr?.on("data", keep);
  }

  /**
   * Opens the window, with the scenario in this file if one is given, and with
   * more in its environment.
   */
  static async start(
    file?: string,
    environment: Record<string, string> = {},
  ): Promise<Driver> {
    const port = await freePort();
    // Nothing of a test is left among a person's own.
    const data = mkdtempSync(join(tmpdir(), "thunderjaw-"));
    const app = spawn(built("thunderjaw-app", "debug"), file ? [file] : [], {
      env: {
        ...process.env,
        THUNDERJAW_DATA: data,
        ...environment,
        TAURI_WEBDRIVER_PORT: String(port),
      },
    });
    app.once("exit", () => rmSync(data, { recursive: true, force: true }));
    const driver = new Driver(app, port);
    try {
      await driver.until("the app answers", () => driver.#ask("GET", "/status"));
      // A script that runs while the page is loaded never answers, and the app
      // runs one to start a session. Each is given up soon, and not after the
      // 30 s of the standard, and asked again.
      const session = await driver.until("it starts a session", () =>
        driver.#ask("POST", "/session", { capabilities: {} }, 3_000),
      );
      driver.#session = `/session/${(session as { sessionId: string }).sessionId}`;
      await driver.#ask("POST", `${driver.#session}/timeouts`, { script: 2_000 });
      await driver.until("there is something in the window", () =>
        driver.page<boolean>("return document.getElementById('app')?.hasChildNodes()"),
      );
    } catch (problem) {
      await driver.stop();
      throw problem;
    }
    return driver;
  }

  /** Ends the app, whatever it does. */
  async stop(): Promise<void> {
    if (!this.#isGone()) {
      const gone = new Promise((done) => this.#app.once("exit", done));
      this.#app.kill();
      await gone;
    }
  }

  /** Closes the window as a person does, and waits until the app has ended. */
  async close(): Promise<void> {
    // The app may be gone before it answers.
    await this.#ask("DELETE", `${this.#session}/window`).catch(() => {});
    for (const end = Date.now() + PATIENCE; !this.#isGone(); await sleep(50)) {
      if (Date.now() > end) {
        throw new Error("the app goes on without its window");
      }
    }
  }

  #isGone(): boolean {
    return this.#app.exitCode !== null || this.#app.signalCode !== null;
  }

  /** Runs the body of a function in the page, and gives what it returns. */
  async page<T>(script: string, ...args: unknown[]): Promise<T> {
    const asked = { script, args };
    return (await this.#ask("POST", `${this.#session}/execute/sync`, asked)) as T;
  }

  /** The text of the first element that fits and is shown. */
  async text(selector: string): Promise<string> {
    const script = "return document.querySelector(arguments[0])?.textContent ?? ''";
    return this.page(script, shown(selector));
  }

  /** Presses the button with this label, with the mouse, once it is there. */
  async press(label: string): Promise<void> {
    const value = shown(`button[aria-label="${label}"]`);
    const asked = { using: "css selector", value };
    const found = await this.until(`there is a button ${label}`, () =>
      this.#ask("POST", `${this.#session}/element`, asked),
    );
    const element = (found as Record<string, string>)[ELEMENT];
    await this.#ask("POST", `${this.#session}/element/${element}/click`, {});
  }

  /**
   * Presses this button twice at once. What of that is a double press is for
   * the browser to say, and no driver can, so the page is told.
   */
  async pressTwice(label: string): Promise<void> {
    await this.press(label);
    await this.page(
      `document.querySelector(\`button[aria-label="\${arguments[0]}"]\`)
         .dispatchEvent(new MouseEvent("dblclick", { bubbles: true }));`,
      label,
    );
  }

  /**
   * Picks what says this from the list with this label. The list opens outside
   * the page, where no driver can press anything, so the page is told.
   */
  async pick(label: string, says: string): Promise<void> {
    await this.page(
      `const list = document.querySelector(\`select[aria-label="\${arguments[0]}"]\`);
       list.selectedIndex = [...list.options].findIndex(
         (option) => option.textContent === arguments[1]);
       list.dispatchEvent(new Event("change", { bubbles: true }));`,
      label,
      says,
    );
  }

  /** Moves the slider with this label. No driver can, so the page is told. */
  async put(label: string, value: string): Promise<void> {
    await this.page(
      `const slider = document.querySelector(\`input[aria-label="\${arguments[0]}"]\`);
       const { prototype } = HTMLInputElement;
       Object.getOwnPropertyDescriptor(prototype, "value").set.call(slider, arguments[1]);
       for (const what of ["input", "change"]) {
         slider.dispatchEvent(new Event(what, { bubbles: true }));
       }`,
      label,
      value,
    );
  }

  /** Presses this with the mouse, so far along it: from 0 at its left to 1. */
  async pressAt(selector: string, part: number): Promise<void> {
    const [x, y] = await this.page<[number, number]>(
      `const { left, top, width, height } =
         document.querySelector(arguments[0]).getBoundingClientRect();
       return [left + arguments[1] * width, top + height / 2].map(Math.round);`,
      shown(selector),
      part,
    );
    const actions = [
      { type: "pointerMove", x, y },
      { type: "pointerDown", button: 0 },
      { type: "pointerUp", button: 0 },
    ];
    const mouse = { type: "pointer", id: "mouse", actions };
    await this.#ask("POST", `${this.#session}/actions`, { actions: [mouse] });
  }

  /** Presses a key down, and holds it until it is let go. */
  hold(key: keyof typeof KEYS): Promise<void> {
    return this.#key("keyDown", key);
  }

  letGo(key: keyof typeof KEYS): Promise<void> {
    return this.#key("keyUp", key);
  }

  async #key(type: "keyDown" | "keyUp", key: keyof typeof KEYS): Promise<void> {
    const actions = [{ type, value: KEYS[key] }];
    const keyboard = { type: "key", id: "keyboard", actions };
    await this.#ask("POST", `${this.#session}/actions`, { actions: [keyboard] });
  }

  /** A picture of what the window shows, as a PNG. */
  async picture(): Promise<Buffer> {
    const picture = await this.#ask("GET", `${this.#session}/screenshot`);
    return Buffer.from(picture as string, "base64");
  }

  /** Waits until `check` gives something that counts as true, and gives it. */
  async until<T>(what: string, check: () => Promise<T>): Promise<T> {
    const end = Date.now() + PATIENCE;
    let last: unknown;
    while (Date.now() < end) {
      if (this.#isGone()) {
        throw new Error(`the app ended before ${what}. It printed:\n${this.log}`);
      }
      try {
        const answer = await check();
        if (answer) {
          return answer;
        }
      } catch (problem) {
        last = problem;
      }
      await sleep(50);
    }
    throw new Error(
      `waited ${PATIENCE / 1000} s until ${what}. Last problem: ${last}. The app printed:\n${this.log}`,
    );
  }

  async #ask(
    method: string,
    path: string,
    body?: unknown,
    patience = PATIENCE,
  ): Promise<unknown> {
    const answer = await fetch(this.#address + path, {
      method,
      headers: { "content-type": "application/json" },
      body: body === undefined ? undefined : JSON.stringify(body),
      signal: AbortSignal.timeout(patience),
    });
    const { value } = (await answer.json()) as { value: unknown };
    if (!answer.ok) {
      throw new Error(`${method} ${path}: ${JSON.stringify(value)}`);
    }
    return value ?? true;
  }
}

/** A port that nothing listens on. */
export function freePort(): Promise<number> {
  return new Promise((done, fail) => {
    const server = createServer();
    server.once("error", fail);
    server.listen(0, "127.0.0.1", () => {
      const address = server.address();
      const port = typeof address === "object" && address ? address.port : 0;
      server.close(() => done(port));
    });
  });
}
