// @vitest-environment happy-dom
import { afterEach, beforeEach, expect, test } from "vitest";
import { Keys } from "./keys";
import { type Command, Session } from "./session";
import type { Driver, Looks } from "./stage";
import { storedStage } from "./stored";

let told: Command[];
/** Until when Rust is busy with something else. */
let slow: Promise<void> | undefined;
let session: Session;
let send: (message: Looks | ArrayBuffer) => void;
let stop: () => void;

/** Rust says who drives each of the robots. */
const drive = (...drivers: Driver[]) => {
  const stage = storedStage();
  stage.robots.forEach((robot, at) => {
    robot.driver = drivers[at] ?? "script";
  });
  send({ again: stage });
};
const key = (type: string, key: string, more: KeyboardEventInit = {}) => {
  const event = new KeyboardEvent(type, {
    key,
    bubbles: true,
    cancelable: true,
    ...more,
  });
  (document.activeElement ?? document.body).dispatchEvent(event);
  return event;
};
const hold = (name: string, more?: KeyboardEventInit) => key("keydown", name, more);
const release = (name: string) => key("keyup", name);
/** What was told since this was last asked: each robot with its velocity. */
const orders = async () => {
  // This goes the same way, after all of them.
  await session.keep();
  return told.splice(0).map((command) => {
    if (!("robot" in command)) {
      return command;
    }
    const { robot, action } = command.robot;
    return action === "stop"
      ? [robot, "stop"]
      : [robot, action.velocity.forward, action.velocity.turn];
  });
};

beforeEach(async () => {
  told = [];
  slow = undefined;
  session = new Session({
    async open(message) {
      send = message;
      message({ stage: storedStage() });
    },
    async drawn() {},
    async tell(command) {
      await slow;
      told.push(command);
    },
    async handOver() {},
    async change() {},
    async startAgain() {},
    async plot() {},
    async compare() {},
    async keep() {},
  });
  await session.start();
  stop = new Keys(session, 0).listen(window);
});

afterEach(() => {
  stop();
  document.body.replaceChildren();
});

test("the arrows drive a robot that the person has, and no other", async () => {
  hold("ArrowUp");
  release("ArrowUp");
  expect(await orders()).toEqual([]);

  drive("person");
  expect(hold("ArrowUp").defaultPrevented).toBe(true);
  hold("ArrowUp", { repeat: true });
  hold("ArrowLeft");
  release("ArrowUp");
  release("ArrowLeft");
  expect(await orders()).toEqual([
    [0, 0.5, 0],
    [0, 0.5, 1],
    [0, 0, 1],
    [0, "stop"],
  ]);
  hold("ArrowDown");
  hold("ArrowRight");
  hold("ArrowLeft");
  expect(await orders()).toEqual([
    [0, -0.5, 0],
    [0, -0.5, -1],
    [0, -0.5, 0],
  ]);
});

test("with Shift it goes as fast as it can", async () => {
  drive("person");
  hold("Shift");
  expect(await orders()).toEqual([]);
  hold("ArrowUp");
  release("Shift");
  hold("Shift");
  expect(await orders()).toEqual([
    [0, 1, 0],
    [0, 0.5, 0],
    [0, 1, 0],
  ]);
});

test("what has the focus and uses the arrows itself keeps them", async () => {
  drive("person");
  for (const [name, type, drives] of [
    ["input", "range", false],
    ["input", "text", false],
    ["select", "", false],
    ["input", "checkbox", true],
    ["button", "button", true],
  ] as const) {
    const element = document.body.appendChild(document.createElement(name));
    if (type) {
      element.setAttribute("type", type);
    }
    element.focus();
    expect(document.activeElement).toBe(element);
    expect(hold("ArrowUp").defaultPrevented, `${name} ${type}`).toBe(drives);
    release("ArrowUp");
    expect((await orders()).length, `${name} ${type}`).toBe(drives ? 2 : 0);
  }
});

test("a shortcut of the system is no order", async () => {
  drive("person");
  hold("ArrowUp", { ctrlKey: true });
  hold("ArrowLeft", { altKey: true });
  hold("ArrowDown", { metaKey: true });
  hold("a");
  expect(await orders()).toEqual([]);
});

test("a key that comes up in a slider, or unseen, leaves no robot on its way", async () => {
  drive("person");
  hold("ArrowUp");
  const slider = document.body.appendChild(document.createElement("input"));
  slider.type = "range";
  slider.focus();
  release("ArrowUp");
  expect(await orders()).toEqual([
    [0, 0.5, 0],
    [0, "stop"],
  ]);
  slider.blur();
  hold("ArrowUp");
  window.dispatchEvent(new Event("blur"));
  expect(await orders()).toEqual([
    [0, 0.5, 0],
    [0, "stop"],
  ]);
});

test("another robot is another one's keys, and the first stops", async () => {
  drive("person", "person");
  hold("ArrowUp");
  stop();
  stop = new Keys(session, 1).listen(window);
  hold("ArrowLeft");
  hold("ArrowUp");
  // It is a car, which cannot turn where it stands.
  expect(await orders()).toEqual([
    [0, 0.5, 0],
    [0, "stop"],
    [1, "stop"],
    [1, 0.5, 0.684],
  ]);
});

test("a key that is still held counts again after a new start", async () => {
  drive("person");
  hold("ArrowUp");
  await session.startAgain();
  hold("ArrowUp", { repeat: true });
  hold("ArrowUp", { repeat: true });
  expect(await orders()).toEqual([
    [0, 0.5, 0],
    [0, 0.5, 0],
  ]);
});

test("a key that is held already drives the robot that the person gets", async () => {
  hold("ArrowUp");
  drive("person");
  expect(await orders()).toEqual([[0, 0.5, 0]]);
  drive("script");
  hold("ArrowUp", { repeat: true });
  expect(await orders()).toEqual([]);
  drive("person");
  expect(await orders()).toEqual([[0, 0.5, 0]]);
});

test("keys that are held are another order once the robot can go faster", async () => {
  drive("person");
  hold("ArrowUp");
  const stage = storedStage();
  for (const robot of stage.robots) {
    robot.driver = "person";
    const velocity = { forward: 0.8, sideways: 0, up: 0, turn: 0 };
    robot.keys = robot.keys.map((ways) =>
      ways.map((way) => way.map(() => ({ velocity }))),
    );
  }
  send({ again: stage });
  send({ again: stage });
  expect(await orders()).toEqual([
    [0, 0.5, 0],
    [0, 0.8, 0],
  ]);
});

test("an order waits for the one before it, which may take longer", async () => {
  drive("person");
  let isDone = () => {};
  slow = new Promise((done) => {
    isDone = done;
  });
  hold("ArrowUp");
  await Promise.resolve();
  slow = undefined;
  release("ArrowUp");
  setTimeout(isDone, 20);
  expect(await orders()).toEqual([
    [0, 0.5, 0],
    [0, "stop"],
  ]);
});
