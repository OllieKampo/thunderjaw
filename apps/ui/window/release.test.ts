import { spawn } from "node:child_process";
import { setTimeout as sleep } from "node:timers/promises";
import { expect, test } from "vitest";
import { built, freePort } from "./driver";

test("the app that people start opens, and listens on no port", async () => {
  const port = String(await freePort());
  // The port is where the test's driver would listen, if it were in there.
  const app = spawn(built("thunderjaw-app", "release"), {
    env: { ...process.env, TAURI_WEBDRIVER_PORT: port },
    stdio: "inherit",
  });
  try {
    // It ends at once if it cannot open its window.
    await sleep(5_000);
    expect(app.exitCode).toBeNull();
    expect(app.signalCode).toBeNull();
    await expect(fetch(`http://127.0.0.1:${port}/status`)).rejects.toThrow();
  } finally {
    app.kill();
  }
});
