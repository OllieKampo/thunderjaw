import { readFileSync } from "node:fs";
import react from "@vitejs/plugin-react";
import { defineConfig } from "vitest/config";

// The release's number has one home, the workspace's manifest.
const manifest = readFileSync(new URL("../../Cargo.toml", import.meta.url), "utf8");
const release = /^version = "(.+)"$/m.exec(manifest)?.[1];
if (!release) {
  throw new Error('Cargo.toml has no line `version = "..."` to take the release from');
}

export default defineConfig({
  plugins: [react()],
  define: { __RELEASE__: JSON.stringify(release) },
  // The oldest web views that Tauri runs in and that have WebGL 2.
  build: { target: ["es2022", "safari16"], chunkSizeWarningLimit: 1500 },
  test: {
    projects: [
      { extends: true, test: { name: "unit", include: ["src/**/*.test.{ts,tsx}"] } },
      // Needs the built app, so it runs by itself: see ../AGENTS.md.
      {
        extends: true,
        test: { name: "window", include: ["window/**/*.test.ts"], testTimeout: 60_000 },
      },
    ],
  },
});
