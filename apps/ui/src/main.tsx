import "@fontsource-variable/instrument-sans";
import "@fontsource-variable/jetbrains-mono";
import "@fontsource/barlow-condensed/latin-700.css";
import "./palette.css";
import "./shell.css";
import { StrictMode } from "react";
import { createRoot } from "react-dom/client";
import { Shell } from "./Shell";
import { Session } from "./session";
import { tauri } from "./tauri";

const place = document.getElementById("app");
if (!place) {
  throw new Error("index.html has no element with the id `app`");
}
const session = new Session(tauri);
createRoot(place).render(
  <StrictMode>
    <Shell session={session} />
  </StrictMode>,
);
void session.start();
