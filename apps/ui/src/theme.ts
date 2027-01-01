import { useLayoutEffect, useState } from "react";

export type Theme = "light" | "dark";

/** The theme, which starts as the system's, and the way to the other one. */
export function useTheme(): [Theme, () => void] {
  const [theme, setTheme] = useState<Theme>(() =>
    matchMedia("(prefers-color-scheme: light)").matches ? "light" : "dark",
  );
  // Before the first picture, or the other theme would flash up.
  useLayoutEffect(() => {
    document.documentElement.dataset.theme = theme;
  }, [theme]);
  return [theme, () => setTheme(theme === "light" ? "dark" : "light")];
}
