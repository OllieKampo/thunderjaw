# Logo

A hexagon that reads as a jaw closing on a lightning bolt, in the app's [three accent colours](../app.md#colours). Each version is an SVG file. The lettering is stored as shapes, so no font is needed.

| File | What it is | Use it for |
| --- | --- | --- |
| [`banner.svg`](banner.svg) | The symbol beside the name, on a dark card | The top of a README, where the page may be light or dark |
| [`horizontal-on-dark.svg`](horizontal-on-dark.svg), [`horizontal-on-light.svg`](horizontal-on-light.svg) | The symbol beside the name, with no background | A page header, an about window |
| [`stacked-on-dark.svg`](stacked-on-dark.svg), [`stacked-on-light.svg`](stacked-on-light.svg) | The symbol above the name, with no background | A title slide, a splash screen |
| [`symbol-on-dark.svg`](symbol-on-dark.svg), [`symbol-on-light.svg`](symbol-on-light.svg) | The symbol alone | 48 pixels and up, where the name is already near |
| [`symbol-small-on-dark.svg`](symbol-small-on-dark.svg), [`symbol-small-on-light.svg`](symbol-small-on-light.svg) | The symbol with thicker lines and no teeth | 32 pixels and down, such as a browser tab |
| [`symbol-one-colour.svg`](symbol-one-colour.svg) | The symbol in one colour | Print, stamps and anything that allows a single colour |
| [`app-icon.svg`](app-icon.svg) | The symbol on a dark tile with rounded corners | The app's icon |

- `on-dark` and `on-light` name the background a file is drawn for.
- A README takes the banner, not a pair of files switched by theme: GitHub does not always pick the one that matches its own theme.
- `symbol-one-colour.svg` takes the text colour of the page it is written into. Shown as an image, it is black.
