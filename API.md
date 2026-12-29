# Programming interface

The gear generator is a static site with no server: all the work runs in
WebAssembly in the browser. Programs can use it in two ways:

- **`api.js`**, a JavaScript module that makes gears without the page. Use it
  from a script in Node or Deno, or from your own web page.
- **`window.gears`** on the page itself, for driving the live site from
  browser automation (Playwright, Puppeteer, Selenium) or the console.

Both take the same **options**, described below.

## Options

These are plain objects, with lengths in mm and angles in degrees. Anything
left out takes the page's default (see [`web/defaults.js`](web/defaults.js)).
`null` or `"auto"` means auto, for the options the page has an "auto" toggle
for.

| Option | Default | For | Meaning |
|---|---|---|---|
| `kind` | `"planetary"` | | `"spur"`, `"ring"`, `"planetary"` or `"bevel"` |
| `module` | 2 | all | tooth size: pitch diameter ÷ teeth |
| `pressure_angle` | 20 | all | |
| `helix_angle` | 30 | all | herringbone slant, 0 for straight teeth |
| `height` | auto | all | tooth height (auto: 2 × module) |
| `backlash` | 0.2 | spur, ring, planetary | |
| `clearance` | auto | all | root gap (auto: module ÷ 4) |
| `fillet_radius` | auto | all | root rounding (auto: the largest that fits) |
| `teeth` | 21 | spur, bevel | spur gear teeth, or bevel gear 1's teeth |
| `ring_teeth` | 63 | ring | |
| `teeth2` | 30 | bevel | gear 2 teeth |
| `shaft_angle` | 90 | bevel | |
| `sun_teeth`, `planet_teeth`, `planets` | 21, 21, 4 | planetary | |
| `face_width` | 12 | bevel | tooth length along the cone |
| `width` | 30 | spur, ring, planetary | face width along the axis |
| `bore` | 10 | spur, planetary, bevel | shaft hole (planetary: the sun's; bevel: gear 1's), 0 for none |
| `bore2` | 8 | bevel | gear 2's shaft hole |
| `planet_bore` | 8 | planetary | |
| `rim` | 140 | ring, planetary | ring gear outer diameter |
| `backlash_inner`, `backlash_outer` | 0.2, auto | bevel | set exactly one; giving only `backlash_outer` makes `backlash_inner` auto |
| `hand` | 1 | all | twist direction: `1` / `"counterclockwise"` or `-1` / `"clockwise"` |
| `end_bottom`, `end_top` | auto | spur, ring, planetary | chamfer heights (auto: a 45° slope) |
| `layout` | `"assembled"` | bevel | `"assembled"` or `"print"` |
| `max_deviation` | 0.01 | all | STL surface deviation |
| `ds` | 0.05 | all | STL minimum point spacing |
| `fillet_deviation` | auto | all | STL deviation at the root rounding |
| `step_deviation` | 0.0001 | all | STEP surface deviation |

The page's "?" hover texts describe each option in more detail.

## `api.js`

```js
import * as gears from "https://yahya-tamur.github.io/gears2/api.js"; // Deno, browsers
import * as gears from "gears2";                                       // Node: see below

const stl  = await gears.stl({ kind: "spur", teeth: 30, bore: 8 });  // Uint8Array
const step = await gears.step({ kind: "spur", teeth: 30, bore: 8 }); // string
```

The functions that make or check gears are async and load the WebAssembly on
first use. `options`, `settings` and `parseSettings` return directly.

| Function | Returns |
|---|---|
| `generate(options)` | `{ parts, info }`: one part per gear (planetary: sun, planets, ring; bevel: gear 1, gear 2), each `{ positions: Float32Array` (x, y, z triples) `, indices: Uint32Array` (triangles, counterclockwise from outside) `}`. `info` holds `triangles`, `min_spur_teeth`, `min_ring_teeth`, `spin` (per part: `role`, `teeth`, `center`, `axis`) and `bevel_frames` for a bevel pair. |
| `stl(options, { settings })` | a binary STL of all the parts, as a `Uint8Array`; with `settings: true`, `{ stl, settings }` (see [Gear settings files](#gear-settings-files)) |
| `step(options, { settings })` | a STEP file (exact solids, an assembly of the parts) as a string; with `settings: true`, `{ step, settings }` |
| `settings(options)` | the options as a gear settings file, a string |
| `parseSettings(text)` | the options in a gear settings file, to pass to any of these functions |
| `limits(options)` | the limits other values set, e.g. `{ teeth: [21, null], bore: [null, 33.8] }` (`null`: no limit) |
| `check(options)` | `{ ok, score }`: a fast check without building, `score` 0 when every check passes, otherwise larger the further off. `generate()` has the final word. |
| `options(options)` | the complete options with the defaults filled in |
| `load(wasm?)` | loads the WebAssembly from somewhere else (a URL, bytes or a `WebAssembly.Module`) |
| `DEFAULTS`, `VERSION` | the default options, and the generator's version |

Gear problems (too few teeth, a bore too large, an unknown option, ...)
reject with a `GearError`, whose message is the one the page shows:

```js
try {
  await gears.generate({ kind: "spur", teeth: 5 });
} catch (e) {
  if (e instanceof gears.GearError) console.log(e.message);
  // Spur gears in this gear set need at least 21 teeth (asked for 5).
}
```

The work runs on the calling thread. In a web page, call it from a Worker
so the page stays responsive.

### Gear settings files

A gear settings file is a small text file with everything needed to make the
gear again: the same file as the page's "Save Gear Settings" and "Load Gear
Settings". To get one along with a gear, and to make a gear from one:

```js
const { stl, settings } = await gears.stl({ kind: "spur", teeth: 24 }, { settings: true });
await writeFile("spur_gear.stl", stl);
await writeFile("spur_gear_settings.txt", settings);

const text = await readFile("spur_gear_settings.txt", "utf8");
const same = await gears.stl(gears.parseSettings(text));
const longer = await gears.stl({ ...gears.parseSettings(text), width: 40 });
```

(`readFile` and `writeFile` are Node's, from `node:fs/promises`.)

The file has one `name: value` per line, with the names above, and a
`gears2 version` line. Settings left out take their defaults, and anything
after `#` is ignored. `parseSettings` throws a `GearError` naming the first bad
line, or if the file has no version line or is from an incompatible version.
Versions that differ only in the last number (0.1.0 and 0.1.1) are compatible:
a file makes the same gears in both.

### Node

Node can't import modules over https, so install the package from the site
instead (Node 18 or later; no npm account or build needed):

```bash
npm install https://yahya-tamur.github.io/gears2/gears2-api.tgz
```

```js
// save_gear.mjs
import { writeFile } from "node:fs/promises";
import * as gears from "gears2";

await writeFile("sun.stl", await gears.stl({ kind: "spur", teeth: 24, bore: 5 }));
```

The package is rebuilt with the site on every change; run the install again
to update. In a checkout of this repository, `import "./web/api.js"` also
works, once the WebAssembly is built:

```bash
wasm-pack build --release --target web --out-dir web/pkg --no-typescript
```

Deno and browsers can import `api.js` straight from the site.

## `window.gears` (the page)

On the page, `window.gears` changes the settings just as the controls do. The
preview, undo history and saved settings all follow. Each change waits for
its build.

| Member | Does |
|---|---|
| `get()` | the page's current options (`null` for auto) |
| `set(options, { reset })` | changes the given options (with `reset: true`, the rest go back to their defaults), builds, and resolves to the outcome, as `result()` |
| `result()` | resolves, once nothing is building, to `{ ok: true, info }` or `{ ok: false, error }` |
| `stl({ settings })` | the current gears' STL, as a `Uint8Array`; with `settings: true`, `{ stl, settings }` |
| `step({ settings })` | the current gears' STEP file, as a string; with `settings: true`, `{ step, settings }` |
| `settings()` | the page's current settings as a gear settings file, a string |
| `parseSettings(text)` | the options in a gear settings file: `gears.set(gears.parseSettings(text), { reset: true })` loads it |
| `defaults`, `version` | as in `api.js` |

```js
// Playwright
await page.goto("https://yahya-tamur.github.io/gears2/");
const outcome = await page.evaluate(() => gears.set({ kind: "spur", teeth: 40 }));
// { ok: true, info: { triangles: ..., spin: [...], ... } }
const bytes = await page.evaluate(async () => Array.from(await gears.stl()));
```

`set()` rejects with a `GearError` for unknown options or values of the wrong
type, without changing anything. If the values are valid but make no gear, it
resolves to `{ ok: false, error }`, and the page shows that error, as it would
for typed values.
