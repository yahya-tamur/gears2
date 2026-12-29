// Gear settings files: one gear's settings as plain text, one per line:
//
//   gears2 version: 0.1.1
//   kind: planetary
//   module: 2
//   height: auto
//   hand: counterclockwise
//
// Only the settings this kind of gear uses are written, the kind first. When
// reading, a setting that's left out takes its default, blank lines and
// anything after "#" are ignored, and quotes around a value are optional.
// This writes them, for the page and the API; each has its own reader
// (app.js, api.js).

import { DEFAULTS, KINDS } from "./defaults.js";

// Keep equal to the version in Cargo.toml. Raise the last number for changes
// that leave the gears a settings file makes as they were, and an earlier one
// for changes that don't: files from before those are no longer accepted.
export const VERSION = "0.1.1";

// Whether a file saved by `version` makes the same gears in this one: all but
// the last number agree.
export function sameGears(version) {
  const series = (v) => v.split(".").slice(0, 2).join(".");
  return /^\d+\.\d+\.\d+$/.test(version) && series(version) === series(VERSION);
}

// `values` has a value for every option, null or "auto" for auto.
export function settingsText(values) {
  const lines = [`gears2 version: ${VERSION}`, `kind: ${values.kind}`];
  for (const name of Object.keys(DEFAULTS)) {
    if (name === "kind" || (KINDS[name] && !KINDS[name].includes(values.kind))) continue;
    let value = values[name] ?? "auto";
    if (name === "hand") value = Number(value) === 1 ? "counterclockwise" : "clockwise";
    lines.push(`${name}: ${value}`);
  }
  return lines.join("\n") + "\n";
}
