// Colouring of the map on the GPU. Each map point carries its reflectivity as one normalized byte; the vertex
// shader turns (reflectivity, map-frame z) into a colour from a few uniforms (mode, range, height bounds), so
// switching the mode or the range is a uniform change and no pass over the points.
//
// The same arithmetic exists three times and is tested against each other: the GLSL (COLOR_GLSL, what runs),
// `pointColor` (JS written the same way, in float32), and `rainbowInto` (colormap.ts, the viewer's colormap).
// The reflectivity rainbow reproduces client/points.py `intensity_to_colors` (client/colormap.py): the value
// is `1 - clip(i / max)`, so dull surfaces are red and yellow, shiny ones blue and magenta, and the colour is
// truncated to 8 bits like numpy's astype(uint8) (fixtures/python_reflectivity_full.json holds Python's table).

import { rainbowInto } from "../colormap";

export type ColorMode = "height" | "reflectivity" | "reflectivity-grey";
export type ReflectivityRange = "sensor" | "full";

export const COLOR_MODES: readonly ColorMode[] = ["height", "reflectivity", "reflectivity-grey"];
export const REFLECTIVITY_RANGES: readonly ReflectivityRange[] = ["sensor", "full"];
export const DEFAULT_COLOR_MODE: ColorMode = "reflectivity";
export const DEFAULT_RANGE: ReflectivityRange = "sensor";

/** Height range of the colour scale, metres (the floor and the ceilings of the test rooms). */
export const HEIGHT_MIN = -0.5;
export const HEIGHT_MAX = 2.5;
/** Diffuse surfaces reach 150 (`150 * reflectance * cos(incidence)`); retro-reflectors are 151 to 255. */
export const DIFFUSE_MAX = 150;
export const FULL_MAX = 255;
/** `highlightAbove` for no highlight: above any reflectivity (a finite number, a shader uniform). */
export const NO_HIGHLIGHT = 1000;
/** Brightness of the dullest grey: black would vanish on the dark background (#111418). */
export const GREY_FLOOR = 0.2;
/** Highlight of the retro-reflectors: white over the rainbow (which has no white), amber over the grey ramp
 *  (white would be the top of the ramp, and the rainbow has no amber to be mistaken for in grey mode). */
export const HIGHLIGHT_RAINBOW: readonly [number, number, number] = [255, 255, 255];
export const HIGHLIGHT_GREY: readonly [number, number, number] = [255, 210, 63];

export type ColorSetting = {
  /** 0 height, 1 reflectivity rainbow, 2 reflectivity grey (the shader's uColorMode). */
  mode: 0 | 1 | 2;
  /** The reflectivity that maps to the end of the scale (150 or 255). */
  rangeMax: number;
  /** Reflectivity above this is drawn in `highlight`; NO_HIGHLIGHT for none (the full range, height mode). */
  highlightAbove: number;
  highlight: readonly [number, number, number];
};

export function colorSetting(mode: ColorMode, range: ReflectivityRange): ColorSetting {
  if (mode === "height") {
    return { mode: 0, rangeMax: FULL_MAX, highlightAbove: NO_HIGHLIGHT, highlight: HIGHLIGHT_RAINBOW };
  }
  const sensor = range === "sensor";
  const grey = mode === "reflectivity-grey";
  return {
    mode: grey ? 2 : 1,
    rangeMax: sensor ? DIFFUSE_MAX : FULL_MAX,
    highlightAbove: sensor ? DIFFUSE_MAX : NO_HIGHLIGHT,
    highlight: grey ? HIGHLIGHT_GREY : HIGHLIGHT_RAINBOW,
  };
}

const f32 = Math.fround;

/** The rainbow in float32, operation for operation like `mslamRainbow` below (and `rainbowInto`). */
function rainbow32(value: number): [number, number, number] {
  const v = f32(Math.max(0, Math.min(1, value)));
  const h = f32(f32(v * 5) + 1);
  const i = Math.floor(h);
  let f = f32(h - i);
  if (i % 2 === 0) f = f32(1 - f);
  const n = f32(1 - f);
  if (i <= 1) return [n, 0, 1];
  if (i < 2.5) return [0, n, 1];
  if (i < 3.5) return [0, 1, n];
  if (i < 4.5) return [n, 1, 0];
  return [1, n, 0];
}

/** The colour of one point as 8-bit RGB, computed like the vertex shader. `z` is the map-frame height. */
export function pointColor(setting: ColorSetting, z: number, reflectivity: number): [number, number, number] {
  const intensity = Math.floor(f32(f32(reflectivity / 255) * 255) + 0.5);
  if (setting.mode === 0) {
    const t = f32(f32(z - HEIGHT_MIN) / f32(HEIGHT_MAX - HEIGHT_MIN));
    return rainbow32(t).map((c) => Math.floor(f32(c * 255) + 0.5)) as [number, number, number];
  }
  if (intensity > setting.highlightAbove) return [...setting.highlight];
  const t = f32(Math.max(0, Math.min(1, f32(intensity / setting.rangeMax))));
  if (setting.mode === 1) {
    // numpy's astype(uint8) truncates; the sum below is the same float32 product.
    return rainbow32(f32(1 - t)).map((c) => Math.floor(f32(c * 255))) as [number, number, number];
  }
  const grey = Math.floor(f32(f32(GREY_FLOOR + f32(f32(1 - GREY_FLOOR) * t)) * 255) + 0.5);
  return [grey, grey, grey];
}

/** What `rainbowInto` gives for the same point (rounded to 8 bits), for the tests. */
export function referenceHeightColor(z: number): [number, number, number] {
  const out = new Uint8Array(3);
  rainbowInto((z - HEIGHT_MIN) / (HEIGHT_MAX - HEIGHT_MIN), out, 0);
  return [out[0], out[1], out[2]];
}

/** GLSL of the colouring; the uniforms are set from `colorSetting` and the height bounds. */
export const COLOR_GLSL = /* glsl */ `
attribute float reflectivity;
uniform int uColorMode;
uniform float uRangeMax;
uniform float uHighlightAbove;
uniform vec3 uHighlight;
uniform float uHeightMin;
uniform float uHeightMax;
uniform float uGreyFloor;
varying vec3 vMapColor;

vec3 mslamRainbow(float value) {
  float v = clamp(value, 0.0, 1.0);
  float h = v * 5.0 + 1.0;
  float i = floor(h);
  float f = h - i;
  if (mod(i, 2.0) < 0.5) f = 1.0 - f;
  float n = 1.0 - f;
  if (i <= 1.0) return vec3(n, 0.0, 1.0);
  if (i < 2.5) return vec3(0.0, n, 1.0);
  if (i < 3.5) return vec3(0.0, 1.0, n);
  if (i < 4.5) return vec3(n, 1.0, 0.0);
  return vec3(1.0, n, 0.0);
}

// z is the point's height in the map frame (the position attribute, before the follow root and the view).
vec3 mslamPointColor(float z, float reflectivity) {
  float intensity = floor(reflectivity * 255.0 + 0.5);
  if (uColorMode == 0) {
    return floor(mslamRainbow((z - uHeightMin) / (uHeightMax - uHeightMin)) * 255.0 + 0.5) / 255.0;
  }
  if (intensity > uHighlightAbove) return uHighlight / 255.0;
  float t = clamp(intensity / uRangeMax, 0.0, 1.0);
  if (uColorMode == 1) {
    return floor(mslamRainbow(1.0 - t) * 255.0) / 255.0;
  }
  return vec3(floor((uGreyFloor + (1.0 - uGreyFloor) * t) * 255.0 + 0.5) / 255.0);
}
`;

const VERTEX_ANCHOR = "#include <begin_vertex>";
const COLOR_FRAGMENT_ANCHOR = "#include <color_fragment>";
const COLORSPACE_ANCHOR = "#include <colorspace_fragment>";

function requireAnchor(source: string, anchor: string): void {
  if (!source.includes(anchor)) throw new Error(`the points shader has no "${anchor}" to anchor the map colour in`);
}

/**
 * The vertex and fragment shaders of three's points material with the map colour: the vertex shader computes
 * `vMapColor`, the fragment shader draws it as it is. `colorspace_fragment` is dropped: the colours are
 * sRGB bytes already, and the EDL pass (which receives a linear render target and writes the screen as it
 * is) shows them unchanged, so they must stay unchanged when the EDL shading is off too.
 */
export function withMapColor(vertexShader: string, fragmentShader: string): { vertex: string; fragment: string } {
  requireAnchor(vertexShader, VERTEX_ANCHOR);
  requireAnchor(fragmentShader, COLOR_FRAGMENT_ANCHOR);
  requireAnchor(fragmentShader, COLORSPACE_ANCHOR);
  return {
    vertex: COLOR_GLSL + vertexShader.replace(
      VERTEX_ANCHOR, `${VERTEX_ANCHOR}\n\tvMapColor = mslamPointColor( position.z, reflectivity );`),
    fragment: `varying vec3 vMapColor;\n` + fragmentShader
      .replace(COLOR_FRAGMENT_ANCHOR, "diffuseColor.rgb = vMapColor;")
      .replace(COLORSPACE_ANCHOR, ""),
  };
}

export type LegendInfo = {
  /** CSS gradient of the colour bar, left (low) to right (high). */
  gradient: string;
  min: string;
  max: string;
  /** What the bar shows, for the accessible name. */
  title: string;
  highlight: { css: string; label: string } | null;
};

const css = (c: readonly number[]): string => `rgb(${c[0]}, ${c[1]}, ${c[2]})`;

/** The colour bar under the Colour menu for a mode and range: the colours are sampled from `pointColor`. */
export function legendFor(mode: ColorMode, range: ReflectivityRange): LegendInfo {
  const setting = colorSetting(mode, range);
  const stops: string[] = [];
  const steps = 12;
  for (let k = 0; k <= steps; k += 1) {
    const x = k / steps;
    const c = mode === "height"
      ? pointColor(setting, HEIGHT_MIN + x * (HEIGHT_MAX - HEIGHT_MIN), 0)
      : pointColor(setting, 0, Math.min(x * setting.rangeMax, setting.highlightAbove));
    stops.push(`${css(c)} ${(x * 100).toFixed(1)}%`);
  }
  const gradient = `linear-gradient(to right, ${stops.join(", ")})`;
  if (mode === "height") {
    return { gradient, min: `${HEIGHT_MIN} m`, max: `${HEIGHT_MAX} m`, title: "Height", highlight: null };
  }
  const max = setting.rangeMax;
  const sensor = range === "sensor";
  return {
    gradient,
    min: "0 dull",
    max: `${max} shiny`,
    title: `Reflectivity 0 to ${max}`,
    highlight: sensor ? { css: css(setting.highlight), label: `${DIFFUSE_MAX + 1}-${FULL_MAX} retro-reflectors` } : null,
  };
}
