import { readFileSync } from "node:fs";
import { PointsMaterial, ShaderLib } from "three";
import { describe, expect, it } from "vitest";
import { rainbowInto } from "../colormap";
import {
  colorSetting, COLOR_GLSL, DEFAULT_COLOR_MODE, DEFAULT_RANGE, DIFFUSE_MAX, HEIGHT_MAX, HEIGHT_MIN, HIGHLIGHT_GREY, HIGHLIGHT_RAINBOW, legendFor, pointColor,
  referenceHeightColor, withMapColor, GREY_FLOOR,
} from "./mapColor";
import { MapLayer } from "./layers";
import { PointSizeLimits, MAP_POINT_PX } from "./pointSize";

const python: number[][] = JSON.parse(readFileSync(new URL("./fixtures/python_reflectivity_full.json", import.meta.url), "utf8")).colors;

/** rainbowInto's rounded colour for a normalized value. */
function rounded(value: number): number[] {
  const out = new Uint8Array(3);
  rainbowInto(value, out, 0);
  return Array.from(out);
}

describe("reflectivity rainbow, Full 0-255 range (the SLAM viewer, client/points.py)", () => {
  const full = colorSetting("reflectivity", "full");

  it("equals Python's table for every reflectivity 0 to 255, to the last bit", () => {
    expect(python).toHaveLength(256);
    for (let i = 0; i < 256; i += 1) expect(pointColor(full, 0, i), `reflectivity ${i}`).toEqual(python[i]);
  });

  it("is inverted: dull is red, shiny is magenta", () => {
    expect(pointColor(full, 0, 0)).toEqual([255, 0, 0]);
    expect(pointColor(full, 0, 255)).toEqual([255, 0, 255]);
  });

  it("is within one level of rainbowInto (which rounds where numpy truncates)", () => {
    for (let i = 0; i < 256; i += 1) {
      const expected = rounded(1 - i / 255);
      pointColor(full, 0, i).forEach((c, k) => expect(Math.abs(c - expected[k]), `i=${i} ch=${k}`).toBeLessThanOrEqual(1));
    }
  });
});

describe("reflectivity rainbow, Sensor 0-150 range", () => {
  const sensor = colorSetting("reflectivity", "sensor");

  it("stretches 0 to 150 over the whole rainbow, the same direction", () => {
    expect(pointColor(sensor, 0, 0)).toEqual([255, 0, 0]);
    expect(pointColor(sensor, 0, DIFFUSE_MAX)).toEqual([255, 0, 255]);
  });

  it("matches rainbowInto within one level at every value", () => {
    for (let i = 0; i <= DIFFUSE_MAX; i += 1) {
      const expected = rounded(1 - i / DIFFUSE_MAX);
      pointColor(sensor, 0, i).forEach((c, k) => expect(Math.abs(c - expected[k]), `i=${i} ch=${k}`).toBeLessThanOrEqual(1));
    }
  });

  it("draws everything above 150 in the one highlight colour", () => {
    expect(pointColor(sensor, 0, 150)).not.toEqual([...HIGHLIGHT_RAINBOW]);
    for (let i = 151; i <= 255; i += 1) expect(pointColor(sensor, 1, i)).toEqual([...HIGHLIGHT_RAINBOW]);
  });

  it("does not highlight in the full range", () => {
    expect(pointColor(colorSetting("reflectivity", "full"), 0, 200)).not.toEqual([...HIGHLIGHT_RAINBOW]);
  });
});

describe("grey mode", () => {
  const sensor = colorSetting("reflectivity-grey", "sensor");
  const full = colorSetting("reflectivity-grey", "full");

  it("is a grey ramp from the floor to white over the range", () => {
    expect(pointColor(sensor, 0, 0)).toEqual(Array(3).fill(Math.round(GREY_FLOOR * 255)));
    expect(pointColor(sensor, 0, DIFFUSE_MAX)).toEqual([255, 255, 255]);
    expect(pointColor(full, 0, 255)).toEqual([255, 255, 255]);
    const mid = pointColor(sensor, 0, 75)[0];
    expect(mid).toBeGreaterThan(Math.round(GREY_FLOOR * 255));
    expect(mid).toBeLessThan(255);
  });

  it("is monotone", () => {
    let last = -1;
    for (let i = 0; i <= 255; i += 1) {
      const g = pointColor(full, 0, i)[0];
      expect(g).toBeGreaterThanOrEqual(last);
      last = g;
    }
  });

  it("highlights the reflectors in the sensor range only, in a coloured highlight", () => {
    expect(pointColor(sensor, 0, 200)).toEqual([...HIGHLIGHT_GREY]);
    expect(pointColor(full, 0, 200)[0]).toBe(pointColor(full, 0, 200)[2]);
    expect(HIGHLIGHT_GREY[0] !== HIGHLIGHT_GREY[2]).toBe(true);
  });
});

describe("height", () => {
  const height = colorSetting("height", "sensor");

  it("is the viewer's rainbow over -0.5 to 2.5 m, not inverted", () => {
    for (let z = HEIGHT_MIN - 0.3; z <= HEIGHT_MAX + 0.3; z += 0.05) {
      const expected = referenceHeightColor(z);
      pointColor(height, z, 77).forEach((c, k) => expect(Math.abs(c - expected[k]), `z=${z} ch=${k}`).toBeLessThanOrEqual(1));
    }
    expect(pointColor(height, HEIGHT_MIN, 0)).toEqual([255, 0, 255]);
    expect(pointColor(height, HEIGHT_MAX, 0)).toEqual([255, 0, 0]);
  });

  it("does not depend on the reflectivity", () => {
    expect(pointColor(height, 1, 0)).toEqual(pointColor(height, 1, 255));
  });
});

describe("the shader", () => {
  it("is anchored into three's points shaders, colourspace conversion dropped", () => {
    const { vertex, fragment } = withMapColor(ShaderLib.points.vertexShader, ShaderLib.points.fragmentShader);
    expect(vertex).toContain("vMapColor = mslamPointColor( position.z, reflectivity );");
    expect(vertex.indexOf("vMapColor =")).toBeGreaterThan(vertex.indexOf("void main()"));
    expect(fragment).toContain("diffuseColor.rgb = vMapColor;");
    expect(fragment).not.toContain("colorspace_fragment");
    expect(fragment).not.toContain("color_fragment");
  });

  it("refuses shaders it cannot anchor in", () => {
    expect(() => withMapColor("void main() {}", ShaderLib.points.fragmentShader)).toThrow();
    expect(() => withMapColor(ShaderLib.points.vertexShader, "void main() {}")).toThrow();
  });

  it("declares what the GLSL reads", () => {
    for (const name of ["uColorMode", "uRangeMax", "uHighlightAbove", "uHighlight", "uHeightMin", "uHeightMax", "uGreyFloor", "reflectivity"]) {
      expect(COLOR_GLSL).toContain(name);
    }
  });

  it("is installed together with the point size clamp in one onBeforeCompile hook", () => {
    const layer = new MapLayer(0.04, new PointSizeLimits(MAP_POINT_PX));
    const shader = { uniforms: {} as Record<string, unknown>, vertexShader: ShaderLib.points.vertexShader, fragmentShader: ShaderLib.points.fragmentShader };
    // eslint-disable-next-line @typescript-eslint/no-explicit-any
    (layer.points.material as PointsMaterial).onBeforeCompile(shader as any, undefined as any);
    expect(shader.vertexShader).toContain("clamp( gl_PointSize");
    expect(shader.vertexShader).toContain("mslamPointColor");
    expect(Object.keys(shader.uniforms)).toEqual(expect.arrayContaining(["uMinPointPx", "uColorMode", "uHeightMax"]));
  });
});

describe("MapLayer reflectivity storage", () => {
  it("keeps one byte per point and rounds and clamps the incoming value", () => {
    const layer = new MapLayer(0.04, new PointSizeLimits(MAP_POINT_PX));
    layer.append(new Float32Array([0, 0, 0, 48, 1, 1, 1, 255.4, 2, 2, 2, 300, 3, 3, 3, -5, 4, 4, 4, 100.6]));
    const attribute = layer.points.geometry.getAttribute("reflectivity");
    expect(attribute.itemSize).toBe(1);
    expect(attribute.normalized).toBe(true);
    expect(Array.from(attribute.array.slice(0, 5))).toEqual([48, 255, 255, 0, 101]);
    expect(layer.points.geometry.getAttribute("color")).toBeUndefined();
    expect(layer.pointCount).toBe(5);
  });
});

describe("legendFor", () => {
  it("describes the height scale without a highlight", () => {
    const legend = legendFor("height", "sensor");
    expect(legend.min).toBe("-0.5 m");
    expect(legend.max).toBe("2.5 m");
    expect(legend.highlight).toBeNull();
  });

  it("describes the sensor reflectivity range with the highlight, and the full range without", () => {
    const sensor = legendFor("reflectivity", "sensor");
    expect(sensor.max).toContain("150");
    expect(sensor.highlight?.css).toBe("rgb(255, 255, 255)");
    expect(legendFor("reflectivity", "full").max).toContain("255");
    expect(legendFor("reflectivity", "full").highlight).toBeNull();
    expect(legendFor("reflectivity-grey", "sensor").highlight?.css).toBe("rgb(255, 210, 63)");
  });

  it("builds the gradient from the colours the points get", () => {
    expect(legendFor("reflectivity", "full").gradient).toContain("rgb(255, 0, 0) 0.0%");
    expect(legendFor("reflectivity", "full").gradient).toContain("rgb(255, 0, 255) 100.0%");
    expect(legendFor("height", "full").gradient).toContain("rgb(255, 0, 255) 0.0%");
  });
});

describe("the default colouring", () => {
  const html = readFileSync(new URL("../../demo.html", import.meta.url), "utf8");
  const selected = (id: string): string | undefined => {
    const select = new RegExp(`<select id="${id}">([\\s\\S]*?)</select>`).exec(html)?.[1] ?? "";
    return /<option value="([^"]+)" selected>/.exec(select)?.[1];
  };

  it("is Reflectivity with the Sensor range", () => {
    expect(DEFAULT_COLOR_MODE).toBe("reflectivity");
    expect(DEFAULT_RANGE).toBe("sensor");
  });

  it("is what demo.html starts with, so the first paint shows the right menus before any script runs", () => {
    expect(selected("color")).toBe(DEFAULT_COLOR_MODE);
    expect(selected("range")).toBe(DEFAULT_RANGE);
    expect(html).not.toMatch(/id="range-label"[^>]*hidden/);
  });

  it("keeps Height in the menu", () => {
    expect(html).toContain('<option value="height">Height</option>');
  });
});
