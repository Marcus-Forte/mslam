import { PointsMaterial, ShaderLib } from "three";
import { describe, expect, it } from "vitest";
import { CLAMP_ANCHOR, devicePixelBounds, MAP_POINT_PX, PointSizeLimits, SCAN_POINT_PX, withPointSizeClamp } from "./pointSize";

describe("withPointSizeClamp", () => {
  it("puts the clamp after three's attenuation and before the depth chunk", () => {
    const shader = withPointSizeClamp(ShaderLib.points.vertexShader);
    const attenuation = shader.indexOf("gl_PointSize *=");
    const clamp = shader.indexOf("gl_PointSize = clamp( gl_PointSize, uMinPointPx, uMaxPointPx );");
    const depth = shader.indexOf(CLAMP_ANCHOR);
    expect(attenuation).toBeGreaterThan(0);
    expect(clamp).toBeGreaterThan(attenuation);
    expect(depth).toBeGreaterThan(clamp);
    expect(shader).toContain("uniform float uMinPointPx;");
  });

  it("refuses a shader it cannot anchor in (a three upgrade moved the chunk)", () => {
    expect(() => withPointSizeClamp("void main() {}")).toThrow();
  });
});

describe("devicePixelBounds", () => {
  it("scales the CSS bounds by the pixel ratio, so the look is the same on every screen", () => {
    expect(devicePixelBounds(MAP_POINT_PX, 1)).toEqual({ min: 1.25, max: 3.5 });
    expect(devicePixelBounds(MAP_POINT_PX, 2)).toEqual({ min: 2.5, max: 7 });
    expect(devicePixelBounds(MAP_POINT_PX, 3).max).toBeCloseTo(10.5);
  });

  it("keeps the scan at least as large as the map", () => {
    expect(SCAN_POINT_PX.min).toBeGreaterThanOrEqual(MAP_POINT_PX.min);
    expect(SCAN_POINT_PX.max).toBeGreaterThanOrEqual(MAP_POINT_PX.max);
  });
});

describe("PointSizeLimits", () => {
  it("updates the uniforms the shader holds when the pixel ratio changes", () => {
    const limits = new PointSizeLimits(MAP_POINT_PX, 1);
    const material = new PointsMaterial();
    limits.apply(material);
    const shader = { uniforms: {} as Record<string, unknown>, vertexShader: ShaderLib.points.vertexShader };
    // eslint-disable-next-line @typescript-eslint/no-explicit-any
    (material.onBeforeCompile as any)(shader, undefined);
    limits.setPixelRatio(2);
    expect((shader.uniforms.uMinPointPx as { value: number }).value).toBe(2.5);
    expect((shader.uniforms.uMaxPointPx as { value: number }).value).toBe(7);
    expect(shader.vertexShader).toContain("clamp(");
  });
});
