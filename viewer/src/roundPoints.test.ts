import { ShaderLib } from "three";
import { describe, expect, it } from "vitest";
import { discardOutsideDisc } from "./roundPoints";

describe("discardOutsideDisc", () => {
  it("adds the disc test at the start of main of three's point shader", () => {
    const shader = ShaderLib.points.fragmentShader;
    const round = discardOutsideDisc(shader);
    expect(round).not.toBe(shader);
    expect(round).toMatch(/void main\(\) \{\n {2}vec2 c = 2\.0 \* gl_PointCoord - 1\.0;\n {2}if \(dot\(c, c\) > 1\.0\) discard;/);
  });
});
