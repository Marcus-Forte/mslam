import { describe, expect, it } from "vitest";
import { ARROW_LENGTH, createNormalArrows } from "./normalArrows";

describe("createNormalArrows", () => {
  const positions = new Float32Array([1, 2, 3, 4, 5, 6, 7, 8, 9]);
  const normals = new Float32Array([1, 0, 0, 0, -1, 0, 0, 0, 0]);
  const arrows = createNormalArrows(positions, normals);
  const { geometry, material } = arrows;

  it("has one instance per point of three segments, shaft and head", () => {
    expect(geometry.instanceCount).toBe(3);
    const vertex = geometry.getAttribute("position");
    expect(vertex.count).toBe(6);
    const xy = Array.from({ length: 6 }, (_, i) => [vertex.getX(i), vertex.getY(i)]);
    expect(xy[0]).toEqual([0, 0]);
    // Every segment touches the tip; the head's ends are a quarter back, on both sides.
    for (const tip of [xy[1], xy[2], xy[4]]) expect(tip).toEqual([1, 0]);
    expect(xy[3][0]).toBe(0.75);
    expect(xy[5]).toEqual([0.75, -xy[3][1]]);
  });

  it("uses the cloud's arrays without copying them", () => {
    expect(geometry.getAttribute("arrowPoint").array).toBe(positions);
    expect(geometry.getAttribute("arrowNormal").array).toBe(normals);
  });

  it("has the fixed length and is never culled by the bounds of one arrow", () => {
    expect(material.uniforms.uLength.value).toBe(ARROW_LENGTH);
    expect(arrows.frustumCulled).toBe(false);
  });
});
