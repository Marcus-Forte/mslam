import { describe, expect, it } from "vitest";
import { placeTooltip } from "./nameTooltip";

const viewport = { width: 1000, height: 600 };

describe("placeTooltip", () => {
  const anchor = { left: 50, top: 100, bottom: 120 };

  it("goes just below the anchor, left-aligned with it", () => {
    expect(placeTooltip(anchor, { width: 300, height: 30 }, viewport)).toEqual({ left: 50, top: 124 });
  });

  it("is pushed left to keep the margin at the right edge", () => {
    const nearRight = { left: 900, top: 100, bottom: 120 };
    expect(placeTooltip(nearRight, { width: 300, height: 30 }, viewport).left).toBe(692);
  });

  it("keeps the margin at the left edge", () => {
    const offLeft = { left: -20, top: 100, bottom: 120 };
    expect(placeTooltip(offLeft, { width: 300, height: 30 }, viewport).left).toBe(8);
    expect(placeTooltip(anchor, { width: 1200, height: 30 }, viewport).left).toBe(8);
  });

  it("flips above the anchor when it does not fit below", () => {
    const nearBottom = { left: 50, top: 560, bottom: 580 };
    expect(placeTooltip(nearBottom, { width: 300, height: 30 }, viewport).top).toBe(526);
  });

  it("stays below when it just fits", () => {
    const anchorAt = { left: 50, top: 538, bottom: 558 };
    expect(placeTooltip(anchorAt, { width: 300, height: 30 }, viewport).top).toBe(562);
  });

  it("keeps the top margin when it fits neither way", () => {
    expect(placeTooltip(anchor, { width: 300, height: 590 }, viewport).top).toBe(8);
  });
});
