import { describe, expect, it } from "vitest";
import { parseManifest } from "./protocol";

const chunk = { file: "chunk_0000.mslc", bytes: 10, first_s: 0, last_s: 4.9, scans: 100, imus: 1000 };

function manifest(overrides: Record<string, unknown> = {}): Record<string, unknown> {
  return {
    format: "mslam-chunks",
    version: 1,
    name: "living_room_garden",
    point_unit_um: 2000,
    chunk_seconds: 5,
    duration_s: 54.2,
    scans: 1129,
    imus: 10846,
    points: 10838400,
    points_clamped: 0,
    intensity_changed: 0,
    max_quant_error_m: 0.001,
    raw_bytes: 10,
    chunks: [chunk],
    ...overrides,
  };
}

describe("parseManifest", () => {
  it("accepts a manifest written by the converter", () => {
    const parsed = parseManifest(manifest());
    expect(parsed.name).toBe("living_room_garden");
    expect(parsed.chunks).toHaveLength(1);
    expect(parsed.chunks[0].file).toBe("chunk_0000.mslc");
  });

  it("rejects another format or version", () => {
    expect(() => parseManifest(manifest({ format: "flat" }))).toThrow();
    expect(() => parseManifest(manifest({ version: 2 }))).toThrow();
    expect(() => parseManifest(null)).toThrow();
  });

  it("rejects a missing or non-numeric field", () => {
    expect(() => parseManifest(manifest({ duration_s: "54" }))).toThrow();
    expect(() => parseManifest(manifest({ scans: undefined }))).toThrow();
  });

  it("rejects chunk names that are not plain file names", () => {
    const traversal = { ...chunk, file: "../../etc/passwd" };
    expect(() => parseManifest(manifest({ chunks: [traversal] }))).toThrow();
  });

  it("rejects a malformed chunk entry", () => {
    expect(() => parseManifest(manifest({ chunks: [{ file: "a.mslc" }] }))).toThrow();
  });
});
