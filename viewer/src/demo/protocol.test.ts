import { describe, expect, it } from "vitest";
import {
  CHUNK_MAGIC, chunkProblem, chunkUrl, parseManifest, parseRecordings, parseSpeed, recordingLabel, SPEEDS,
} from "./protocol";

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

describe("parseRecordings and recordingLabel", () => {
  it("builds the selector text from the fields", () => {
    const [living, neighbourhood] = parseRecordings([
      { name: "living_room_garden", config: "config/a.jsonc", flySpeed: 3, setting: "indoor", downloadMB: 36 },
      { name: "neighboorhood", config: "config/b.jsonc", flySpeed: 12, setting: "outdoor, 214 m walk",
        downloadMB: 154, memoryMB: 919, desktopOnly: true },
    ]);
    expect(recordingLabel(living)).toBe("living_room_garden (indoor, ~36 MB download)");
    expect(recordingLabel(neighbourhood)).toBe(
      "neighboorhood (outdoor, 214 m walk, ~154 MB download, ~919 MB memory, desktop)");
  });

  it("uses a memory of a gigabyte or more in GB", () => {
    const [entry] = parseRecordings([{ name: "x", config: "c", flySpeed: 1, memoryMB: 1234 }]);
    expect(recordingLabel(entry)).toBe("x (~1.2 GB memory)");
  });

  it("reads the optional camera spot of a followed start", () => {
    const [entry, plain] = parseRecordings([
      { name: "x", config: "c", flySpeed: 1, followCamera: { backM: 8, upM: 5 } },
      { name: "y", config: "c", flySpeed: 1 },
    ]);
    expect(entry.followCamera).toEqual({ backM: 8, upM: 5 });
    expect(plain.followCamera).toBeUndefined();
    expect(() => parseRecordings([{ name: "x", config: "c", flySpeed: 1, followCamera: { backM: -1, upM: 2 } }])).toThrow();
    expect(() => parseRecordings([{ name: "x", config: "c", flySpeed: 1, followCamera: { backM: 1 } }])).toThrow();
  });

  it("rejects malformed entries", () => {
    expect(() => parseRecordings({})).toThrow();
    expect(() => parseRecordings([{ name: "x", config: "c", flySpeed: 0 }])).toThrow();
    expect(() => parseRecordings([{ name: "x", config: "c", flySpeed: 1, desktopOnly: "yes" }])).toThrow();
    expect(() => parseRecordings([{ name: "x", config: "c", flySpeed: 1, memoryMB: -5 }])).toThrow();
    expect(() => parseRecordings([{ name: "../x", config: "c", flySpeed: 1 }])).toThrow();
  });
});

describe("parseSpeed", () => {
  it("lists the dropdown speeds from slowest to fastest", () => {
    expect(SPEEDS).toEqual([0.25, 0.5, 1, 2, 4, "max"]);
  });

  it("parses every dropdown value to its speed", () => {
    for (const speed of SPEEDS) expect(parseSpeed(String(speed))).toBe(speed);
  });

  it("rejects anything else", () => {
    for (const text of ["", "0", "0.3", "0.125", "3", "MAX", "1x"]) {
      expect(() => parseSpeed(text)).toThrow();
    }
  });
});

describe("chunk hashes and URLs", () => {
  const hashed = { ...chunk, hash: "0123456789ab" };

  it("reads the hash of a chunk when the manifest has one, and none when it has not", () => {
    const withHash = parseManifest(manifest({ chunks: [hashed, { ...chunk, file: "chunk_0001.mslc" }] }));
    expect(withHash.chunks[0].hash).toBe("0123456789ab");
    expect(withHash.chunks[1].hash).toBeUndefined();
    expect(parseManifest(manifest()).chunks[0].hash).toBeUndefined();
  });

  it("rejects a hash that is not lowercase hex", () => {
    for (const hash of ["", "XYZ", "0123456789AB", "../../x", 12, "123"]) {
      expect(() => parseManifest(manifest({ chunks: [{ ...chunk, hash }] })), String(hash)).toThrow();
    }
  });

  it("puts the hash in the query and leaves the path alone", () => {
    expect(chunkUrl("/data/living_room_garden/", hashed)).toBe("/data/living_room_garden/chunk_0000.mslc?v=0123456789ab");
  });

  it("builds the plain URL for a manifest without hashes", () => {
    expect(chunkUrl("/data/living_room_garden/", chunk)).toBe("/data/living_room_garden/chunk_0000.mslc");
  });
});

describe("chunkProblem", () => {
  const body = (size: number, magic = CHUNK_MAGIC): Uint8Array => {
    const bytes = new Uint8Array(size);
    for (let i = 0; i < magic.length && i < size; i += 1) bytes[i] = magic.charCodeAt(i);
    return bytes;
  };
  const info = { file: "chunk_0018.mslc", bytes: 100 };

  it("accepts a body of the recorded size that starts with the magic", () => {
    expect(chunkProblem(body(100), info)).toBeNull();
  });

  it("refuses an empty body, as a broken cached copy gives", () => {
    expect(chunkProblem(new Uint8Array(0), info)).toContain("0 bytes");
  });

  it("refuses a cut body and one of another size", () => {
    expect(chunkProblem(body(60), info)).toContain("60 bytes");
    expect(chunkProblem(body(101), info)).toContain("101 bytes");
  });

  it("refuses the right size with the wrong magic", () => {
    expect(chunkProblem(body(100, "NOTCHUNK"), info)).toContain("bad magic");
  });
});
