import { readdirSync, readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import { describe, expect, it } from "vitest";
import { parsePly, parsePlyFallback, parsePlyFast } from "./plyParse";

const dataDir = fileURLToPath(new URL("../../test/data/registration/", import.meta.url));

/** Exact element-wise equality that fails with the first differing index (a toEqual diff of a 10^5-element array is very slow). */
function expectSameArray(actual: ArrayLike<number> | null, expected: ArrayLike<number> | null): void {
  if (actual === null || expected === null) {
    expect(actual).toBe(expected);
    return;
  }
  expect(actual.length).toBe(expected.length);
  for (let i = 0; i < actual.length; i += 1) {
    if (!Object.is(actual[i], expected[i])) expect.fail(`index ${i}: ${actual[i]} !== ${expected[i]}`);
  }
}

function toArrayBuffer(bytes: Uint8Array): ArrayBuffer {
  return bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength) as ArrayBuffer;
}

type ColumnType = "float" | "double" | "uchar" | "ushort";
type Column = { name: string; type: ColumnType; values: number[] };

/** Binary little-endian PLY with one `vertex` element made of the given columns. */
function binaryPly(columns: Column[], extraHeader = "", declaredCount?: number): ArrayBuffer {
  const count = columns[0]?.values.length ?? 0;
  const size = { float: 4, double: 8, uchar: 1, ushort: 2 };
  const stride = columns.reduce((s, c) => s + size[c.type], 0);
  const header =
    "ply\nformat binary_little_endian 1.0\n" +
    `element vertex ${declaredCount ?? count}\n` +
    columns.map((c) => `property ${c.type} ${c.name}\n`).join("") +
    extraHeader +
    "end_header\n";
  const head = new TextEncoder().encode(header);
  const bytes = new Uint8Array(head.length + count * stride);
  bytes.set(head);
  const view = new DataView(bytes.buffer);
  for (let i = 0; i < count; i += 1) {
    let offset = head.length + i * stride;
    for (const c of columns) {
      if (c.type === "float") view.setFloat32(offset, c.values[i], true);
      else if (c.type === "double") view.setFloat64(offset, c.values[i], true);
      else if (c.type === "ushort") view.setUint16(offset, c.values[i], true);
      else view.setUint8(offset, c.values[i]);
      offset += size[c.type];
    }
  }
  return toArrayBuffer(bytes);
}

/** `props` are names of float properties, or "type name". */
function asciiPly(rows: number[][], props: string[], extraHeader = "", tail = ""): ArrayBuffer {
  const text =
    "ply\nformat ascii 1.0\n" +
    `element vertex ${rows.length}\n` +
    props.map((p) => `property ${p.includes(" ") ? p : `float ${p}`}\n`).join("") +
    extraHeader +
    "end_header\n" +
    rows.map((r) => r.join(" ")).join("\n") +
    (rows.length > 0 ? "\n" : "") +
    tail;
  return toArrayBuffer(new TextEncoder().encode(text));
}

const xs = [1.5, -2.25, 3];
const ys = [0.5, 4, -6.125];
const zs = [10, 20.5, -30];
const is = [0.1, 0.5, 0.9].map(Math.fround);
const expectedPositions = [1.5, 0.5, 10, -2.25, 4, 20.5, 3, -6.125, -30];
const xyzColumns: Column[] = [
  { name: "x", type: "float", values: xs },
  { name: "y", type: "float", values: ys },
  { name: "z", type: "float", values: zs },
];

/** Three colour columns; `channels` holds red, green and blue, one value per point. */
function colorColumns(type: ColumnType, channels: number[][], names = ["red", "green", "blue"]): Column[] {
  return channels.map((values, i) => ({ name: names[i], type, values }));
}

// Point i has colour (reds[i], greens[i], blues[i]).
const reds = [0, 128, 255];
const greens = [10, 20, 30];
const blues = [200, 100, 1];
const expectedRgb = [0, 10, 200, 128, 20, 100, 255, 30, 1];

/** The colours of a binary file, after checking both paths give the same. */
function rgbOfBothPaths(buffer: ArrayBuffer): number[] | null {
  const fast = parsePlyFast(buffer);
  expect(fast, "expected the fast path").not.toBeNull();
  expectSameArray(parsePlyFallback(buffer).rgb, fast!.rgb);
  return fast!.rgb && Array.from(fast!.rgb);
}

describe("parsePlyFast on the registration test clouds", () => {
  const files = readdirSync(dataDir).filter((f) => f.endsWith(".ply"));

  it("finds test clouds", () => {
    expect(files.length).toBeGreaterThan(0);
  });

  it.each(files)("%s: matches three's PLYLoader (positions and intensity)", (file) => {
    const buffer = toArrayBuffer(readFileSync(dataDir + file));
    const fast = parsePlyFast(buffer);
    expect(fast, "mslam's own layout must take the fast path").not.toBeNull();
    const reference = parsePlyFallback(buffer);

    expect(fast!.positions.length).toBeGreaterThan(0);
    expectSameArray(fast!.positions, reference.positions);
    expect(fast!.intensity).not.toBeNull();
    expectSameArray(fast!.intensity, reference.intensity);
    expectSameArray(fast!.rgb, reference.rgb);
    expectSameArray(parsePly(buffer).positions, reference.positions);
  });
});

describe("parsePly edge cases", () => {
  it("reads float xyz + intensity and skips other properties by stride", () => {
    const buffer = binaryPly([
      { name: "x", type: "float", values: xs },
      { name: "r", type: "uchar", values: [1, 2, 3] },
      { name: "y", type: "float", values: ys },
      { name: "intensity", type: "float", values: is },
      { name: "z", type: "float", values: zs },
    ]);
    const parsed = parsePlyFast(buffer)!;
    expect(Array.from(parsed.positions)).toEqual(expectedPositions);
    expect(Array.from(parsed.intensity!)).toEqual(is);
  });

  it("reads double xyz on the fast path, rounded to float32", () => {
    const buffer = binaryPly([
      { name: "x", type: "double", values: xs },
      { name: "y", type: "double", values: ys },
      { name: "z", type: "double", values: [10.1, 20.2, -30.3] },
      { name: "intensity", type: "float", values: is },
    ]);
    const parsed = parsePlyFast(buffer);
    expect(parsed).not.toBeNull();
    expect(Array.from(parsed!.positions)).toEqual(
      [1.5, 0.5, 10.1, -2.25, 4, 20.2, 3, -6.125, -30.3].map(Math.fround),
    );
    expect(Array.from(parsed!.intensity!)).toEqual(is);
    expect(parsed!.positions).toEqual(parsePlyFallback(buffer).positions);
  });

  it("returns null intensity when the file has none", () => {
    const buffer = binaryPly([
      { name: "x", type: "float", values: xs },
      { name: "y", type: "float", values: ys },
      { name: "z", type: "float", values: zs },
    ]);
    expect(parsePlyFast(buffer)!.intensity).toBeNull();
    expect(parsePlyFallback(buffer).intensity).toBeNull();
    expect(parsePly(buffer).intensity).toBeNull();
  });

  it("falls back to PLYLoader for ASCII", () => {
    const rows = [
      [1.5, 0.5, 10, 0.25],
      [-2.25, 4, 20.5, 0.5],
    ];
    const buffer = asciiPly(rows, ["x", "y", "z", "intensity"]);
    expect(parsePlyFast(buffer)).toBeNull();
    const parsed = parsePly(buffer);
    expect(Array.from(parsed.positions)).toEqual([1.5, 0.5, 10, -2.25, 4, 20.5]);
    expect(Array.from(parsed.intensity!)).toEqual([0.25, 0.5]);
  });

  it("falls back for a binary file with an extra face element", () => {
    const vertices = binaryPly(
      [
        { name: "x", type: "float", values: xs },
        { name: "y", type: "float", values: ys },
        { name: "z", type: "float", values: zs },
      ],
      "element face 1\nproperty list uchar int vertex_indices\n",
    );
    // Append one triangle (count byte + three int32 indices) to the body.
    const face = new Uint8Array(1 + 3 * 4);
    face[0] = 3;
    new DataView(face.buffer).setInt32(1, 0, true);
    new DataView(face.buffer).setInt32(5, 1, true);
    new DataView(face.buffer).setInt32(9, 2, true);
    const bytes = new Uint8Array(vertices.byteLength + face.length);
    bytes.set(new Uint8Array(vertices));
    bytes.set(face, vertices.byteLength);
    const buffer = toArrayBuffer(bytes);

    expect(parsePlyFast(buffer)).toBeNull();
    expect(Array.from(parsePly(buffer).positions)).toEqual(expectedPositions);
  });

  it("falls back for big-endian files", () => {
    const text =
      "ply\nformat binary_big_endian 1.0\nelement vertex 1\n" +
      "property float x\nproperty float y\nproperty float z\nend_header\n";
    const head = new TextEncoder().encode(text);
    const bytes = new Uint8Array(head.length + 12);
    bytes.set(head);
    const view = new DataView(bytes.buffer);
    view.setFloat32(head.length, 1, false);
    view.setFloat32(head.length + 4, 2, false);
    view.setFloat32(head.length + 8, 3, false);
    const buffer = toArrayBuffer(bytes);
    expect(parsePlyFast(buffer)).toBeNull();
    expect(Array.from(parsePly(buffer).positions)).toEqual([1, 2, 3]);
  });

  it("rejects a truncated binary body", () => {
    const buffer = binaryPly(
      [
        { name: "x", type: "float", values: xs },
        { name: "y", type: "float", values: ys },
        { name: "z", type: "float", values: zs },
      ],
      "",
      4, // header declares one more vertex than the body holds
    );
    expect(() => parsePly(buffer)).toThrow(/shorter than the header declares/);
  });

  it("rejects a binary file with zero vertices", () => {
    const buffer = binaryPly([
      { name: "x", type: "float", values: [] },
      { name: "y", type: "float", values: [] },
      { name: "z", type: "float", values: [] },
    ]);
    expect(() => parsePly(buffer)).toThrow(/no vertices/);
  });

  it("rejects an ASCII file with zero vertices", () => {
    expect(() => parsePly(asciiPly([], ["x", "y", "z"]))).toThrow(/no vertices/);
  });
});

describe("parsePly vertex colours", () => {
  it("reads uchar rgb next to float xyz and intensity", () => {
    const buffer = binaryPly([
      ...xyzColumns,
      { name: "intensity", type: "float", values: is },
      ...colorColumns("uchar", [reds, greens, blues]),
      { name: "alpha", type: "uchar", values: [7, 8, 9] },
    ]);
    expect(rgbOfBothPaths(buffer)).toEqual(expectedRgb);
    const parsed = parsePly(buffer);
    expect(Array.from(parsed.positions)).toEqual(expectedPositions);
    expect(Array.from(parsed.intensity!)).toEqual(is);
  });

  it("reads uchar rgb next to double xyz", () => {
    const buffer = binaryPly([
      ...xyzColumns.map((c) => ({ ...c, type: "double" as const })),
      ...colorColumns("uchar", [reds, greens, blues]),
    ]);
    expect(rgbOfBothPaths(buffer)).toEqual(expectedRgb);
    expect(Array.from(parsePly(buffer).positions)).toEqual(expectedPositions);
  });

  it("returns null when the file has no colours", () => {
    expect(rgbOfBothPaths(binaryPly(xyzColumns))).toBeNull();
    expect(parsePly(asciiPly([[1, 2, 3]], ["x", "y", "z"])).rgb).toBeNull();
  });

  it("returns null when only two channels exist", () => {
    const buffer = binaryPly([...xyzColumns, ...colorColumns("uchar", [reds, greens])]);
    expect(rgbOfBothPaths(buffer)).toBeNull();
    const ascii = asciiPly([[1, 2, 3, 4, 5]], ["x", "y", "z", "uchar red", "uchar blue"]);
    expect(parsePly(ascii).rgb).toBeNull();
  });

  it.each([
    ["diffuse_red", "diffuse_green", "diffuse_blue"],
    ["r", "g", "b"],
    ["diffuse_r", "diffuse_g", "diffuse_b"],
    ["red", "g", "diffuse_blue"],
  ])("accepts the aliases %s, %s, %s", (...names) => {
    const buffer = binaryPly([...xyzColumns, ...colorColumns("uchar", [reds, greens, blues], names)]);
    expect(rgbOfBothPaths(buffer)).toEqual(expectedRgb);
  });

  it("scales ushort to bytes with rounding", () => {
    const buffer = binaryPly([
      ...xyzColumns,
      ...colorColumns("ushort", [
        [0, 128, 129], // 128 / 257 rounds down, 129 / 257 up
        [257, 32896, 65535],
        [385, 386, 65278],
      ]),
    ]);
    expect(rgbOfBothPaths(buffer)).toEqual([0, 1, 1, 0, 128, 2, 1, 255, 254]);
  });

  it.each(["float", "double"] as const)("reads %s colours in 0..1", (type) => {
    const buffer = binaryPly([
      ...xyzColumns,
      ...colorColumns(type, [
        [0, 0.5, 1],
        [0.2, 0.4, 0.6],
        [1, 0.001, 0.003],
      ]),
    ]);
    expect(rgbOfBothPaths(buffer)).toEqual([0, 51, 255, 128, 102, 0, 255, 153, 1]);
  });

  it.each(["float", "double"] as const)("reads %s colours in 0..255 when any value exceeds 1", (type) => {
    const buffer = binaryPly([
      ...xyzColumns,
      ...colorColumns(type, [
        [0, 0.5, 1],
        [0.2, 1, 0.6],
        [1, 1, 200.4],
      ]),
    ]);
    expect(rgbOfBothPaths(buffer)).toEqual([0, 0, 1, 1, 1, 1, 1, 1, 200]);
  });

  it("clamps out of range values and maps NaN to 0", () => {
    const buffer = binaryPly([
      ...xyzColumns,
      ...colorColumns("float", [
        [-5, 300, Number.NaN],
        [Number.POSITIVE_INFINITY, Number.NEGATIVE_INFINITY, 254.6],
        [1, 2, 3],
      ]),
    ]);
    expect(rgbOfBothPaths(buffer)).toEqual([0, 255, 1, 255, 0, 2, 0, 255, 3]);
  });

  it("ignores non-finite values when choosing the float range", () => {
    const buffer = binaryPly([
      ...xyzColumns,
      ...colorColumns("float", [
        [Number.POSITIVE_INFINITY, Number.NaN, 0.5],
        [1, 1, 1],
        [0, 0, 0],
      ]),
    ]);
    expect(rgbOfBothPaths(buffer)).toEqual([255, 255, 0, 0, 255, 0, 128, 255, 0]);
  });

  it.each([
    ["uchar", [reds, greens, blues]],
    ["ushort", [[0, 1000, 65535], [129, 257, 514], [40000, 3, 9]]],
    ["float", [[0, 0.5, 1], [0.1, 0.7, 0.9], [0.25, 0.33, 0.66]]],
    ["double", [[0, 0.5, 1], [0.1, 0.7, 0.9], [0.25, 0.33, 0.66]]],
  ] as const)("gives the same bytes for ASCII and binary %s colours", (type, channels) => {
    const colors = channels.map((c) => [...c]);
    const binary = binaryPly([...xyzColumns, ...colorColumns(type, colors)]);
    const rows = xs.map((x, i) => [x, ys[i], zs[i], ...colors.map((c) => c[i])]);
    const ascii = asciiPly(rows, ["x", "y", "z", `${type} red`, `${type} green`, `${type} blue`]);
    expect(parsePlyFast(ascii)).toBeNull();
    expectSameArray(parsePly(ascii).rgb, parsePlyFast(binary)!.rgb);
  });
});

describe("parsePly normals", () => {
  // Point i has normal (nxs[i], nys[i], nzs[i]); the last point has none.
  const nxs = [1, -0.6, 0];
  const nys = [0, 0.8, 0];
  const nzs = [0, 0, 0];
  const expectedNormals = [1, 0, 0, -0.6, 0.8, 0, 0, 0, 0].map(Math.fround);
  const names = ["nx", "ny", "nz"];
  const normalColumns = (type: ColumnType): Column[] =>
    [nxs, nys, nzs].map((values, i) => ({ name: names[i], type, values }));
  const intensityColumn: Column = { name: "intensity", type: "float", values: is };

  /** Checks both paths give the expected normals, positions and intensity. */
  function expectNormalsOnBothPaths(buffer: ArrayBuffer): void {
    const fast = parsePlyFast(buffer);
    expect(fast, "expected the fast path").not.toBeNull();
    for (const parsed of [fast!, parsePlyFallback(buffer)]) {
      expect(Array.from(parsed.normals!)).toEqual(expectedNormals);
      expect(Array.from(parsed.positions)).toEqual(expectedPositions);
      expect(Array.from(parsed.intensity!)).toEqual(is);
    }
  }

  it.each(["float", "double"] as const)("reads %s normals in mslam's order", (type) => {
    expectNormalsOnBothPaths(binaryPly([...xyzColumns, intensityColumn, ...normalColumns(type)]));
  });

  it("reads normals between xyz and intensity", () => {
    expectNormalsOnBothPaths(binaryPly([...xyzColumns, ...normalColumns("float"), intensityColumn]));
  });

  it.each(names)("returns null when %s is missing", (missing) => {
    const buffer = binaryPly([...xyzColumns, ...normalColumns("float").filter((c) => c.name !== missing)]);
    expect(parsePlyFast(buffer)!.normals).toBeNull();
    expect(parsePlyFallback(buffer).normals).toBeNull();
  });

  /** The normals of a file with the given ones, after checking both paths give the same bits. */
  function normalsOfBothPaths(type: ColumnType, normals: number[][]): Float32Array {
    const columns = names.map((name, axis) => ({ name, type, values: normals.map((n) => n[axis]) }));
    const buffer = binaryPly([...xyzColumns, ...columns]);
    const fast = parsePlyFast(buffer)!.normals!;
    expectSameArray(parsePlyFallback(buffer).normals, fast);
    return fast;
  }

  it.each(["float", "double"] as const)("scales %s normals to unit length", (type) => {
    const normals = normalsOfBothPaths(type, [[2, 0, 0], [0, -3, 4], [0, 0, 0.5]]);
    expectSameArray(normals, new Float32Array([1, 0, 0, 0, -0.6, 0.8, 0, 0, 1]));
  });

  it("gives 0 0 0 for a normal that is not finite", () => {
    const normals = normalsOfBothPaths("float", [
      [Number.NaN, 0, 1],
      [0, Number.POSITIVE_INFINITY, 0],
      [1, 0, Number.NEGATIVE_INFINITY],
    ]);
    expectSameArray(normals, new Float32Array(9));
  });

  it("keeps the bits of a normal that is already unit length", () => {
    // Unit in float32 only up to rounding, as mslam writes them.
    const unit = new Float32Array([1, 2, 3, -5, 1, 7, 0.3, -0.4, 0.5]);
    for (let i = 0; i < 9; i += 3) {
      const length = Math.hypot(unit[i], unit[i + 1], unit[i + 2]);
      for (let k = 0; k < 3; k += 1) unit[i + k] /= length;
    }
    const rows = [0, 3, 6].map((i) => Array.from(unit.subarray(i, i + 3)));
    expectSameArray(normalsOfBothPaths("float", rows), unit);
  });

  it("keeps one normal per vertex next to face colours", () => {
    const columns = [...xyzColumns, intensityColumn, ...normalColumns("float")];
    for (const [format, buffer] of colouredFaceFiles(columns)) {
      const parsed = parsePly(buffer);
      // ASCII is read as double and stored as float32, as the expectation is.
      expect(Array.from(parsed.normals!), format).toEqual(expectedNormals);
      expect(Array.from(parsed.positions), format).toEqual(expectedPositions);
    }
  });
});

/** A face element of one triangle with its own colour, for the header and the two body formats. */
const colouredFaceHeader =
  "element face 1\nproperty list uchar int vertex_indices\n" +
  "property uchar red\nproperty uchar green\nproperty uchar blue\n";

function appendBytes(buffer: ArrayBuffer, tail: Uint8Array): ArrayBuffer {
  const bytes = new Uint8Array(buffer.byteLength + tail.length);
  bytes.set(new Uint8Array(buffer));
  bytes.set(tail, buffer.byteLength);
  return toArrayBuffer(bytes);
}

/** A meshed cloud in binary and ASCII: one triangle with a colour of its own, corners in reverse order. */
function colouredFaceFiles(vertexColumns: Column[]): [string, ArrayBuffer][] {
  const face = new Uint8Array(1 + 3 * 4 + 3);
  const view = new DataView(face.buffer);
  face[0] = 3;
  [2, 1, 0].forEach((index, i) => view.setInt32(1 + i * 4, index, true));
  face.set([9, 8, 7], 13);

  const rows = xs.map((_, i) => vertexColumns.map((c) => c.values[i]));
  const props = vertexColumns.map((c) => `${c.type} ${c.name}`);
  return [
    ["binary", appendBytes(binaryPly(vertexColumns, colouredFaceHeader), face)],
    ["ASCII", asciiPly(rows, props, colouredFaceHeader, "3 2 1 0 9 8 7\n")],
  ];
}

describe("parsePly files with faces", () => {
  const intensityColumn: Column = { name: "intensity", type: "float", values: is };

  it("does not take the face colours for vertex colours", () => {
    for (const [format, buffer] of colouredFaceFiles([...xyzColumns, intensityColumn])) {
      const parsed = parsePly(buffer);
      expect(parsed.rgb, format).toBeNull();
      expect(Array.from(parsed.positions), format).toEqual(expectedPositions);
      expect(Array.from(parsed.intensity!), format).toEqual(is);
    }
  });

  it("keeps one position, intensity and colour per vertex next to face colours", () => {
    const columns = [...xyzColumns, intensityColumn, ...colorColumns("uchar", [reds, greens, blues])];
    for (const [format, buffer] of colouredFaceFiles(columns)) {
      const parsed = parsePly(buffer);
      expect(Array.from(parsed.rgb!), format).toEqual(expectedRgb);
      expect(Array.from(parsed.positions), format).toEqual(expectedPositions);
      expect(Array.from(parsed.intensity!), format).toEqual(is);
    }
  });

  it("keeps one position per vertex next to face texture coordinates", () => {
    const rows = xs.map((x, i) => [x, ys[i], zs[i], reds[i], greens[i], blues[i]]);
    const buffer = asciiPly(
      rows,
      ["x", "y", "z", "uchar red", "uchar green", "uchar blue"],
      "element face 1\nproperty list uchar int vertex_indices\nproperty list uchar float texcoord\n",
      "3 2 1 0 6 0 0 1 0 1 1\n",
    );
    const parsed = parsePly(buffer);
    expect(Array.from(parsed.positions)).toEqual(expectedPositions);
    expect(Array.from(parsed.rgb!)).toEqual(expectedRgb);
  });
});
