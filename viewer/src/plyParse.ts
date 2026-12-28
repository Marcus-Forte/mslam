import { PLYLoader } from "three/examples/jsm/loaders/PLYLoader.js";

export type ParsedPly = {
  positions: Float32Array;
  /** Per-point intensity, or null when the file has no `intensity` property. */
  intensity: Float32Array | null;
  /**
   * Surface normals, 3 per point: unit vectors (their sign means nothing), or
   * 0 0 0 where there is none; null unless the vertices have nx, ny and nz.
   */
  normals: Float32Array | null;
  /** 3 bytes per point, the file's sRGB values; null unless the vertices have all three channels. */
  rgb: Uint8Array | null;
};

type Reader = (view: DataView, offset: number) => number;

type ScalarType = { size: number; read: Reader };

// Little-endian readers, keyed by every spelling PLYLoader accepts.
const rd = {
  i8: { size: 1, read: (v: DataView, o: number) => v.getInt8(o) },
  u8: { size: 1, read: (v: DataView, o: number) => v.getUint8(o) },
  i16: { size: 2, read: (v: DataView, o: number) => v.getInt16(o, true) },
  u16: { size: 2, read: (v: DataView, o: number) => v.getUint16(o, true) },
  i32: { size: 4, read: (v: DataView, o: number) => v.getInt32(o, true) },
  u32: { size: 4, read: (v: DataView, o: number) => v.getUint32(o, true) },
  f32: { size: 4, read: (v: DataView, o: number) => v.getFloat32(o, true) },
  f64: { size: 8, read: (v: DataView, o: number) => v.getFloat64(o, true) },
} satisfies Record<string, ScalarType>;

const SCALAR_TYPES: Record<string, ScalarType> = {
  char: rd.i8, int8: rd.i8,
  uchar: rd.u8, uint8: rd.u8,
  short: rd.i16, int16: rd.i16,
  ushort: rd.u16, uint16: rd.u16,
  int: rd.i32, int32: rd.i32,
  uint: rd.u32, uint32: rd.u32,
  float: rd.f32, float32: rd.f32,
  double: rd.f64, float64: rd.f64,
};

/** A header property; `type` is null for list properties and unknown scalar types. */
type HeaderProp = { name: string; type: ScalarType | null };
type HeaderElement = { name: string; count: number; props: HeaderProp[] };
type PlyHeader = { format: string; bodyStart: number; elements: HeaderElement[] };

type FastProp = { name: string; type: ScalarType; offset: number };
type FastLayout = { count: number; stride: number; bodyStart: number; props: FastProp[] };

const HEADER_SCAN_BYTES = 1 << 20;
const latin1 = new TextDecoder("latin1");

/** The header of any PLY file, or null when there is none to make sense of. */
function parseHeader(bytes: Uint8Array): PlyHeader | null {
  const text = latin1.decode(bytes.subarray(0, Math.min(bytes.length, HEADER_SCAN_BYTES)));
  // Any line ending PLYLoader accepts, so both paths see the same header.
  const m = /(?:^|[\r\n])end_header(\r\n|\r|\n)/.exec(text);
  if (!m) return null;
  const bodyStart = m.index + m[0].length;
  const lines = text.slice(0, m.index + m[0].indexOf("end_header")).split(/\r\n|\r|\n/);
  if (lines[0] !== "ply") return null;

  let format = "";
  const elements: HeaderElement[] = [];

  for (let li = 1; li < lines.length; li += 1) {
    const tok = lines[li].trim().split(/\s+/);
    switch (tok[0]) {
      case "format":
        format = tok[1];
        break;
      case "element":
        elements.push({ name: tok[1], count: Number(tok[2]), props: [] });
        break;
      case "property": {
        const element = elements[elements.length - 1];
        if (!element) return null;
        // `property <type> <name>`; list properties have 5 tokens.
        const type = tok.length === 3 ? (SCALAR_TYPES[tok[1]] ?? null) : null;
        element.props.push({ name: tok[tok.length - 1], type });
        break;
      }
      default:
        break; // comment, obj_info, blank
    }
  }

  return { format, bodyStart, elements };
}

/**
 * The layout mslam writes (binary little-endian, a single `vertex` element,
 * scalar properties). Returns null for anything else so the caller can fall
 * back to PLYLoader.
 */
function fastLayout(header: PlyHeader): FastLayout | null {
  if (header.format !== "binary_little_endian" || header.elements.length !== 1) return null;
  const { name, count, props: declared } = header.elements[0];
  if (name !== "vertex" || !Number.isInteger(count) || count < 0) return null;

  let stride = 0;
  const props: FastProp[] = [];
  const seen = new Set<string>();
  for (const { name: propName, type } of declared) {
    if (!type || seen.has(propName)) return null;
    seen.add(propName);
    props.push({ name: propName, type, offset: stride });
    stride += type.size;
  }

  if (!seen.has("x") || !seen.has("y") || !seen.has("z")) return null;
  return { count, stride, bodyStart: header.bodyStart, props };
}

// PLYLoader's aliases, in its order of preference.
const COLOR_ALIASES = [
  ["red", "diffuse_red", "r", "diffuse_r"],
  ["green", "diffuse_green", "g", "diffuse_g"],
  ["blue", "diffuse_blue", "b", "diffuse_b"],
];

function findAlias<P extends HeaderProp>(props: P[], aliases: string[]): P | undefined {
  for (const alias of aliases) {
    const prop = props.find((p) => p.name === alias && p.type !== null);
    if (prop) return prop;
  }
  return undefined;
}

/** The red, green and blue properties of an element, or null unless all three exist. */
function findColorProps<P extends HeaderProp>(props: P[]): P[] | null {
  const found = COLOR_ALIASES.map((aliases) => findAlias(props, aliases));
  return found.every((p) => p !== undefined) ? (found as P[]) : null;
}

/** One colour channel: its declared type and the value of point `i` as stored. */
type Channel = { type: ScalarType; value: (i: number) => number };

const isFloating = (type: ScalarType): boolean => type === rd.f32 || type === rd.f64;

/**
 * Converts three channels to bytes. ushort spans 0..65535; floating channels
 * are 0..1 when none of their finite values exceeds 1; everything else is
 * already 0..255. Out of range values are clamped and NaN gives 0.
 */
function toRgbBytes(count: number, channels: Channel[]): Uint8Array {
  const unitRange = channels.every(({ type, value }) => {
    if (!isFloating(type)) return true;
    for (let i = 0; i < count; i += 1) {
      const v = value(i);
      if (v > 1 && v !== Number.POSITIVE_INFINITY) return false;
    }
    return true;
  });

  const rgb = new Uint8Array(count * 3);
  channels.forEach(({ type, value }, channel) => {
    const scale = type === rd.u16 ? 1 / 257 : isFloating(type) && unitRange ? 255 : 1;
    for (let i = 0; i < count; i += 1) {
      const v = value(i) * scale;
      rgb[i * 3 + channel] = v > 0 ? Math.min(255, Math.round(v)) : 0; // NaN fails v > 0
    }
  });
  return rgb;
}

function readRgbFast(buffer: ArrayBuffer, layout: FastLayout): Uint8Array | null {
  const colors = findColorProps(layout.props);
  if (!colors) return null;
  const { count, stride, bodyStart } = layout;

  if (colors.every((p) => p.type === rd.u8)) {
    const [r, g, b] = colors;
    const bytes = new Uint8Array(buffer, bodyStart);
    const rgb = new Uint8Array(count * 3);
    for (let i = 0, base = 0; i < count; i += 1, base += stride) {
      rgb[i * 3] = bytes[base + r.offset];
      rgb[i * 3 + 1] = bytes[base + g.offset];
      rgb[i * 3 + 2] = bytes[base + b.offset];
    }
    return rgb;
  }

  const view = new DataView(buffer, bodyStart);
  return toRgbBytes(
    count,
    colors.map(({ type, offset }) => ({
      type,
      // PLYLoader hands doubles over as float32; round alike so both paths agree.
      value: (i: number) => Math.fround(type.read(view, i * stride + offset)),
    })),
  );
}

/** Three scalar properties of every point, interleaved (x y z, or nx ny nz). */
function readTriples(view: DataView, { count, stride }: FastLayout, [a, b, c]: FastProp[]): Float32Array {
  const out = new Float32Array(count * 3);
  if ([a, b, c].every((p) => p.type === rd.f32)) {
    for (let i = 0, base = 0; i < count; i += 1, base += stride) {
      out[i * 3] = view.getFloat32(base + a.offset, true);
      out[i * 3 + 1] = view.getFloat32(base + b.offset, true);
      out[i * 3 + 2] = view.getFloat32(base + c.offset, true);
    }
  } else {
    const ra = a.type.read, rb = b.type.read, rc = c.type.read;
    for (let i = 0, base = 0; i < count; i += 1, base += stride) {
      out[i * 3] = ra(view, base + a.offset);
      out[i * 3 + 1] = rb(view, base + b.offset);
      out[i * 3 + 2] = rc(view, base + c.offset);
    }
  }
  return out;
}

const NORMAL_NAMES = ["nx", "ny", "nz"];

/**
 * Makes the file's normals what ParsedPly promises, in place. A normal is a
 * direction, so its length is dropped; one that is zero or not finite becomes
 * 0 0 0. One that is already unit keeps its exact values.
 */
function toUnitNormals(normals: Float32Array): Float32Array {
  for (let i = 0; i < normals.length; i += 3) {
    const x = normals[i], y = normals[i + 1], z = normals[i + 2];
    const squared = x * x + y * y + z * z;
    if (Math.abs(squared - 1) <= 1e-5) continue;
    // NaN fails both comparisons, an infinite component the second.
    const scale = squared > 0 && squared < Number.POSITIVE_INFINITY ? 1 / Math.sqrt(squared) : 0;
    normals[i] = scale ? x * scale : 0;
    normals[i + 1] = scale ? y * scale : 0;
    normals[i + 2] = scale ? z * scale : 0;
  }
  return normals;
}

/** Fast path: fills typed arrays straight from a DataView. Null when not applicable. */
export function parsePlyFast(buffer: ArrayBuffer): ParsedPly | null {
  const header = parseHeader(new Uint8Array(buffer));
  const layout = header && fastLayout(header);
  if (!layout) return null;

  const { count, stride, bodyStart, props } = layout;
  if (bodyStart + count * stride > buffer.byteLength) {
    throw new Error("PLY body is shorter than the header declares");
  }

  const find = (name: string): FastProp | undefined => props.find((p) => p.name === name);
  const pi = find("intensity");
  const normalProps = NORMAL_NAMES.map(find).filter((p) => p !== undefined);

  const view = new DataView(buffer, bodyStart);
  const positions = readTriples(view, layout, [find("x")!, find("y")!, find("z")!]);
  const normals =
    normalProps.length === 3 ? toUnitNormals(readTriples(view, layout, normalProps)) : null;

  const intensity = pi ? new Float32Array(count) : null;
  if (pi && intensity) {
    if (pi.type === rd.f32) {
      for (let i = 0, base = pi.offset; i < count; i += 1, base += stride) {
        intensity[i] = view.getFloat32(base, true);
      }
    } else {
      const ri = pi.type.read;
      for (let i = 0, base = pi.offset; i < count; i += 1, base += stride) {
        intensity[i] = ri(view, base);
      }
    }
  }

  return { positions, intensity, normals, rgb: readRgbFast(buffer, layout) };
}

/** Generic path: PLYLoader handles ASCII, big-endian, faces, lists, ... */
export function parsePlyFallback(buffer: ArrayBuffer): ParsedPly {
  const header = parseHeader(new Uint8Array(buffer));
  const vertex = header?.elements.find((e) => e.name === "vertex");
  const colors = vertex ? findColorProps(vertex.props) : null;
  // A face element with colours or texture coordinates makes PLYLoader expand
  // `position` to one entry per face corner, but not the custom attributes:
  // then read the positions as a custom one too, so all stay one per vertex.
  const expandsPositions = header?.elements.some(
    (e) => e.name === "face" && (findColorProps(e.props) || e.props.some((p) => p.name === "texcoord")),
  );

  // PLYLoader's own `color` is linearised and always divided by 255, so the raw
  // values are read as a custom attribute instead.
  const mapping: Record<string, string[]> = { intensity: ["intensity"] };
  if (colors) mapping.rawRgb = colors.map((p) => p.name);
  // Not PLYLoader's own `normal`, which it expands like `position`. The key must
  // not be `normals`: PLYLoader collects its own under that name.
  const hasNormals = NORMAL_NAMES.every((name) => vertex?.props.some((p) => p.name === name && p.type));
  if (hasNormals) mapping.rawNormals = NORMAL_NAMES;
  if (vertex && expandsPositions) {
    mapping.vertexPosition = ["x", "y", "z"].map(
      (axis) => findAlias(vertex.props, [axis, `p${axis}`, `pos${axis}`])?.name ?? axis,
    );
  }

  const loader = new PLYLoader();
  loader.setCustomPropertyNameMapping(mapping);
  const geometry = loader.parse(buffer);

  const position = geometry.getAttribute(mapping.vertexPosition ? "vertexPosition" : "position");
  if (!position || position.count === 0) {
    geometry.dispose();
    throw new Error("PLY contains no vertices");
  }
  const positions = position.array as Float32Array;
  const intensityAttr = geometry.getAttribute("intensity");
  // PLYLoader fills the custom attribute with NaN (undefined) when the file has
  // no `intensity` property; treat that as "no intensity".
  const intensity = intensityAttr ? (intensityAttr.array as Float32Array) : null;
  const raw = colors ? (geometry.getAttribute("rawRgb").array as Float32Array) : null;
  const normals = hasNormals
    ? toUnitNormals(geometry.getAttribute("rawNormals").array as Float32Array)
    : null;
  const result: ParsedPly = {
    positions,
    normals,
    intensity: intensity && intensity.some((v) => !Number.isNaN(v)) ? intensity : null,
    rgb:
      colors && raw
        ? toRgbBytes(
            position.count,
            colors.map((p, channel) => ({ type: p.type!, value: (i: number) => raw[i * 3 + channel] })),
          )
        : null,
  };
  geometry.dispose();
  return result;
}

export function parsePly(buffer: ArrayBuffer): ParsedPly {
  const fast = parsePlyFast(buffer);
  if (fast) {
    if (fast.positions.length === 0) throw new Error("PLY contains no vertices");
    return fast;
  }
  return parsePlyFallback(buffer);
}
