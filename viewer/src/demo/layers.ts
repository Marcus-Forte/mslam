// The scene layers of the demo: the accumulated map (grows as the SLAM publishes increments), the
// trajectory, and the current scan. Map and trajectory grow their GPU buffers by doubling and upload
// only the new range each frame.

import {
  BufferAttribute,
  BufferGeometry,
  Line,
  LineBasicMaterial,
  Points,
  PointsMaterial,
  Vector3,
} from "three";
import {
  colorSetting, DEFAULT_COLOR_MODE, DEFAULT_RANGE, GREY_FLOOR, HEIGHT_MAX, HEIGHT_MIN, NO_HIGHLIGHT, withMapColor,
  type ColorMode, type ReflectivityRange,
} from "./mapColor";
import type { PointSizeLimits } from "./pointSize";

type Floats = Float32Array<ArrayBuffer>;
type Bytes = Uint8Array<ArrayBuffer>;

/**
 * Map points: position (3 floats) and reflectivity (one normalized byte) per point, 13 bytes. The colour is
 * computed by the vertex shader (mapColor.ts) from the mode and range uniforms, so changing them touches
 * no point.
 */
export class MapLayer {
  readonly points: Points<BufferGeometry, PointsMaterial>;
  private readonly geometry = new BufferGeometry();
  private readonly colorUniforms = {
    uColorMode: { value: 0 },
    uRangeMax: { value: 255 },
    uHighlightAbove: { value: NO_HIGHLIGHT },
    uHighlight: { value: new Vector3(255, 255, 255) },
    uHeightMin: { value: HEIGHT_MIN },
    uHeightMax: { value: HEIGHT_MAX },
    uGreyFloor: { value: GREY_FLOOR },
  };
  private positions: Floats = new Float32Array(0);
  private reflectivities: Bytes = new Uint8Array(0);
  private count = 0;
  private positionAttribute = new BufferAttribute(this.positions, 3);
  private reflectivityAttribute = new BufferAttribute(this.reflectivities, 1, true);

  /** `size` is the world size (m) of a point, attenuated with distance and clamped by `limits` on screen. */
  constructor(size: number, limits: PointSizeLimits) {
    const material = new PointsMaterial({ size, sizeAttenuation: true });
    // One hook for both: the screen-space size clamp and the colour.
    material.onBeforeCompile = (shader) => {
      limits.install(shader);
      Object.assign(shader.uniforms, this.colorUniforms);
      const colored = withMapColor(shader.vertexShader, shader.fragmentShader);
      shader.vertexShader = colored.vertex;
      shader.fragmentShader = colored.fragment;
    };
    this.points = new Points(this.geometry, material);
    this.points.frustumCulled = false;
    this.setColor(DEFAULT_COLOR_MODE, DEFAULT_RANGE);
    this.useArrays();
  }

  get pointCount(): number {
    return this.count;
  }

  /** A uniform change: no point is visited. */
  setColor(mode: ColorMode, range: ReflectivityRange): void {
    const setting = colorSetting(mode, range);
    this.colorUniforms.uColorMode.value = setting.mode;
    this.colorUniforms.uRangeMax.value = setting.rangeMax;
    this.colorUniforms.uHighlightAbove.value = setting.highlightAbove;
    this.colorUniforms.uHighlight.value.set(setting.highlight[0], setting.highlight[1], setting.highlight[2]);
  }

  /** Appends points given as x, y, z, intensity (4 floats each). */
  append(xyzi: Float32Array): void {
    const added = xyzi.length / 4;
    if (added === 0) return;
    const needed = this.count + added;
    const grown = needed > this.reflectivities.length;
    if (grown) {
      const capacity = Math.max(needed, this.reflectivities.length * 2, 1024);
      this.positions = grow(this.positions, capacity * 3);
      this.reflectivities = grow(this.reflectivities, capacity);
    }
    for (let i = 0; i < added; i += 1) {
      const index = this.count + i;
      this.positions[index * 3] = xyzi[i * 4];
      this.positions[index * 3 + 1] = xyzi[i * 4 + 1];
      this.positions[index * 3 + 2] = xyzi[i * 4 + 2];
      // The Mid360 reports 0 to 255 (an integer; a voxel average is rounded). Stored as one byte.
      this.reflectivities[index] = Math.round(Math.max(0, Math.min(255, xyzi[i * 4 + 3])));
    }
    const first = this.count;
    this.count = needed;
    if (grown) {
      this.useArrays();
    } else {
      this.positionAttribute.addUpdateRange(first * 3, added * 3);
      this.reflectivityAttribute.addUpdateRange(first, added);
    }
    this.positionAttribute.needsUpdate = true;
    this.reflectivityAttribute.needsUpdate = true;
    this.geometry.setDrawRange(0, this.count);
  }

  clear(): void {
    this.count = 0;
    this.geometry.setDrawRange(0, 0);
  }

  /** Hands the (possibly reallocated) arrays to new GPU attributes. */
  private useArrays(): void {
    this.positionAttribute = new BufferAttribute(this.positions, 3);
    this.reflectivityAttribute = new BufferAttribute(this.reflectivities, 1, true);
    this.geometry.setAttribute("position", this.positionAttribute);
    this.geometry.setAttribute("reflectivity", this.reflectivityAttribute);
    this.geometry.setDrawRange(0, this.count);
  }
}

/** The sensor path: one vertex per registered scan. */
export class TrailLayer {
  readonly line: Line<BufferGeometry, LineBasicMaterial>;
  private readonly geometry = new BufferGeometry();
  private positions: Floats = new Float32Array(0);
  private attribute = new BufferAttribute(this.positions, 3);
  private count = 0;

  constructor() {
    this.line = new Line(this.geometry, new LineBasicMaterial({ color: "#8ecae6" }));
    this.line.frustumCulled = false;
    this.geometry.setAttribute("position", this.attribute);
  }

  add(x: number, y: number, z: number): void {
    if ((this.count + 1) * 3 > this.positions.length) {
      this.positions = grow(this.positions, Math.max(3072, this.positions.length * 2));
      this.attribute = new BufferAttribute(this.positions, 3);
      this.geometry.setAttribute("position", this.attribute);
    } else {
      this.attribute.addUpdateRange(this.count * 3, 3);
    }
    this.positions[this.count * 3] = x;
    this.positions[this.count * 3 + 1] = y;
    this.positions[this.count * 3 + 2] = z;
    this.count += 1;
    this.attribute.needsUpdate = true;
    this.geometry.setDrawRange(0, this.count);
  }

  clear(): void {
    this.count = 0;
    this.geometry.setDrawRange(0, 0);
  }
}

/** The last processed scan, in the map frame, drawn over the map. */
export class ScanLayer {
  readonly points: Points<BufferGeometry, PointsMaterial>;
  private readonly geometry = new BufferGeometry();

  constructor(size: number, color: string, limits: PointSizeLimits) {
    const material = new PointsMaterial({ size, color, sizeAttenuation: true });
    limits.apply(material);
    this.points = new Points(this.geometry, material);
    this.points.frustumCulled = false;
  }

  /** Replaces the scan with points given as x, y, z, intensity. */
  set(xyzi: Float32Array): void {
    const xyz = new Float32Array((xyzi.length / 4) * 3);
    for (let i = 0; i < xyzi.length / 4; i += 1) {
      xyz[i * 3] = xyzi[i * 4];
      xyz[i * 3 + 1] = xyzi[i * 4 + 1];
      xyz[i * 3 + 2] = xyzi[i * 4 + 2];
    }
    this.geometry.setAttribute("position", new BufferAttribute(xyz, 3));
  }

  clear(): void {
    this.geometry.setAttribute("position", new BufferAttribute(new Float32Array(0), 3));
  }
}

/** A larger copy of `source` (its contents first, the rest zero). */
function grow(source: Floats, length: number): Floats;
function grow(source: Bytes, length: number): Bytes;
function grow(source: Floats | Bytes, length: number): Floats | Bytes {
  const target: Floats | Bytes = source instanceof Float32Array
    ? new Float32Array(length)
    : new Uint8Array(length);
  target.set(source.subarray(0, Math.min(source.length, length)));
  return target;
}
