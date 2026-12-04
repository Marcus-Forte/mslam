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
} from "three";
import { rainbowInto } from "../colormap";
import type { PointSizeLimits } from "./pointSize";

export type ColorMode = "height" | "intensity";

type Floats = Float32Array<ArrayBuffer>;
type Bytes = Uint8Array<ArrayBuffer>;

/** Height range of the colour scale, metres (the floor and the ceilings of the test rooms). */
const HEIGHT_MIN = -0.5;
const HEIGHT_MAX = 2.5;

/** Map points with a per-point colour that can be recomputed when the colour mode changes. */
export class MapLayer {
  readonly points: Points<BufferGeometry, PointsMaterial>;
  private readonly geometry = new BufferGeometry();
  private positions: Floats = new Float32Array(0);
  private colors: Bytes = new Uint8Array(0);
  private intensities: Floats = new Float32Array(0);
  private count = 0;
  private mode: ColorMode = "height";
  private positionAttribute = new BufferAttribute(this.positions, 3);
  private colorAttribute = new BufferAttribute(this.colors, 3, true);

  /** `size` is the world size (m) of a point, attenuated with distance and clamped by `limits` on screen. */
  constructor(size: number, limits: PointSizeLimits) {
    const material = new PointsMaterial({ size, vertexColors: true, sizeAttenuation: true });
    limits.apply(material);
    this.points = new Points(this.geometry, material);
    this.points.frustumCulled = false;
    this.useArrays();
  }

  get pointCount(): number {
    return this.count;
  }

  setMode(mode: ColorMode): void {
    this.mode = mode;
    for (let i = 0; i < this.count; i += 1) this.colorize(i);
    this.colorAttribute.needsUpdate = true;
  }

  /** Appends points given as x, y, z, intensity (4 floats each). */
  append(xyzi: Float32Array): void {
    const added = xyzi.length / 4;
    if (added === 0) return;
    const needed = this.count + added;
    const grown = needed > this.intensities.length;
    if (grown) {
      const capacity = Math.max(needed, this.intensities.length * 2, 1024);
      this.positions = grow(this.positions, capacity * 3);
      this.colors = grow(this.colors, capacity * 3);
      this.intensities = grow(this.intensities, capacity);
    }
    for (let i = 0; i < added; i += 1) {
      const index = this.count + i;
      this.positions[index * 3] = xyzi[i * 4];
      this.positions[index * 3 + 1] = xyzi[i * 4 + 1];
      this.positions[index * 3 + 2] = xyzi[i * 4 + 2];
      this.intensities[index] = xyzi[i * 4 + 3];
      this.colorize(index);
    }
    const first = this.count;
    this.count = needed;
    if (grown) {
      this.useArrays();
    } else {
      this.positionAttribute.addUpdateRange(first * 3, added * 3);
      this.colorAttribute.addUpdateRange(first * 3, added * 3);
    }
    this.positionAttribute.needsUpdate = true;
    this.colorAttribute.needsUpdate = true;
    this.geometry.setDrawRange(0, this.count);
  }

  clear(): void {
    this.count = 0;
    this.geometry.setDrawRange(0, 0);
  }

  private colorize(index: number): void {
    const value = this.mode === "height"
      ? (this.positions[index * 3 + 2] - HEIGHT_MIN) / (HEIGHT_MAX - HEIGHT_MIN)
      : this.intensities[index] / 255;
    rainbowInto(Number.isFinite(value) ? value : 0, this.colors, index * 3);
  }

  /** Hands the (possibly reallocated) arrays to new GPU attributes. */
  private useArrays(): void {
    this.positionAttribute = new BufferAttribute(this.positions, 3);
    this.colorAttribute = new BufferAttribute(this.colors, 3, true);
    this.geometry.setAttribute("position", this.positionAttribute);
    this.geometry.setAttribute("color", this.colorAttribute);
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
