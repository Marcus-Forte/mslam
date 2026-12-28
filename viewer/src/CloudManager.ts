import {
  BufferAttribute,
  BufferGeometry,
  Group,
  PerspectiveCamera,
  Points,
  PointsMaterial,
  Raycaster,
  Sphere,
  Vector2,
  Vector3,
} from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { createCloudListEntry, type CloudListActions, type ColorMode } from "./CloudListEntry";
import { NameTooltip } from "./nameTooltip";
import { createNormalArrows, type NormalArrows } from "./normalArrows";
import { PlyLoaderClient } from "./PlyLoaderClient";
import { PointPicker } from "./pick";
import { discardOutsideDisc } from "./roundPoints";

/** The per-point colours of a cloud by the mode that shows them; null when the file has none. */
type ColorSources = Record<Exclude<ColorMode, "flat">, Uint8Array | null>;

/** three reads `defines` from any material, but its types only declare it on some. */
type CloudMaterial = PointsMaterial & { defines?: Record<string, string> };

export type CloudEntry = {
  id: number;
  name: string;
  mesh: Points<BufferGeometry, CloudMaterial>;
  geometry: BufferGeometry;
  colorMode: ColorMode;
  colorSources: ColorSources;
  /** 3 per point, null when the file has none. */
  normals: Float32Array | null;
  hasNormals: boolean;
  /** A child of `mesh`, made when first switched on. */
  normalArrows: NormalArrows | null;
  flatColor: string;
  pointSize: number;
  visible: boolean;
  pointCount: number;
  element: HTMLElement;
};

/** A cloud before its list entry exists. */
type Cloud = Omit<CloudEntry, "element">;

const PRESET_COLORS = [
  "#e57b45", "#2470a8", "#4caf50", "#9c27b0",
  "#ff9800", "#00bcd4", "#f44336", "#795548",
];
const DEFAULT_POINT_SIZE = 0.04;
/** Set in `material.defines` to write vertex colours without output encoding. */
const RAW_COLOR_DEFINE = "RAW_VERTEX_COLOR";

function applyCloudColor(entry: Cloud): void {
  const material = entry.mesh.material;
  const colors = entry.colorMode === "flat" ? null : entry.colorSources[entry.colorMode];
  if (colors) {
    material.color.setRGB(1, 1, 1);
    // One attribute (one GPU buffer) for both sources: same type and length, so
    // swapping the array re-uploads in place.
    const attribute = entry.geometry.getAttribute("color") as BufferAttribute;
    if (attribute.array !== colors) {
      attribute.array = colors;
      attribute.needsUpdate = true;
    }
  } else {
    material.color.set(entry.flatColor);
  }
  // Toggling vertexColors or the define changes the program; a colour change is only a uniform.
  const useVertexColors = colors !== null;
  const rawColors = useVertexColors && entry.colorMode === "rgb";
  if (
    material.vertexColors !== useVertexColors ||
    (material.defines?.[RAW_COLOR_DEFINE] !== undefined) !== rawColors
  ) {
    material.vertexColors = useVertexColors;
    material.defines = rawColors ? { [RAW_COLOR_DEFINE]: "" } : {};
    material.needsUpdate = true;
  }
}

/** Round points; vertex colours that are already sRGB can skip the output encoding. */
function createCloudMaterial(size: number): CloudMaterial {
  const material: CloudMaterial = new PointsMaterial({ size, sizeAttenuation: true });
  material.onBeforeCompile = (shader) => {
    shader.fragmentShader = discardOutsideDisc(shader.fragmentShader)
      // File colours are already sRGB. The EDL path never encodes them (linear
      // target, copied as is); drawing straight to the canvas must not either.
      .replace(
        "#include <colorspace_fragment>",
        `#ifndef ${RAW_COLOR_DEFINE}\n#include <colorspace_fragment>\n#endif`,
      );
  };
  return material;
}

function boundingSphereOf(geometry: BufferGeometry): Sphere | null {
  if (geometry.boundingSphere === null) geometry.computeBoundingSphere();
  return geometry.boundingSphere;
}

export class CloudManager {
  private readonly group = new Group();
  private readonly loader = new PlyLoaderClient();
  private readonly raycaster = new Raycaster();
  private readonly pointer = new Vector2();
  private readonly picker = new PointPicker();
  private readonly nameTooltip = new NameTooltip();
  private readonly focusDir = new Vector3(1, -1, 0.75).normalize();
  private readonly clouds: CloudEntry[] = [];
  private readonly listEl: HTMLDivElement;
  private readonly emptyEl: HTMLElement;
  private readonly countEl: HTMLElement;
  private readonly totalEl: HTMLElement;
  private nextId = 0;

  constructor(
    private readonly camera: PerspectiveCamera,
    private readonly controls: OrbitControls,
    listEl: HTMLDivElement,
    emptyEl: HTMLElement,
    countEl: HTMLElement,
    totalEl: HTMLElement,
    private readonly requestRender: () => void,
  ) {
    this.listEl = listEl;
    this.emptyEl = emptyEl;
    this.countEl = countEl;
    this.totalEl = totalEl;
    this.raycaster.params.Points.threshold = 0.03;
  }

  get sceneGroup(): Group {
    return this.group;
  }

  add(file: File): void {
    this.loader.load(file).then(({ positions, intensityColors, rgb, normals }) => {
      const geometry = new BufferGeometry();
      geometry.setAttribute("position", new BufferAttribute(positions, 3));
      const initialColors = rgb ?? intensityColors;
      if (initialColors) {
        geometry.setAttribute("color", new BufferAttribute(initialColors, 3, true));
      }

      const id = this.nextId++;
      const material = createCloudMaterial(DEFAULT_POINT_SIZE);
      const mesh = new Points(geometry, material);
      this.group.add(mesh);

      const cloud: Cloud = {
        id,
        name: file.name,
        mesh,
        geometry,
        colorMode: rgb ? "rgb" : intensityColors ? "intensity" : "flat",
        colorSources: { rgb, intensity: intensityColors },
        normals,
        hasNormals: normals !== null,
        normalArrows: null,
        flatColor: PRESET_COLORS[id % PRESET_COLORS.length],
        pointSize: DEFAULT_POINT_SIZE,
        visible: true,
        pointCount: positions.length / 3,
      };
      applyCloudColor(cloud);

      // The same object with its element, so that the entry's actions act on it.
      const entry: CloudEntry = Object.assign(cloud, {
        element: createCloudListEntry(cloud, this.nameTooltip, this.listActions(cloud)),
      });
      this.listEl.appendChild(entry.element);
      this.clouds.push(entry);
      this.updateStats();
      this.requestRender();
    }).catch((error: unknown) => {
      console.error(error);
      window.alert(`Failed to load ${file.name}. Check that the file is valid PLY.`);
    });
  }

  remove(id: number): void {
    const index = this.clouds.findIndex((c) => c.id === id);
    if (index === -1) {
      return;
    }

    const entry = this.clouds[index];
    this.group.remove(entry.mesh);
    entry.geometry.dispose();
    entry.mesh.material.dispose();
    entry.normalArrows?.geometry.dispose();
    entry.normalArrows?.material.dispose();
    this.nameTooltip.release(entry.element);
    entry.element.remove();
    this.clouds.splice(index, 1);
    this.updateStats();
    this.requestRender();
  }

  /**
   * Returns the point nearest the camera among those within the raycaster's
   * point threshold of the pick ray (same rule as Raycaster on Points), or null.
   */
  pickPoint(event: MouseEvent, canvas: HTMLCanvasElement): Vector3 | null {
    const rect = canvas.getBoundingClientRect();
    this.pointer.x = ((event.clientX - rect.left) / rect.width) * 2 - 1;
    this.pointer.y = -((event.clientY - rect.top) / rect.height) * 2 + 1;

    this.raycaster.setFromCamera(this.pointer, this.camera);
    return this.picker.pick(this.raycaster.ray, this.raycaster.params.Points.threshold, this.clouds);
  }

  private updateStats(): void {
    this.countEl.textContent = String(this.clouds.length);
    const total = this.clouds.reduce((sum, c) => sum + c.pointCount, 0);
    this.totalEl.textContent = new Intl.NumberFormat().format(total);
    this.emptyEl.hidden = this.clouds.length > 0;
    this.updateRaycasterThreshold();
  }

  private updateRaycasterThreshold(): void {
    const sizes = this.clouds.filter((c) => c.visible).map((c) => c.pointSize);
    const max = sizes.length > 0 ? Math.max(...sizes) : DEFAULT_POINT_SIZE;
    this.raycaster.params.Points.threshold = Math.max(max * 1.5, 0.02);
  }

  private focusOnCloud(cloud: Cloud): void {
    const sphere = boundingSphereOf(cloud.geometry);
    if (!sphere) {
      return;
    }

    const radius = Math.max(sphere.radius, 0.5);
    const framingDistance = Math.max(
      radius / Math.tan((this.camera.fov * Math.PI) / 360) * 1.15,
      1,
    );

    this.controls.target.copy(sphere.center);
    this.camera.position.copy(sphere.center).addScaledVector(this.focusDir, framingDistance);
    this.camera.near = Math.max(radius / 100, 0.01);
    this.camera.far = Math.max(radius * 50, 100);
    this.camera.updateProjectionMatrix();
    this.controls.update();
    this.requestRender();
  }

  private setNormalsVisible(cloud: Cloud, visible: boolean): void {
    if (!cloud.normalArrows) {
      if (!visible || !cloud.normals) return;
      const positions = cloud.geometry.getAttribute("position").array as Float32Array;
      cloud.normalArrows = createNormalArrows(positions, cloud.normals);
      cloud.mesh.add(cloud.normalArrows);
    }
    cloud.normalArrows.visible = visible;
    this.requestRender();
  }

  /** What the list entry's controls do to `cloud` and the scene. */
  private listActions(cloud: Cloud): CloudListActions {
    return {
      setVisible: (visible) => {
        cloud.visible = visible;
        cloud.mesh.visible = visible;
        this.updateRaycasterThreshold();
        this.requestRender();
      },
      setColorMode: (mode) => {
        cloud.colorMode = mode;
        applyCloudColor(cloud);
        this.requestRender();
      },
      setFlatColor: (color) => {
        cloud.flatColor = color;
        if (cloud.colorMode === "flat") {
          applyCloudColor(cloud);
          this.requestRender();
        }
      },
      setPointSize: (size) => {
        cloud.pointSize = size;
        cloud.mesh.material.size = size;
        this.updateRaycasterThreshold();
        this.requestRender();
      },
      setNormalsVisible: (visible) => this.setNormalsVisible(cloud, visible),
      focus: () => this.focusOnCloud(cloud),
      remove: () => this.remove(cloud.id),
    };
  }
}
