// The streaming SLAM demo page: the SLAM runs in a Web Worker (slam.worker.ts); this page draws the
// map, the trajectory, the current scan and the sensor axes with three.js (EDL shading from the
// viewer), and hosts the controls.
//
// Camera: orbit with the mouse (OrbitControls); fly with W A S D (along the view, strafe), Q down,
// E up, hold Shift to go faster. Follow: the scene lives under one root group, and following sets that
// root (follow.ts, ported from client/follow.py); the camera is never moved by following, so orbit,
// pan, zoom and fly keep working. Open demo.html?autoplay=max to start a recording at full speed.
//
// Phones: one finger orbits, two fingers pinch to zoom and drag to pan (OrbitControls' default touch map).
// The settings panel collapses to a bar with the title and Play / Pause; it starts collapsed on small and
// touch screens (ui.ts), and the stats overlay is one line there that opens on a tap.

import "./demo.css";

import {
  AxesHelper,
  Color,
  Euler,
  GridHelper,
  Group,
  PerspectiveCamera,
  Scene,
  SRGBColorSpace,
  Vector3,
  WebGLRenderer,
} from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { EdlPass } from "../EdlPass";
import { MAP_POINT_PX, PointSizeLimits, SCAN_POINT_PX } from "./pointSize";
import { MapLayer, ScanLayer, TrailLayer } from "./layers";
import {
  COLOR_MODES, DEFAULT_COLOR_MODE, DEFAULT_RANGE, legendFor, REFLECTIVITY_RANGES, type ColorMode,
  type ReflectivityRange,
} from "./mapColor";
import {
  DEFAULT_FOLLOW, eulerToQuat, FOLLOW_MODES, FollowView, followCameraSpot, type FollowMode, type Transform,
} from "./follow";
import {
  COARSE_POINTER_QUERY, compactStatsLine, parsePanelPreference, SMALL_SCREEN_QUERY, startsCollapsed,
  type PanelPreference,
} from "./ui";
import {
  DEFAULT_FOLLOW_CAMERA, parseRecordings, parseSpeed, recordingLabel, type Frame, type Manifest, type RecordingEntry,
  type WorkerCommand, type WorkerEvent,
} from "./protocol";

const MAX_PIXEL_RATIO = 2;
const BASE_POINT_SIZE = 0.04;
const SCAN_POINT_SIZE = 0.07;
/** Dark, not black: the EDL shading needs some depth contrast at the edges of the points. */
const BACKGROUND = "#111418";
/** Ground grid: the centre lines a little brighter than the rest, both subtle on the dark background. */
const GRID_CENTER = 0x4a5462;
const GRID_LINES = 0x2b323d;
const SHIFT_SPEED_FACTOR = 4;
/** Frames longer than this (a background tab, a stall) do not teleport the camera. */
const MAX_FRAME_S = 0.1;

const UP = new Vector3(0, 0, 1);
/** localStorage key of the panel state the user chose. */
const PANEL_STORAGE_KEY = "mslam-demo-panel";

type DemoState = {
  status: string;
  playing: boolean;
  finished: boolean;
  scansDone: number;
  scansTotal: number;
  simS: number;
  /** Replay time received but not yet played (the lookahead), in s. */
  bufferedS: number;
  downloadedBytes: number;
  pose: number[] | null;
  mapPoints: number;
  follow: FollowMode;
  /** Camera and orbit centre, world (scene) coordinates. */
  camera: number[];
  target: number[];
  /** Where the sensor is drawn now (the axes' world position), or null before the first pose. */
  sensorOnScreen: number[] | null;
  errors: string[];
};

/** Hooks for the browser check (only with `?testhooks=1`): a known map to read the colours back from. */
type TestHooks = {
  /** Replaces the map with points given as x, y, z, intensity (4 numbers each), in map-frame metres. */
  setMapPoints(xyzi: number[]): void;
  /** Moves the scene root like a follow mode does: a translation and a rotation about z (rad). */
  setWorldPose(position: [number, number, number], yaw: number): void;
  /** Where a map-frame point is on screen, in CSS pixels. */
  screenOf(point: [number, number, number]): [number, number];
};

declare global {
  interface Window {
    mslamTest?: TestHooks;
    /** Read-only state of the page, for the browser check (web-demo/browser_check.js). */
    mslamDemo?: DemoState;
  }
}

function requireElement<T extends HTMLElement>(id: string): T {
  const element = document.getElementById(id);
  if (!element) throw new Error(`#${id} is missing from demo.html`);
  return element as T;
}

function readPanelPreference(): PanelPreference | null {
  try {
    return parsePanelPreference(window.localStorage.getItem(PANEL_STORAGE_KEY));
  } catch {
    return null; // storage blocked (private mode, a policy): the default applies
  }
}

function storePanelPreference(preference: PanelPreference): void {
  try {
    window.localStorage.setItem(PANEL_STORAGE_KEY, preference);
  } catch {
    // Not remembered; the toggle still works for this visit.
  }
}

/** Keys typed into a form control belong to the control, not to the camera. */
function typingInControl(): boolean {
  const tag = document.activeElement?.tagName ?? "";
  return tag === "SELECT" || tag === "INPUT" || tag === "TEXTAREA";
}

class DemoApp {
  private readonly scene = new Scene();
  /** Everything that follow moves: map, trajectory, scan, axes, ground grid. */
  private readonly world = new Group();
  private readonly camera: PerspectiveCamera;
  private readonly renderer: WebGLRenderer;
  private readonly controls: OrbitControls;
  private readonly edl: EdlPass;
  /** On-screen size bounds of the map and scan points (CSS px, scaled by the pixel ratio in resize). */
  private readonly mapPointLimits = new PointSizeLimits(MAP_POINT_PX);
  private readonly scanPointLimits = new PointSizeLimits(SCAN_POINT_PX);
  private readonly map = new MapLayer(BASE_POINT_SIZE, this.mapPointLimits);
  private readonly trail = new TrailLayer();
  private readonly scanLayer = new ScanLayer(SCAN_POINT_SIZE, "#e63946", this.scanPointLimits);
  private readonly axes = new AxesHelper(0.5);
  private readonly follow = new FollowView();
  private readonly worker: Worker;
  private readonly keysDown = new Set<string>();
  private readonly statsEl = requireElement<HTMLDivElement>("stats");
  private readonly statsBodyEl = requireElement<HTMLDivElement>("stats-body");
  private readonly statsSummaryEl = requireElement<HTMLSpanElement>("stats-summary");
  private readonly statsToggle = requireElement<HTMLButtonElement>("stats-toggle");
  private readonly panelEl = requireElement<HTMLElement>("panel");
  private readonly panelToggle = requireElement<HTMLButtonElement>("panel-toggle");
  private readonly panelBody = requireElement<HTMLDivElement>("panel-body");
  private readonly smallScreen = window.matchMedia(SMALL_SCREEN_QUERY);
  private readonly statusEl = requireElement<HTMLDivElement>("status");
  private readonly playButton = requireElement<HTMLButtonElement>("play");
  private readonly pauseButton = requireElement<HTMLButtonElement>("pause");
  private readonly stepButton = requireElement<HTMLButtonElement>("step");
  private readonly speedSelect = requireElement<HTMLSelectElement>("speed");
  private readonly recordingSelect = requireElement<HTMLSelectElement>("recording");
  private readonly followSelect = requireElement<HTMLSelectElement>("follow");
  private readonly axesBox = requireElement<HTMLInputElement>("axes");
  private readonly edlBox = requireElement<HTMLInputElement>("edl");
  private readonly colorSelect = requireElement<HTMLSelectElement>("color");
  private readonly rangeSelect = requireElement<HTMLSelectElement>("range");
  private readonly rangeLabel = requireElement<HTMLLabelElement>("range-label");
  private recordings: RecordingEntry[] = [];
  private recording: RecordingEntry | null = null;
  private manifest: Manifest | null = null;
  private playing = false;
  private finished = false;
  /** The published pose (map frame with pose graph) as x y z roll pitch yaw. */
  private pose: number[] | null = null;
  /** Follow asked for before the first pose: anchored when the pose arrives. */
  private followPending = false;
  private scansDone = 0;
  private simS = 0;
  private downloadedBytes = 0;
  private wasmHeapBytes = 0;
  private bufferedS = 0;
  private lastSlamMs = 0;
  private slamMsSum = 0;
  private slamMsCount = 0;
  private renderHandle: number | null = null;
  /** The orbit controls moved the camera since the last frame: the published state follows. */
  private orbited = false;
  private lastFrameTime: number | null = null;
  /** Speed to start with once the recording is loaded (`?autoplay=`), consumed by onLoaded. */
  private pendingAutoplay: string | null = null;
  private readonly errors: string[] = [];

  constructor() {
    const canvas = requireElement<HTMLCanvasElement>("view");
    this.scene.background = new Color(BACKGROUND);
    this.camera = new PerspectiveCamera(55, 1, 0.01, 1000);
    this.camera.up.set(0, 0, 1);
    this.camera.position.set(-4, -6, 4);

    this.renderer = new WebGLRenderer({ antialias: false, canvas, powerPreference: "high-performance" });
    this.renderer.outputColorSpace = SRGBColorSpace;
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, MAX_PIXEL_RATIO));

    this.controls = new OrbitControls(this.camera, canvas);
    this.controls.target.set(0, 0, 0);
    this.controls.addEventListener("change", () => {
      this.orbited = true;
      this.requestRender();
    });

    const grid = new GridHelper(20, 40, GRID_CENTER, GRID_LINES);
    grid.rotation.x = Math.PI * 0.5;
    grid.position.z = -0.001;
    // Brighter than the default RGB on the dark background, so the x and z axes stay readable.
    this.axes.setColors(0xff6b6b, 0x7ee787, 0x58a6ff);
    this.world.add(grid, this.map.points, this.trail.line, this.scanLayer.points, this.axes);
    this.scene.add(this.world);

    this.edl = new EdlPass(this.camera);
    this.worker = new Worker(new URL("./slam.worker.ts", import.meta.url), { type: "module" });
    this.worker.onmessage = (event: MessageEvent<WorkerEvent>) => this.onWorkerMessage(event.data);
    this.worker.onerror = (event: ErrorEvent) => this.fail(event.message || "worker failed");

    this.followSelect.replaceChildren(...FOLLOW_MODES.map(({ mode, label }) => {
      const option = document.createElement("option");
      option.value = mode;
      option.textContent = label;
      return option;
    }));
    this.followSelect.value = DEFAULT_FOLLOW;
    this.colorSelect.value = DEFAULT_COLOR_MODE;
    this.rangeSelect.value = DEFAULT_RANGE;
    this.bindControls();
    this.applyColor();
    this.bindChrome();
    window.addEventListener("resize", () => this.resize());
    window.addEventListener("blur", () => this.keysDown.clear());
    this.resize();
    this.publish();
    this.requestRender();
    if (new URLSearchParams(window.location.search).has("testhooks")) window.mslamTest = this.testHooks();
  }

  private testHooks(): TestHooks {
    return {
      setMapPoints: (xyzi) => {
        this.map.clear();
        this.map.append(Float32Array.from(xyzi));
        this.requestRender();
      },
      setWorldPose: (position, yaw) => {
        this.world.position.set(position[0], position[1], position[2]);
        this.world.quaternion.setFromAxisAngle(UP, yaw);
        this.requestRender();
      },
      screenOf: (point) => {
        this.world.updateMatrixWorld(true);
        const v = new Vector3(point[0], point[1], point[2]).applyMatrix4(this.world.matrixWorld).project(this.camera);
        return [((v.x + 1) / 2) * window.innerWidth, ((1 - v.y) / 2) * window.innerHeight];
      },
    };
  }

  async start(): Promise<void> {
    this.setStatus("loading the recording list");
    const listResponse = await fetch("data/recordings.json");
    if (!listResponse.ok) throw new Error("data/recordings.json: HTTP " + listResponse.status);
    this.recordings = parseRecordings(await listResponse.json());
    for (const entry of this.recordings) {
      const option = document.createElement("option");
      option.value = entry.name;
      option.textContent = recordingLabel(entry);
      this.recordingSelect.appendChild(option);
    }
    const params = new URLSearchParams(window.location.search);
    const requested = params.get("recording");
    if (requested && this.recordings.some((entry) => entry.name === requested)) {
      this.recordingSelect.value = requested;
    }
    await this.load(this.recordingSelect.value, params.get("autoplay"));
  }

  private bindControls(): void {
    this.playButton.addEventListener("click", () => this.send({ type: "play" }));
    this.pauseButton.addEventListener("click", () => this.send({ type: "pause" }));
    this.stepButton.addEventListener("click", () => this.send({ type: "step" }));
    requireElement<HTMLButtonElement>("reset").addEventListener("click", () => {
      this.clearScene();
      this.send({ type: "reset" });
    });
    this.speedSelect.addEventListener("change", () => {
      this.send({ type: "speed", speed: parseSpeed(this.speedSelect.value) });
    });
    this.recordingSelect.addEventListener("change", () => {
      void this.load(this.recordingSelect.value, null).catch((error: unknown) => this.fail(messageOf(error)));
    });
    this.colorSelect.addEventListener("change", () => this.applyColor());
    this.rangeSelect.addEventListener("change", () => this.applyColor());
    this.axesBox.addEventListener("change", () => this.requestRender());
    this.edlBox.addEventListener("change", () => {
      this.edl.enabled = this.edlBox.checked;
      this.requestRender();
    });
    this.followSelect.addEventListener("change", () => {
      this.setFollow(this.followSelect.value as FollowMode);
    });
    // After a choice from a dropdown, the focus leaves it: the next key flies the camera rather than
    // going to the control (keys are ignored while a control has the focus).
    for (const control of [this.speedSelect, this.recordingSelect, this.colorSelect, this.rangeSelect, this.followSelect]) {
      control.addEventListener("change", () => control.blur());
    }
    window.addEventListener("keydown", (event) => this.onKey(event, true));
    window.addEventListener("keyup", (event) => this.onKey(event, false));
  }

  /** The panel's collapse toggle and the stats overlay's compact mode. */
  private bindChrome(): void {
    const coarse = window.matchMedia(COARSE_POINTER_QUERY);
    this.setPanelCollapsed(
      startsCollapsed(readPanelPreference(), { smallScreen: this.smallScreen.matches, coarsePointer: coarse.matches }),
    );
    this.panelToggle.addEventListener("click", () => {
      const collapsed = !this.panelEl.classList.contains("collapsed");
      this.setPanelCollapsed(collapsed);
      storePanelPreference(collapsed ? "collapsed" : "expanded");
    });
    // The panel stops above the status chip and the stats, whose height changes (a tap opens the list).
    const hud = requireElement<HTMLElement>("hud");
    new ResizeObserver(() => document.documentElement.style.setProperty("--hud-h", `${hud.offsetHeight}px`)).observe(hud);
    // The overlay is one line on a small screen, the full list elsewhere; a tap opens the list.
    this.setStatsCompact(this.smallScreen.matches);
    this.smallScreen.addEventListener("change", () => this.setStatsCompact(this.smallScreen.matches));
    this.statsToggle.addEventListener("click", () => {
      this.setStatsOpen(this.statsEl.dataset.open !== "true");
    });
  }

  /**
   * The panel keeps the title and Play / Pause when collapsed. `hidden` takes the rest out of the tab order
   * and the accessibility tree. The canvas is full window either way, so nothing is resized.
   */
  private setPanelCollapsed(collapsed: boolean): void {
    this.panelEl.classList.toggle("collapsed", collapsed);
    this.panelBody.hidden = collapsed;
    this.panelToggle.setAttribute("aria-expanded", String(!collapsed));
  }

  private setStatsCompact(compact: boolean): void {
    this.statsEl.dataset.compact = String(compact);
    this.setStatsOpen(false);
  }

  private setStatsOpen(open: boolean): void {
    this.statsEl.dataset.open = String(open);
    this.statsToggle.setAttribute("aria-expanded", String(open));
  }

  /** Colour mode and range from the menus: a uniform change on the GPU (MapLayer.setColor) and the legend. */
  private applyColor(): void {
    const mode = this.colorSelect.value as ColorMode;
    const range = this.rangeSelect.value as ReflectivityRange;
    if (!COLOR_MODES.includes(mode) || !REFLECTIVITY_RANGES.includes(range)) return;
    this.rangeLabel.hidden = mode === "height";
    this.map.setColor(mode, range);
    const legend = legendFor(mode, range);
    requireElement<HTMLDivElement>("legend-bar").style.background = legend.gradient;
    requireElement<HTMLSpanElement>("legend-min").textContent = legend.min;
    requireElement<HTMLSpanElement>("legend-max").textContent = legend.max;
    const highlight = requireElement<HTMLDivElement>("legend-highlight");
    highlight.hidden = legend.highlight === null;
    if (legend.highlight) {
      requireElement<HTMLSpanElement>("legend-swatch").style.background = legend.highlight.css;
      requireElement<HTMLSpanElement>("legend-highlight-label").textContent = legend.highlight.label;
    }
    requireElement<HTMLDivElement>("legend").dataset.ready = "";
    requireElement<HTMLDivElement>("legend").setAttribute(
      "aria-label",
      `${legend.title}, ${legend.min} to ${legend.max}${legend.highlight ? `, ${legend.highlight.label} highlighted` : ""}`,
    );
    this.requestRender();
  }

  private onKey(event: KeyboardEvent, down: boolean): void {
    if (!FLY_KEYS.has(event.code)) return;
    if (down && typingInControl()) return;
    if (down) {
      this.keysDown.add(event.code);
      event.preventDefault();
      this.requestRender();
    } else {
      this.keysDown.delete(event.code);
    }
  }

  private async load(name: string, autoplay: string | null): Promise<void> {
    const entry = this.recordings.find((candidate) => candidate.name === name);
    if (!entry) throw new Error(`no recording named ${name}`);
    this.recording = entry;
    const configResponse = await fetch(entry.config);
    if (!configResponse.ok) throw new Error(`${entry.config}: HTTP ${configResponse.status}`);
    const config = await configResponse.text();
    this.clearScene();
    this.pendingAutoplay = autoplay;
    // Absolute: the worker resolves relative URLs against its own script (assets/).
    this.send({ type: "load", baseUrl: `/data/${name}/`, config });
  }

  private send(command: WorkerCommand): void {
    this.worker.postMessage(command);
  }

  private clearScene(): void {
    this.map.clear();
    this.trail.clear();
    this.scanLayer.clear();
    this.pose = null;
    this.scansDone = 0;
    this.simS = 0;
    this.downloadedBytes = 0;
    this.bufferedS = 0;
    this.lastSlamMs = 0;
    this.slamMsSum = 0;
    this.slamMsCount = 0;
    this.finished = false;
    this.axes.visible = false;
    // A new start (load, reset, another recording) begins with the default follow, anchored at the first
    // pose. The world goes back to where it is without following, so the anchor is the same as before.
    this.followSelect.value = DEFAULT_FOLLOW;
    this.follow.reset();
    this.world.position.set(0, 0, 0);
    this.world.quaternion.identity();
    this.followPending = true;
    this.publish();
    this.requestRender();
  }

  private onWorkerMessage(message: WorkerEvent): void {
    switch (message.type) {
      case "loaded":
        this.onLoaded(message.manifest);
        break;
      case "frame":
        this.onFrame(message.frame);
        break;
      case "status":
        this.playing = message.playing;
        this.finished = message.finished;
        this.setStatus(message.finished ? "finished" : message.playing ? "playing" : "paused");
        this.updateButtons();
        break;
      case "error":
        this.fail(message.message);
        break;
    }
    this.publish();
    this.requestRender();
  }

  private onLoaded(manifest: Manifest): void {
    this.manifest = manifest;
    const note = this.recording?.desktopOnly ? " (a desktop browser is needed for this one)" : "";
    this.setStatus(`${this.manifest.name}: ${this.manifest.chunks.length} chunks, ready${note}`);
    this.updateButtons();
    // The worker only accepts play after the load has finished, so autoplay waits for it.
    if (this.pendingAutoplay !== null) {
      this.speedSelect.value = this.pendingAutoplay;
      this.send({ type: "speed", speed: parseSpeed(this.pendingAutoplay) });
      this.send({ type: "play" });
      this.pendingAutoplay = null;
    }
  }

  private onFrame(frame: Frame): void {
    if (frame.reset) {
      this.clearScene();
    }
    if (frame.mapCleared) {
      // The back end re-sends the map in the corrected frame: drop what is shown.
      this.map.clear();
    }
    this.map.append(frame.mapPoints);
    const rows = frame.results.length / 8;
    for (let row = 0; row < rows; row += 1) {
      const base = row * 8;
      this.trail.add(frame.results[base + 1], frame.results[base + 2], frame.results[base + 3]);
      this.lastSlamMs = frame.results[base + 7];
      this.slamMsSum += this.lastSlamMs;
      this.slamMsCount += 1;
    }
    if (frame.pose) {
      this.pose = Array.from(frame.pose);
      this.updateSensor();
    }
    if (frame.scanPoints) {
      this.scanLayer.set(frame.scanPoints);
    }
    this.scansDone = frame.scansDone;
    this.simS = frame.simS;
    this.downloadedBytes = frame.downloadedBytes;
    this.wasmHeapBytes = frame.wasmHeapBytes;
    this.bufferedS = frame.bufferedS;
    this.finished = frame.finished;
    if (this.manifest && frame.finished) {
      this.setStatus(`${this.manifest.name}: finished`);
    }
  }

  /** The sensor pose on screen: the axes, and the follow root when a mode is set. */
  private updateSensor(): void {
    if (!this.pose) return;
    const sensor = poseTransform(this.pose);
    if (this.followPending) {
      this.followPending = false;
      const mode = this.followSelect.value as FollowMode;
      this.follow.setMode(mode, sensor);
      if (mode !== "off") this.placeCameraBehind(sensor);
    }
    const root = this.follow.update(sensor);
    this.world.position.set(root.p[0], root.p[1], root.p[2]);
    this.world.quaternion.set(root.q[1], root.q[2], root.q[3], root.q[0]);
    this.axes.visible = this.axesBox.checked;
    this.axes.position.set(this.pose[0], this.pose[1], this.pose[2]);
    // mslam's Euler angles R = Rx Ry Rz are three's "XYZ" order.
    this.axes.rotation.copy(new Euler(this.pose[3], this.pose[4], this.pose[5], "XYZ"));
  }

  /**
   * The first view of a followed run: the camera behind and above the sensor, looking at it. Only at a start
   * (the first pose after load, reset or a new recording), so a mode change never moves the camera.
   */
  private placeCameraBehind(sensor: Transform): void {
    // Behind and above enough to see the room round the sensor; the recording says how far (recordings.json).
    const { backM, upM } = this.recording?.followCamera ?? DEFAULT_FOLLOW_CAMERA;
    const spot = followCameraSpot(sensor, backM, upM);
    this.camera.position.set(spot.camera[0], spot.camera[1], spot.camera[2]);
    this.controls.target.set(spot.target[0], spot.target[1], spot.target[2]);
  }

  /** Mode change: anchored at the current pose, so nothing moves on screen. */
  private setFollow(mode: FollowMode): void {
    if (!this.pose) {
      this.followPending = true; // anchored when the first pose arrives
      return;
    }
    this.follow.setMode(mode, poseTransform(this.pose));
    this.updateSensor();
    this.requestRender();
  }

  private fly(dt: number): boolean {
    const forward = new Vector3();
    const right = new Vector3();
    const move = new Vector3();
    this.camera.getWorldDirection(forward);
    right.crossVectors(forward, UP).normalize();
    forward.z = 0; // keep the flight level: W follows the view's heading
    if (forward.lengthSq() < 1e-9) forward.set(0, 1, 0);
    forward.normalize();
    if (this.keysDown.has("KeyW")) move.add(forward);
    if (this.keysDown.has("KeyS")) move.sub(forward);
    if (this.keysDown.has("KeyD")) move.add(right);
    if (this.keysDown.has("KeyA")) move.sub(right);
    if (this.keysDown.has("KeyE")) move.add(UP);
    if (this.keysDown.has("KeyQ")) move.sub(UP);
    if (move.lengthSq() === 0) return false;
    const speed = (this.recording?.flySpeed ?? 3) * (this.keysDown.has("ShiftLeft") || this.keysDown.has("ShiftRight") ? SHIFT_SPEED_FACTOR : 1);
    move.normalize().multiplyScalar(speed * dt);
    // Both move: the orbit centre keeps its offset from the camera. Following keeps the camera offset
    // relative to the sensor, so only the camera moves there.
    this.camera.position.add(move);
    if (this.follow.mode === "off") this.controls.target.add(move);
    return true;
  }

  private setStatus(text: string): void {
    this.statusEl.classList.remove("error");
    this.statusEl.textContent = text;
  }

  private fail(message: string): void {
    this.errors.push(message);
    console.error(message);
    this.statusEl.classList.add("error");
    this.statusEl.textContent = `Error: ${message}`;
    this.playing = false;
    this.updateButtons();
    this.publish();
  }

  private updateButtons(): void {
    const ready = this.manifest !== null;
    this.playButton.disabled = !ready || this.playing || this.finished;
    this.pauseButton.disabled = !this.playing;
    this.stepButton.disabled = !ready || this.playing || this.finished;
  }

  private publish(): void {
    const total = this.manifest?.scans ?? 0;
    const mean = this.slamMsCount > 0 ? this.slamMsSum / this.slamMsCount : 0;
    const duration = this.manifest?.duration_s ?? 0;
    this.statsSummaryEl.textContent = compactStatsLine({
      scansDone: this.scansDone, scansTotal: total, simS: this.simS, slamMs: this.lastSlamMs,
    });
    this.statsBodyEl.innerHTML = [
      `scan ${this.scansDone} / ${total}`,
      `sim time ${this.simS.toFixed(2)} / ${duration.toFixed(2)} s`,
      `SLAM ${this.lastSlamMs.toFixed(1)} ms per scan (mean ${mean.toFixed(1)})`,
      `downloaded ${(this.downloadedBytes / 1e6).toFixed(2)} MB`,
      `SLAM heap ${(this.wasmHeapBytes / 1e6).toFixed(0)} MB`,
      `buffered ${this.bufferedS.toFixed(1)} s`,
      `map ${this.map.pointCount.toLocaleString("en-US")} points`,
    ].join("<br>");
    window.mslamDemo = {
      status: this.statusEl.textContent ?? "",
      playing: this.playing,
      finished: this.finished,
      scansDone: this.scansDone,
      scansTotal: total,
      simS: this.simS,
      bufferedS: this.bufferedS,
      downloadedBytes: this.downloadedBytes,
      pose: this.pose,
      mapPoints: this.map.pointCount,
      follow: this.follow.mode,
      camera: this.camera.position.toArray(),
      target: this.controls.target.toArray(),
      sensorOnScreen: this.pose ? this.axes.getWorldPosition(new Vector3()).toArray() : null,
      errors: [...this.errors],
    };
  }

  private resize(): void {
    const width = window.innerWidth;
    const height = window.innerHeight;
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(width, height, false);
    const dpr = this.renderer.getPixelRatio();
    this.mapPointLimits.setPixelRatio(dpr);
    this.scanPointLimits.setPixelRatio(dpr);
    this.edl.resize(Math.floor(width * dpr), Math.floor(height * dpr));
    this.requestRender();
  }

  private requestRender(): void {
    if (this.renderHandle !== null) return;
    this.renderHandle = window.requestAnimationFrame((now) => {
      this.renderHandle = null;
      this.renderFrame(now);
    });
  }

  private renderFrame(now: number): void {
    const dt = this.lastFrameTime === null ? 0 : Math.min(MAX_FRAME_S, (now - this.lastFrameTime) / 1000);
    this.lastFrameTime = now;
    const flying = this.fly(dt);
    this.controls.update();
    if (flying || this.orbited) this.publish(); // the camera moved: the page state (and the browser check) follows
    this.orbited = false;
    this.edl.render(this.renderer, this.scene);
    if (this.playing || flying) this.requestRender();
    if (!flying) this.lastFrameTime = null; // the next key press starts a fresh frame clock
  }
}

const FLY_KEYS = new Set(["KeyW", "KeyA", "KeyS", "KeyD", "KeyQ", "KeyE", "ShiftLeft", "ShiftRight"]);

function poseTransform(pose: readonly number[]): Transform {
  return { q: eulerToQuat(pose[3], pose[4], pose[5]), p: [pose[0], pose[1], pose[2]] };
}

function messageOf(error: unknown): string {
  return error instanceof Error ? error.message : String(error);
}

const app = new DemoApp();
app.start().catch((error: unknown) => {
  const message = messageOf(error);
  console.error(message);
  requireElement<HTMLDivElement>("status").textContent = `Error: ${message}`;
});
