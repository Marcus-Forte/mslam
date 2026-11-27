// The streaming SLAM demo page: the SLAM runs in a Web Worker (slam.worker.ts); this page draws the
// map, the trajectory and the current scan with three.js (EDL shading from the viewer), and hosts the
// controls. Open demo.html?autoplay=max to start the recording at full speed once it is loaded.

import "./demo.css";

import {
  AxesHelper,
  Color,
  GridHelper,
  PerspectiveCamera,
  Scene,
  SRGBColorSpace,
  Vector3,
  WebGLRenderer,
} from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { EdlPass } from "../EdlPass";
import { MapLayer, ScanLayer, TrailLayer, type ColorMode } from "./layers";
import type { Frame, Manifest, Speed, WorkerCommand, WorkerEvent } from "./protocol";

const MAX_PIXEL_RATIO = 2;
const BASE_POINT_SIZE = 0.04;
const SCAN_POINT_SIZE = 0.07;
const BACKGROUND = "#111418";
/** Ground grid: the centre lines a little brighter than the rest, both subtle on the dark background. */
const GRID_CENTER = 0x4a5462;
const GRID_LINES = 0x2b323d;

type DemoState = {
  status: string;
  playing: boolean;
  finished: boolean;
  scansDone: number;
  scansTotal: number;
  simS: number;
  pose: number[] | null;
  errors: string[];
};

/** Exposed for the browser test (verify-demo): read-only state of the page. */
declare global {
  interface Window {
    mslamDemo?: DemoState;
  }
}

function requireElement<T extends HTMLElement>(id: string): T {
  const element = document.getElementById(id);
  if (!element) throw new Error(`#${id} is missing from demo.html`);
  return element as T;
}

function readUrlParams(): URLSearchParams {
  return new URLSearchParams(window.location.search);
}

class DemoApp {
  private readonly scene = new Scene();
  private readonly camera: PerspectiveCamera;
  private readonly renderer: WebGLRenderer;
  private readonly controls: OrbitControls;
  private readonly edl: EdlPass;
  private readonly map = new MapLayer(BASE_POINT_SIZE);
  private readonly trail = new TrailLayer();
  private readonly scanLayer = new ScanLayer(SCAN_POINT_SIZE, "#e63946");
  private readonly axes = new AxesHelper(0.5);
  private readonly worker: Worker;
  private readonly statsEl = requireElement<HTMLDivElement>("stats");
  private readonly statusEl = requireElement<HTMLDivElement>("status");
  private readonly playButton = requireElement<HTMLButtonElement>("play");
  private readonly pauseButton = requireElement<HTMLButtonElement>("pause");
  private readonly stepButton = requireElement<HTMLButtonElement>("step");
  private readonly speedSelect = requireElement<HTMLSelectElement>("speed");
  private readonly recordingSelect = requireElement<HTMLSelectElement>("recording");
  private readonly followBox = requireElement<HTMLInputElement>("follow");
  private readonly axesBox = requireElement<HTMLInputElement>("axes");
  private readonly edlBox = requireElement<HTMLInputElement>("edl");
  private readonly colorSelect = requireElement<HTMLSelectElement>("color");
  private config = "";
  private manifest: Manifest | null = null;
  private playing = false;
  private finished = false;
  private pose: number[] | null = null;
  private scansDone = 0;
  private simS = 0;
  private downloadedBytes = 0;
  private bufferedS = 0;
  private lastSlamMs = 0;
  private slamMsSum = 0;
  private slamMsCount = 0;
  private frames = 0;
  private readonly errors: string[] = [];
  private renderHandle: number | null = null;
  /** Speed to start with once the recording is loaded (`?autoplay=`), consumed by onLoaded. */
  private pendingAutoplay: string | null = null;

  constructor() {
    const canvas = requireElement<HTMLCanvasElement>("view");
    // Dark, not black: the EDL shading needs some depth contrast at the edges of the points.
    this.scene.background = new Color(BACKGROUND);
    this.camera = new PerspectiveCamera(55, 1, 0.01, 500);
    this.camera.up.set(0, 0, 1);
    this.camera.position.set(-4, -6, 4);

    this.renderer = new WebGLRenderer({ antialias: false, canvas, powerPreference: "high-performance" });
    this.renderer.outputColorSpace = SRGBColorSpace;
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, MAX_PIXEL_RATIO));

    this.controls = new OrbitControls(this.camera, canvas);
    this.controls.target.set(0, 0, 0);
    this.controls.addEventListener("change", () => this.requestRender());

    const grid = new GridHelper(20, 40, GRID_CENTER, GRID_LINES);
    grid.rotation.x = Math.PI * 0.5;
    grid.position.z = -0.001;
    // Brighter than the default RGB on the dark background, so the x and z axes stay readable.
    this.axes.setColors(0xff6b6b, 0x7ee787, 0x58a6ff);
    this.scene.add(grid, this.map.points, this.trail.line, this.scanLayer.points, this.axes);

    this.edl = new EdlPass(this.camera);
    this.worker = new Worker(new URL("./slam.worker.ts", import.meta.url), { type: "module" });
    this.worker.onmessage = (event: MessageEvent<WorkerEvent>) => this.onWorkerMessage(event.data);
    this.worker.onerror = (event: ErrorEvent) => this.fail(event.message || "worker failed");

    this.bindControls();
    window.addEventListener("resize", () => this.resize());
    this.resize();
    this.publish();
    this.requestRender();
  }

  async start(): Promise<void> {
    this.setStatus("loading the recording list");
    const listResponse = await fetch("data/recordings.json");
    if (!listResponse.ok) throw new Error("data/recordings.json: HTTP " + listResponse.status);
    const names: unknown = await listResponse.json();
    if (!Array.isArray(names) || !names.every((name): name is string => typeof name === "string")) {
      throw new Error("data/recordings.json must be a list of recording names");
    }
    for (const name of names) {
      const option = document.createElement("option");
      option.value = name;
      option.textContent = name;
      this.recordingSelect.appendChild(option);
    }
    const configResponse = await fetch("config/mslam.jsonc");
    if (!configResponse.ok) throw new Error("config/mslam.jsonc: HTTP " + configResponse.status);
    this.config = await configResponse.text();

    const params = readUrlParams();
    const requested = params.get("recording");
    if (requested && names.includes(requested)) this.recordingSelect.value = requested;
    this.load(this.recordingSelect.value, params.get("autoplay"));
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
    this.recordingSelect.addEventListener("change", () => this.load(this.recordingSelect.value, null));
    this.colorSelect.addEventListener("change", () => this.map.setMode(this.colorSelect.value as ColorMode));
    this.axesBox.addEventListener("change", () => this.requestRender());
    this.edlBox.addEventListener("change", () => {
      this.edl.enabled = this.edlBox.checked;
      this.requestRender();
    });
  }

  private load(name: string, autoplay: string | null): void {
    this.clearScene();
    // Absolute: the worker resolves relative URLs against its own script (assets/).
    this.pendingAutoplay = autoplay;
    this.send({ type: "load", baseUrl: `/data/${name}/`, config: this.config });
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
    this.setStatus(`${this.manifest.name}: ${this.manifest.chunks.length} chunks, ready`);
    this.updateButtons();
    // The worker only accepts play after the load has finished, so autoplay waits for it.
    if (this.pendingAutoplay !== null) {
      this.send({ type: "speed", speed: parseSpeed(this.pendingAutoplay) });
      this.send({ type: "play" });
      this.pendingAutoplay = null;
    }
  }

  private onFrame(frame: Frame): void {
    if (frame.reset) {
      this.clearScene();
    }
    this.frames += 1;
    this.map.append(frame.mapPoints);
    const rows = frame.results.length / 8;
    for (let row = 0; row < rows; row += 1) {
      const base = row * 8;
      this.trail.add(frame.results[base + 1], frame.results[base + 2], frame.results[base + 3]);
      this.pose = Array.from(frame.results.subarray(base + 1, base + 7));
      this.lastSlamMs = frame.results[base + 7];
      this.slamMsSum += this.lastSlamMs;
      this.slamMsCount += 1;
    }
    if (frame.scanPoints) {
      this.scanLayer.set(frame.scanPoints);
    }
    if (this.pose) {
      this.axes.visible = true;
      this.axes.position.set(this.pose[0], this.pose[1], this.pose[2]);
      this.axes.rotation.set(this.pose[3], this.pose[4], this.pose[5], "XYZ");
    }
    this.scansDone = frame.scansDone;
    this.simS = frame.simS;
    this.downloadedBytes = frame.downloadedBytes;
    this.bufferedS = frame.bufferedS;
    this.finished = frame.finished;
    if (this.manifest && frame.finished) {
      this.setStatus(`${this.manifest.name}: finished`);
    }
    this.followSensor();
  }

  private followSensor(): void {
    if (!this.followBox.checked || !this.pose) return;
    const target = new Vector3(this.pose[0], this.pose[1], this.pose[2]);
    const delta = target.clone().sub(this.controls.target);
    this.controls.target.copy(target);
    this.camera.position.add(delta);
    this.controls.update();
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

  private setStatus(text: string): void {
    this.statusEl.classList.remove("error");
    this.statusEl.textContent = text;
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
    this.statsEl.innerHTML = [
      `scan ${this.scansDone} / ${total}`,
      `sim time ${this.simS.toFixed(2)} / ${duration.toFixed(2)} s`,
      `SLAM ${this.lastSlamMs.toFixed(1)} ms per scan (mean ${mean.toFixed(1)})`,
      `downloaded ${(this.downloadedBytes / 1e6).toFixed(2)} MB`,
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
      pose: this.pose,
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
    this.edl.resize(Math.floor(width * dpr), Math.floor(height * dpr));
    this.requestRender();
  }

  private requestRender(): void {
    if (this.renderHandle !== null) return;
    this.renderHandle = window.requestAnimationFrame(() => {
      this.renderHandle = null;
      this.renderFrame();
    });
  }

  private renderFrame(): void {
    this.axes.visible = this.pose !== null && this.axesBox.checked;
    this.controls.update();
    this.edl.render(this.renderer, this.scene);
    if (this.playing) this.requestRender();
  }
}

function parseSpeed(text: string): Speed {
  if (text === "max") return "max";
  const value = Number(text);
  if (value === 1 || value === 2 || value === 4) return value;
  throw new Error(`unknown speed ${text}`);
}

const app = new DemoApp();
app.start().catch((error: unknown) => {
  const message = error instanceof Error ? error.message : String(error);
  console.error(message);
  requireElement<HTMLDivElement>("status").textContent = `Error: ${message}`;
});
