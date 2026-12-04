// Runs the SLAM (the WebAssembly replay) off the main thread. Chunks of the recording are fetched
// with a ReadableStream, one chunk at a time, and only while the replay is less than LOOKAHEAD_S
// seconds behind the data already received: pausing (or a slow replay) stops the reads. Playback
// time follows the wall clock times the speed; "max" replays as fast as the chunks arrive.

import { check, describeError, loadMslamModule, type MslamModule } from "./slamModule";
import {
  chunkProblem, chunkUrl, parseManifest, type ChunkInfo, type Frame, type Manifest, type Speed, type WorkerCommand,
  type WorkerEvent,
} from "./protocol";

type WorkerScope = {
  onmessage: ((event: MessageEvent<WorkerCommand>) => void) | null;
  postMessage(message: WorkerEvent, transfer: Transferable[]): void;
};
const scope = self as unknown as WorkerScope;

const LOOKAHEAD_S = 10;
const TICK_MS = 33;
/** Scans per tick at max speed, so the worker answers commands between ticks. */
const MAX_BATCH_SCANS = 40;

async function readAll(body: ReadableStream<Uint8Array>): Promise<Uint8Array> {
  const reader = body.getReader();
  const pieces: Uint8Array[] = [];
  let total = 0;
  for (;;) {
    const { done, value } = await reader.read();
    if (done) break;
    pieces.push(value);
    total += value.length;
  }
  const bytes = new Uint8Array(total);
  let offset = 0;
  for (const piece of pieces) {
    bytes.set(piece, offset);
    offset += piece.length;
  }
  return bytes;
}

class Player {
  private mod: MslamModule | null = null;
  private manifest: Manifest | null = null;
  private baseUrl = "";
  private config = "";
  private nextChunk = 0;
  private endSent = false;
  private simS = 0;
  private lastPushedS = 0;
  private downloadedBytes = 0;
  private speed: Speed = 1;
  private playing = false;
  private busy = false;
  private lastWall = 0;
  private timer: ReturnType<typeof setTimeout> | null = null;
  /** An out-of-memory failure left the module unusable: the next load creates a new one. */
  private broken = false;

  async load(command: Extract<WorkerCommand, { type: "load" }>): Promise<void> {
    this.stop();
    if (this.broken) {
      this.mod = null;
      this.broken = false;
    }
    this.baseUrl = command.baseUrl;
    this.config = command.config;
    const response = await fetch(`${this.baseUrl}manifest.json`);
    if (!response.ok) throw new Error(`manifest: HTTP ${response.status}`);
    this.manifest = parseManifest(await response.json());
    this.mod ??= await loadMslamModule("/wasm/");
    this.restart();
    this.post({ type: "loaded", manifest: this.manifest });
    this.emitFrame(true);
  }

  play(): void {
    if (!this.manifest || this.finished()) return;
    this.playing = true;
    this.lastWall = performance.now();
    this.post({ type: "status", playing: true, finished: false });
    this.schedule(0);
  }

  pause(): void {
    this.stop();
    this.post({ type: "status", playing: false, finished: this.finished() });
  }

  setSpeed(speed: Speed): void {
    this.speed = speed;
    this.lastWall = performance.now();
  }

  async step(): Promise<void> {
    if (!this.mod || this.busy) return;
    this.busy = true;
    try {
      this.playing = false;
      this.stop();
      for (;;) {
        const processed = this.mod._mslam_advance(Infinity, 1);
        check(this.mod, processed, "advance");
        if (processed > 0 || this.finished()) break;
        if (this.nextChunk >= this.chunkCount()) break;
        await this.pushNextChunk();
      }
      this.simS = this.lastResultTime(this.simS);
      this.emitFrame(false);
      this.post({ type: "status", playing: false, finished: this.finished() });
    } finally {
      this.busy = false;
    }
  }

  reset(): void {
    if (!this.manifest) return;
    this.stop();
    this.restart();
    this.emitFrame(true);
    this.post({ type: "status", playing: false, finished: false });
  }

  private restart(): void {
    if (!this.mod || !this.manifest) throw new Error("no recording loaded");
    const mod = this.mod;
    mod.FS.writeFile("/config.jsonc", this.config);
    const path = this.writeString("/config.jsonc");
    try {
      check(mod, mod._mslam_init(path), "config");
    } finally {
      mod._free(path);
    }
    this.nextChunk = 0;
    this.endSent = false;
    this.simS = 0;
    this.lastPushedS = 0;
    this.downloadedBytes = 0;
  }

  private writeString(text: string): number {
    const mod = this.mod;
    if (!mod) throw new Error("module not loaded");
    const bytes = new TextEncoder().encode(text);
    const pointer = mod._malloc(bytes.length + 1);
    mod.HEAPU8.set(bytes, pointer);
    mod.HEAPU8[pointer + bytes.length] = 0;
    return pointer;
  }

  private chunkCount(): number {
    return this.manifest?.chunks.length ?? 0;
  }

  private finished(): boolean {
    return this.mod !== null && this.mod._mslam_finished() === 1;
  }

  /** Fetches the next chunk through a stream and queues it in the replay. */
  private async pushNextChunk(): Promise<void> {
    const mod = this.mod;
    const manifest = this.manifest;
    if (!mod || !manifest) return;
    const info = manifest.chunks[this.nextChunk];
    const url = chunkUrl(this.baseUrl, info);
    let bytes = await this.fetchChunk(url, info, undefined);
    let problem = chunkProblem(bytes, info);
    if (problem !== null) {
      // A cached copy can be broken (an empty body served once and kept for a year as immutable): ask the
      // network, and replace the cached entry, once before giving up.
      console.warn(`${info.file}: ${problem}; fetching it again, bypassing the browser cache`);
      bytes = await this.fetchChunk(url, info, "reload");
      problem = chunkProblem(bytes, info);
      if (problem !== null) throw new Error(`${info.file}: ${problem}`);
    }

    const pointer = mod._malloc(bytes.length);
    mod.HEAPU8.set(bytes, pointer);
    const code = mod._mslam_push_chunk(pointer, bytes.length);
    mod._free(pointer);
    check(mod, code, info.file);

    this.lastPushedS = info.last_s;
    this.nextChunk += 1;
    if (this.nextChunk === manifest.chunks.length && !this.endSent) {
      mod._mslam_end_input();
      this.endSent = true;
    }
  }

  /** One fetch of a chunk's body (decoded), counted in the bytes downloaded. */
  private async fetchChunk(url: string, info: ChunkInfo, cache: RequestCache | undefined): Promise<Uint8Array> {
    const response = await fetch(url, cache ? { cache } : undefined);
    if (!response.ok || !response.body) throw new Error(`${info.file}: HTTP ${response.status}`);
    const bytes = await readAll(response.body);
    this.downloadedBytes += transferredBytes(url, bytes.length);
    return bytes;
  }

  /** Loads chunks while the replay is less than LOOKAHEAD_S seconds behind the data received. */
  private async fill(targetS: number): Promise<void> {
    while (this.nextChunk < this.chunkCount() && this.lastPushedS < targetS + LOOKAHEAD_S) {
      await this.pushNextChunk();
    }
  }

  private stop(): void {
    this.playing = false;
    if (this.timer !== null) {
      clearTimeout(this.timer);
      this.timer = null;
    }
  }

  private schedule(delayMs: number): void {
    if (this.timer !== null) clearTimeout(this.timer);
    this.timer = setTimeout(() => {
      this.timer = null;
      this.tick().catch((error: unknown) => this.failed(error));
    }, delayMs);
  }

  /** Stops the replay and reports the failure. An out-of-memory failure marks the module as broken. */
  failed(error: unknown): void {
    this.stop();
    const { message, outOfMemory } = describeError(error);
    if (outOfMemory) this.broken = true;
    this.post({ type: "error", message }, []);
  }

  private async tick(): Promise<void> {
    const mod = this.mod;
    if (!this.playing || !mod || this.busy) return;
    this.busy = true;
    try {
      const max = this.speed === "max";
      const now = performance.now();
      const wallS = (now - this.lastWall) / 1000;
      this.lastWall = now;
      const targetS = this.speed === "max" ? Infinity : this.simS + wallS * this.speed;

      await this.fill(max ? this.simS : targetS);
      if (this.nextChunk === this.chunkCount() && !this.endSent) {
        mod._mslam_end_input();
        this.endSent = true;
      }
      const processed = mod._mslam_advance(targetS, max ? MAX_BATCH_SCANS : 0);
      check(mod, processed, "advance");
      if (!max) {
        this.simS = Math.min(targetS, this.manifest?.duration_s ?? targetS);
      } else {
        this.simS = this.lastResultTime(this.simS);
      }
      this.emitFrame(false);

      if (this.finished()) {
        this.playing = false;
        this.post({ type: "status", playing: false, finished: true });
        return;
      }
      this.schedule(max && processed === MAX_BATCH_SCANS ? 0 : TICK_MS);
    } finally {
      this.busy = false;
    }
  }

  /** Recording time of the last processed scan, or `fallback` when this tick processed none. */
  private lastResultTime(fallback: number): number {
    const mod = this.mod;
    if (!mod) return fallback;
    const rows = mod._mslam_result_count();
    if (rows === 0) return fallback;
    const pointer = mod._mslam_result_ptr();
    return mod.HEAPF64[(pointer >> 3) + (rows - 1) * 8];
  }

  /** Copies what the replay produced since the last frame, then clears it in the module. */
  private emitFrame(reset: boolean): void {
    const mod = this.mod;
    const manifest = this.manifest;
    if (!mod || !manifest) return;

    const rows = mod._mslam_result_count();
    const resultPointer = mod._mslam_result_ptr();
    const results = mod.HEAPF64.slice(resultPointer >> 3, (resultPointer >> 3) + rows * 8);

    const mapCount = mod._mslam_map_count();
    const mapPointer = mod._mslam_map_ptr();
    const mapPoints = mapCount === 0 ? new Float32Array(0)
      : mod.HEAPF32.slice(mapPointer >> 2, (mapPointer >> 2) + mapCount * 4);

    let scanPoints: Float32Array | null = null;
    if (rows > 0) {
      const scanCount = mod._mslam_scan_count();
      const scanPointer = mod._mslam_scan_ptr();
      scanPoints = mod.HEAPF32.slice(scanPointer >> 2, (scanPointer >> 2) + scanCount * 4);
    }
    // Read before the clear: the flag is reset by mslam_clear_outputs().
    const mapCleared = mod._mslam_map_cleared() === 1;
    const scansDone = mod._mslam_scans();
    const posePointer = mod._mslam_pose_ptr() >> 3;
    const pose = scansDone > 0 ? mod.HEAPF64.slice(posePointer, posePointer + 6) : null;
    mod._mslam_clear_outputs();

    const simS = this.simS;
    const frame: Frame = {
      reset,
      mapCleared,
      pose,
      simS,
      scansDone,
      scansTotal: manifest.scans,
      finished: this.finished(),
      bufferedS: Math.max(0, this.lastPushedS - simS),
      downloadedBytes: this.downloadedBytes,
      wasmHeapBytes: mod.HEAPU8.byteLength,
      results,
      mapPoints,
      scanPoints,
    };
    const transfer: Transferable[] = [results.buffer, mapPoints.buffer];
    if (pose) transfer.push(pose.buffer);
    if (scanPoints) transfer.push(scanPoints.buffer);
    this.post({ type: "frame", frame }, transfer);
  }

  private post(message: WorkerEvent, transfer: Transferable[] = []): void {
    scope.postMessage(message, transfer);
  }
}

/** Bytes that crossed the network for a fetched chunk, when the browser reports them. */
function transferredBytes(url: string, decodedLength: number): number {
  const entries = performance.getEntriesByName(new URL(url, self.location.href).href);
  const last = entries[entries.length - 1];
  if (last instanceof PerformanceResourceTiming && last.transferSize > 0) {
    return last.transferSize;
  }
  return decodedLength;
}

const player = new Player();

scope.onmessage = (event) => {
  const command = event.data;
  const failed = (error: unknown) => player.failed(error);
  switch (command.type) {
    case "load":
      player.load(command).catch(failed);
      break;
    case "play":
      try {
        player.play();
      } catch (error) {
        failed(error);
      }
      break;
    case "pause":
      player.pause();
      break;
    case "step":
      player.step().catch(failed);
      break;
    case "reset":
      try {
        player.reset();
      } catch (error) {
        failed(error);
      }
      break;
    case "speed":
      player.setSpeed(command.speed);
      break;
  }
};
