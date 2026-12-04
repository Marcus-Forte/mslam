// Messages between the demo page and its SLAM worker (slam.worker.ts), and the manifest of a
// recording (written by wasm/pbscan_to_chunks.cc and wasm/precompress.sh).

/** The speeds of the demo's dropdown: multiples of real time, or as fast as the chunks arrive ("max"). */
export const SPEEDS = [0.25, 0.5, 1, 2, 4, "max"] as const;
export type Speed = (typeof SPEEDS)[number];

/** Parses a dropdown value or an `?autoplay=` value; anything else is an error. */
export function parseSpeed(text: string): Speed {
  for (const speed of SPEEDS) {
    if (String(speed) === text) return speed;
  }
  throw new Error(`unknown speed ${text}`);
}

export type ChunkInfo = {
  file: string;
  bytes: number;
  first_s: number;
  last_s: number;
  scans: number;
  imus: number;
  /** First 12 hex digits of the SHA-256 of the raw chunk (wasm/add_chunk_hashes.py); older manifests have none. */
  hash?: string;
  gz_file?: string;
  gz_bytes?: number;
  br_file?: string;
  br_bytes?: number;
};

export type Manifest = {
  format: "mslam-chunks";
  version: 1;
  name: string;
  point_unit_um: number;
  chunk_seconds: number;
  duration_s: number;
  scans: number;
  imus: number;
  points: number;
  points_clamped: number;
  intensity_changed: number;
  max_quant_error_m: number;
  raw_bytes: number;
  gz_bytes?: number;
  br_bytes?: number;
  chunks: ChunkInfo[];
};

/** One recording of the selector: the manifest name, the configuration the page loads, the fly speed (m/s)
 *  that suits its scale, and what a visitor needs to know before choosing it. Written by
 *  web-demo/build_site.sh into data/recordings.json. */
export type RecordingEntry = {
  name: string;
  config: string;
  flySpeed: number;
  /** Short description of the scene, e.g. "indoor". */
  setting?: string;
  /** Bytes a full play downloads (brotli), in MB. */
  downloadMB?: number;
  /** Peak memory of the SLAM when measured, in MB. */
  memoryMB?: number;
  /** The SLAM needs a desktop browser for this recording. */
  desktopOnly?: boolean;
  /** Where a followed run starts the camera: this far behind the sensor (horizontally) and above it, in m.
   *  Scales with the scene (a room against a street); the page has a default for entries without it. */
  followCamera?: FollowCamera;
};

export type FollowCamera = { backM: number; upM: number };

/** The camera spot of a recording without `followCamera`: a room-sized scene. */
export const DEFAULT_FOLLOW_CAMERA: FollowCamera = { backM: 5, upM: 3 };

/** The selector text of a recording, from its fields: name, then setting, download, memory and the
 *  desktop note, in brackets. */
export function recordingLabel(entry: RecordingEntry): string {
  const parts: string[] = [];
  if (entry.setting) parts.push(entry.setting);
  if (entry.downloadMB !== undefined) parts.push(`~${entry.downloadMB} MB download`);
  if (entry.memoryMB !== undefined) {
    parts.push(entry.memoryMB >= 1000
      ? `~${(entry.memoryMB / 1000).toFixed(1)} GB memory`
      : `~${entry.memoryMB} MB memory`);
  }
  if (entry.desktopOnly) parts.push("desktop");
  return parts.length > 0 ? `${entry.name} (${parts.join(", ")})` : entry.name;
}

export function parseRecordings(json: unknown): RecordingEntry[] {
  if (!Array.isArray(json)) throw new Error("recordings.json must be a list");
  return json.map((entry: unknown) => {
    if (!isObject(entry) || typeof entry.name !== "string" || typeof entry.config !== "string" ||
        typeof entry.flySpeed !== "number" || !Number.isFinite(entry.flySpeed) || entry.flySpeed <= 0) {
      throw new Error("recordings.json entries need a name, a config and a positive flySpeed");
    }
    if (/[\\/]/.test(entry.name)) throw new Error("recording name is not a plain name");
    const parsed: RecordingEntry = { name: entry.name, config: entry.config, flySpeed: entry.flySpeed };
    if (entry.setting !== undefined) {
      if (typeof entry.setting !== "string") throw new Error("recording setting must be a string");
      parsed.setting = entry.setting;
    }
    for (const key of ["downloadMB", "memoryMB"] as const) {
      const value = entry[key];
      if (value !== undefined) {
        if (typeof value !== "number" || !Number.isFinite(value) || value < 0) {
          throw new Error(`recording ${key} must be a non-negative number`);
        }
        parsed[key] = value;
      }
    }
    if (entry.desktopOnly !== undefined) {
      if (typeof entry.desktopOnly !== "boolean") throw new Error("recording desktopOnly must be a boolean");
      parsed.desktopOnly = entry.desktopOnly;
    }
    if (entry.followCamera !== undefined) {
      const spot = entry.followCamera;
      if (!isObject(spot) || typeof spot.backM !== "number" || typeof spot.upM !== "number" ||
          !Number.isFinite(spot.backM) || !Number.isFinite(spot.upM) || spot.backM < 0 || spot.upM < 0) {
        throw new Error("recording followCamera needs non-negative backM and upM");
      }
      parsed.followCamera = { backM: spot.backM, upM: spot.upM };
    }
    return parsed;
  });
}

export type Frame = {
  /** Clear the accumulated map and trajectory (the replay was reset). */
  reset: boolean;
  /** The back end moved the map (pose graph, a loop correction): drop the shown map before the
   *  increments of this frame. */
  mapCleared: boolean;
  /** The published pose now (map frame with pose graph): x y z roll pitch yaw, or null before the first pose. */
  pose: Float64Array | null;
  /** Recording time reached, seconds since the first record. */
  simS: number;
  scansDone: number;
  scansTotal: number;
  finished: boolean;
  /** Seconds of recording received but not yet replayed. */
  bufferedS: number;
  /** Bytes transferred for the chunks so far (compressed on the wire when served so). */
  downloadedBytes: number;
  /** Size of the WebAssembly memory of the SLAM (the worker's heap), bytes. */
  wasmHeapBytes: number;
  /** One row per scan processed: t, x, y, z, roll, pitch, yaw, slam_ms (8 doubles). */
  results: Float64Array;
  /** Map points gained: x, y, z, intensity (4 floats each). */
  mapPoints: Float32Array;
  /** Last processed scan in the map frame (4 floats per point), or null when no scan was processed. */
  scanPoints: Float32Array | null;
};

export type WorkerCommand =
  | { type: "load"; baseUrl: string; config: string }
  | { type: "play" }
  | { type: "pause" }
  | { type: "step" }
  | { type: "reset" }
  | { type: "speed"; speed: Speed };

export type WorkerEvent =
  | { type: "loaded"; manifest: Manifest }
  | { type: "frame"; frame: Frame }
  | { type: "status"; playing: boolean; finished: boolean }
  | { type: "error"; message: string };

function isObject(value: unknown): value is Record<string, unknown> {
  return typeof value === "object" && value !== null;
}

function hasNumbers(record: Record<string, unknown>, keys: readonly string[]): boolean {
  return keys.every((key) => typeof record[key] === "number" && Number.isFinite(record[key]));
}

/** Validates a manifest read from the network. Throws on anything the demo cannot play. */
export function parseManifest(json: unknown): Manifest {
  if (!isObject(json) || json.format !== "mslam-chunks" || json.version !== 1) {
    throw new Error("not an mslam chunk manifest");
  }
  if (typeof json.name !== "string" || !Array.isArray(json.chunks)) {
    throw new Error("manifest has no name or chunk list");
  }
  if (!hasNumbers(json, ["point_unit_um", "chunk_seconds", "duration_s", "scans", "imus", "points",
    "points_clamped", "intensity_changed", "max_quant_error_m", "raw_bytes"])) {
    throw new Error("manifest has a missing or non-numeric field");
  }
  const chunks: ChunkInfo[] = json.chunks.map((entry: unknown) => {
    if (!isObject(entry) || typeof entry.file !== "string" ||
        !hasNumbers(entry, ["bytes", "first_s", "last_s", "scans", "imus"])) {
      throw new Error("manifest has a malformed chunk entry");
    }
    if (/[\\/]/.test(entry.file)) {
      throw new Error("manifest chunk name is not a plain file name");
    }
    if (entry.hash !== undefined && (typeof entry.hash !== "string" || !/^[0-9a-f]{8,64}$/.test(entry.hash))) {
      throw new Error("manifest chunk hash is not a hex string");
    }
    return entry as unknown as ChunkInfo;
  });
  return { ...(json as unknown as Manifest), chunks };
}

/**
 * Where a chunk is fetched from. The query carries the content hash: the path is what the server's caching and
 * compression rules go by (unchanged), the query is what a browser keys its cache on, so a stale or broken copy
 * cached under the plain name (immutable for a year) is never used. A manifest without hashes gets no query.
 */
export function chunkUrl(baseUrl: string, info: Pick<ChunkInfo, "file" | "hash">): string {
  return info.hash ? `${baseUrl}${info.file}?v=${info.hash}` : `${baseUrl}${info.file}`;
}

/** The first bytes of every chunk (wasm/ChunkFormat.hh). */
export const CHUNK_MAGIC = "MSCHUNK1";

/**
 * Why a fetched chunk cannot be used, or null when it looks right: the wrong size (an empty or cut body, or a
 * body of another version) or the wrong magic. `bytes` is the decoded body, the size the manifest records.
 */
export function chunkProblem(bytes: Uint8Array, info: Pick<ChunkInfo, "file" | "bytes">): string | null {
  if (bytes.length !== info.bytes) {
    return `${bytes.length} bytes received, the manifest says ${info.bytes}`;
  }
  for (let i = 0; i < CHUNK_MAGIC.length; i += 1) {
    if (bytes[i] !== CHUNK_MAGIC.charCodeAt(i)) return "not an mslam chunk (bad magic)";
  }
  return null;
}
