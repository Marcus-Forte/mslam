// Messages between the demo page and its SLAM worker (slam.worker.ts), and the manifest of a
// recording (written by wasm/pbscan_to_chunks.cc and wasm/precompress.sh).

export type Speed = 1 | 2 | 4 | "max";

export type ChunkInfo = {
  file: string;
  bytes: number;
  first_s: number;
  last_s: number;
  scans: number;
  imus: number;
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

export type Frame = {
  /** Clear the accumulated map and trajectory (the replay was reset). */
  reset: boolean;
  /** Recording time reached, seconds since the first record. */
  simS: number;
  scansDone: number;
  scansTotal: number;
  finished: boolean;
  /** Seconds of recording received but not yet replayed. */
  bufferedS: number;
  /** Bytes transferred for the chunks so far (compressed on the wire when served so). */
  downloadedBytes: number;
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
    return entry as unknown as ChunkInfo;
  });
  return { ...(json as unknown as Manifest), chunks };
}
