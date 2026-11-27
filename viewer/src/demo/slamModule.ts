// Typed view of the Emscripten module built from wasm/web_api.cc (see wasm/CMakeLists.txt). Only the
// members the demo uses. Heap views are read through the module each time: they are replaced when
// the memory grows.

export type MslamModule = {
  HEAPU8: Uint8Array;
  HEAPF32: Float32Array;
  HEAPF64: Float64Array;
  UTF8ToString(pointer: number): string;
  FS: { writeFile(path: string, data: string | Uint8Array): void };
  _malloc(size: number): number;
  _free(pointer: number): void;
  _mslam_init(configPath: number): number;
  _mslam_error(): number;
  _mslam_push_chunk(data: number, size: number): number;
  _mslam_end_input(): void;
  _mslam_advance(untilSeconds: number, maxScans: number): number;
  _mslam_finished(): number;
  _mslam_scans(): number;
  _mslam_map_count(): number;
  _mslam_map_ptr(): number;
  _mslam_scan_count(): number;
  _mslam_scan_ptr(): number;
  _mslam_result_count(): number;
  _mslam_result_ptr(): number;
  _mslam_clear_outputs(): void;
  _mslam_map_cleared(): number;
  _mslam_pose_ptr(): number;
};

type ModuleFactory = (options: { locateFile: (path: string) => string }) => Promise<MslamModule>;

/** Loads the module from `base` (the directory holding mslam_web.js and mslam_web.wasm). */
export async function loadMslamModule(base: string): Promise<MslamModule> {
  const url = new URL(`${base}mslam_web.js`, self.location.href).href;
  const loaded: unknown = await import(/* @vite-ignore */ url);
  if (typeof loaded !== "object" || loaded === null || !("default" in loaded) ||
      typeof loaded.default !== "function") {
    throw new Error(`${url} does not export the module factory`);
  }
  const factory = loaded.default as ModuleFactory;
  return factory({ locateFile: (path: string) => `${base}${path}` });
}

/** Throws the message of the last failed call (mslam_error) when `code` is negative. */
export function check(mod: MslamModule, code: number, what: string): void {
  if (code < 0) {
    throw new Error(`${what}: ${mod.UTF8ToString(mod._mslam_error())}`);
  }
}
