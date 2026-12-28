import { bakeRainbow } from "./colormap";
import { parsePly } from "./plyParse";

export type PlyWorkerRequest = { id: number; file: File };
export type PlyWorkerResponse =
  | {
      id: number;
      ok: true;
      positions: Float32Array;
      intensityColors: Uint8Array | null;
      rgb: Uint8Array | null;
      normals: Float32Array | null;
    }
  | { id: number; ok: false; error: string };

const scope = self as unknown as {
  onmessage: ((e: MessageEvent<PlyWorkerRequest>) => void) | null;
  postMessage(message: PlyWorkerResponse, transfer: Transferable[]): void;
};

scope.onmessage = (e) => {
  const { id, file } = e.data;
  file
    .arrayBuffer()
    .then((buffer) => {
      const { positions, intensity, rgb, normals } = parsePly(buffer);
      const intensityColors = intensity ? bakeRainbow(intensity) : null;
      const transfer: Transferable[] = [positions.buffer];
      if (intensityColors) transfer.push(intensityColors.buffer);
      if (rgb) transfer.push(rgb.buffer);
      if (normals) transfer.push(normals.buffer);
      scope.postMessage({ id, ok: true, positions, intensityColors, rgb, normals }, transfer);
    })
    .catch((error: unknown) => {
      scope.postMessage(
        { id, ok: false, error: error instanceof Error ? error.message : String(error) },
        [],
      );
    });
};
