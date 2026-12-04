#!/usr/bin/env bash
# Writes a gzip -9 and a brotli -q 11 copy of every chunk next to it, and their sizes into the
# manifest. Caddy serves the copies with `precompressed br gzip`; web-demo/serve.py does the same.
# Runs in the dev container (brotli is installed there, apt package brotli):
#   docker exec mslam-claude bash /workspaces/mslam/wasm/precompress.sh /workspaces/tmp/mslam-web-data/living_room_garden
set -euo pipefail

dir="${1:?usage: precompress.sh <chunk directory>}"
here="$(cd "$(dirname "$0")" && pwd)"
cd "$dir"
# One process per chunk, in parallel (brotli -q 11 is about a minute per 7 MB chunk). A copy that is
# already newer than its chunk is kept.
compress_one() {
  local chunk="$1"
  if [ ! "$chunk.gz" -nt "$chunk" ]; then gzip -9 -n -c "$chunk" > "$chunk.gz.tmp" && mv "$chunk.gz.tmp" "$chunk.gz"; fi
  if [ ! "$chunk.br" -nt "$chunk" ]; then brotli -q 11 -c "$chunk" > "$chunk.br.tmp" && mv "$chunk.br.tmp" "$chunk.br"; fi
}
export -f compress_one
ls chunk_*.mslc | xargs -P "$(nproc)" -I{} bash -c 'compress_one "$@"' _ {}

python3 -I - manifest.json <<'PY'
import json, os, sys

path = sys.argv[1]
with open(path) as f:
    manifest = json.load(f)
totals = {"gz": 0, "br": 0}
for chunk in manifest["chunks"]:
    for kind in ("gz", "br"):
        name = f'{chunk["file"]}.{kind}'
        chunk[f"{kind}_file"] = name
        chunk[f"{kind}_bytes"] = os.path.getsize(name)
        totals[kind] += chunk[f"{kind}_bytes"]
manifest["raw_bytes"] = sum(chunk["bytes"] for chunk in manifest["chunks"])
manifest["gz_bytes"] = totals["gz"]
manifest["br_bytes"] = totals["br"]
with open(path, "w") as f:
    json.dump(manifest, f, indent=1)
print(f'{manifest["name"]}: {len(manifest["chunks"])} chunks, raw {manifest["raw_bytes"]} B, '
      f'gzip {totals["gz"]} B, brotli {totals["br"]} B')
PY

# The content hash of each chunk (the page requests chunk_NNNN.mslc?v=<hash>, see add_chunk_hashes.py).
python3 -I "$here/add_chunk_hashes.py" .
