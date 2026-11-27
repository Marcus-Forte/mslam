#!/usr/bin/env bash
# Writes a gzip -9 and a brotli -q 11 copy of every chunk next to it, and their sizes into the
# manifest. Caddy serves the copies with `precompressed br gzip`; web-demo/serve.py does the same.
# Runs in the dev container (brotli is installed there, apt package brotli):
#   docker exec mslam-claude bash /workspaces/mslam/wasm/precompress.sh /workspaces/tmp/mslam-web-data/living_room_garden
set -euo pipefail

dir="${1:?usage: precompress.sh <chunk directory>}"
cd "$dir"
for chunk in chunk_*.mslc; do
  gzip -9 -n -c "$chunk" > "$chunk.gz"
  brotli -q 11 -c "$chunk" > "$chunk.br"
done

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
