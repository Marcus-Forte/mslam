#!/usr/bin/env bash
# Builds the complete streaming SLAM demo into a folder and exits: the page (index.html, also
# demo.html), the viewer's assets, the WebAssembly SLAM (wasm/), each recording's configuration
# (config/), the recordings (data/<name>/: chunks with their .br and .gz copies, manifest.json) and
# data/recordings.json. The folder is the site root: serve it as is (web-demo/run.sh does, locally),
# or copy it to the server (see server/readme.md, "SLAM demo").
#
#   web-demo/build_site.sh <out dir>
#
# Converts the recordings once (existing chunks are kept; RECORDING=<name> converts only that one).
# Needs Docker: the native steps run in the dev container (mdnf1992/cpp-dev, started on demand with the
# repository and the workspace tmp/ mounted), the wasm build in the pinned emscripten/emsdk image.
# Large files (chunks, the wasm build) go to $MSLAM_WORK_DIR (default: the workspace tmp/ directory,
# next to repos/), never into the repository.
set -euo pipefail

if [ "$#" -ne 1 ]; then
  echo "usage: web-demo/build_site.sh <out dir>" >&2
  exit 2
fi
out="$1"
repo="$(cd "$(dirname "$0")/.." && pwd)"
work="${MSLAM_WORK_DIR:-$(cd "$repo/../.." && pwd)/tmp}"
# The recordings, in the order of the selector (the first one is the default). Fields:
#   name | configuration (the repository's file; the browser runs num_threads 1) | fly speed m/s |
#   setting | measured peak SLAM memory in MB (empty: not measured) | desktop only (1/0) |
#   where a followed start puts the camera: metres behind the sensor | metres above it
recordings=(
  "full-house|test/integration/mslam_pose_graph.jsonc|2|indoor, whole house|88|0|4|2.5"
  "neighboorhood|test/integration/mslam_neighborhood.jsonc|12|outdoor, 214 m walk|919|1|9|5"
)
native_image="mdnf1992/cpp-dev"
emsdk_image="emscripten/emsdk:7.0.1@sha256:73aece2e0ab748487945ad117b79fc4d277e9f656e54fc800a9b1a0a6562715b"
container="mslam-claude"
data="$work/mslam-web-data"
wasm_build="$work/mslam-wasm-web"
deps="$work/wasm-deps"

log() { printf '\n== %s\n' "$*"; }

command -v docker >/dev/null || { echo "docker is needed" >&2; exit 1; }
mkdir -p "$work" "$data"

# The dev container: running, with this repository and the workspace tmp/ mounted.
if [ "$(docker inspect -f '{{.State.Running}}' "$container" 2>/dev/null || echo false)" != "true" ]; then
  docker rm -f "$container" >/dev/null 2>&1 || true
  docker run -d --name "$container" -v "$repo":/workspaces/mslam -v mslam-build-claude:/workspaces/mslam/build \
    -v "$work":/workspaces/tmp -w /workspaces/mslam "$native_image" sleep infinity >/dev/null
fi
native() { docker exec "$container" bash -lc "cd /workspaces/mslam && $1"; }

for entry in "${recordings[@]}"; do
  IFS='|' read -r recording _ _ _ _ _ <<<"$entry"
  if [ -n "${RECORDING:-}" ] && [ "$RECORDING" != "$recording" ]; then
    continue
  fi
  log "chunks for $recording"
  if [ ! -f "$data/$recording/manifest.json" ]; then
    native "cmake --preset gcc >/dev/null && cmake --build build/gcc --target pbscan_to_chunks >/dev/null && \
      build/gcc/wasm/pbscan_to_chunks test/data/$recording.pbscan /workspaces/tmp/mslam-web-data/$recording && \
      bash wasm/precompress.sh /workspaces/tmp/mslam-web-data/$recording"
  else
    echo "found $data/$recording (delete it to convert again)"
  fi
done

# The content hash of every chunk, in each manifest: the page asks for chunk_NNNN.mslc?v=<hash>, so a copy a
# browser cached under an older or broken body of the same path (Caddy marks chunks immutable for a year)
# is never used again. Always run: it is cheap, idempotent, and covers recordings converted before it existed.
for entry in "${recordings[@]}"; do
  IFS='|' read -r recording _ <<<"$entry"
  [ -f "$data/$recording/manifest.json" ] || continue
  python3 -I "$repo/wasm/add_chunk_hashes.py" "$data/$recording"
done

log "dependencies for the wasm build"
if [ ! -d "$deps/share/eigen3/cmake" ]; then
  native "bash wasm/fetch_deps.sh /workspaces/tmp/wasm-deps"
fi

log "WebAssembly SLAM ($emsdk_image)"
docker run --rm -v "$repo":/workspaces/mslam -v "$work":/workspaces/tmp -w /workspaces/mslam \
  "$emsdk_image" bash wasm/build.sh /workspaces/tmp/wasm-deps /workspaces/tmp/mslam-wasm-web >"$work/mslam-wasm-web.log" 2>&1 \
  || { tail -30 "$work/mslam-wasm-web.log"; exit 1; }
echo "build log: $work/mslam-wasm-web.log"

log "browser demo (viewer/, Vite)"
native "cd viewer && { [ -d node_modules/three ] || npm ci >/dev/null 2>&1; } && npm run build >/tmp/viewer-build.log 2>&1 || (tail -30 /tmp/viewer-build.log; exit 1)"

log "site in $out"
rm -rf "$out"
mkdir -p "$out/wasm" "$out/config" "$out/data"
cp -R "$repo/viewer/dist/." "$out/"
# The site root is the demo page: index.html, so that the bare host name serves it.
cp "$repo/viewer/dist/demo.html" "$out/index.html"
cp "$wasm_build/wasm/mslam_web.js" "$wasm_build/wasm/mslam_web.wasm" "$out/wasm/"
# Each recording's configuration: the repository's file, with num_threads 1 (the browser replay is
# single-threaded; the results do not depend on the thread count). A configuration without the key
# already runs one thread (the default).
# An empty copy (left by an interrupted compression) is served as a valid encoding of nothing, and the
# replay then fails on the chunk: refuse it here, before anything is copied.
empty=$(find "$data" \( -name '*.br' -o -name '*.gz' \) -size 0 | wc -l | tr -d ' ')
[ "$empty" -eq 0 ] || { echo "$empty empty compressed copies in $data: delete them and rerun wasm/precompress.sh" >&2; exit 1; }

for entry in "${recordings[@]}"; do
  IFS='|' read -r recording config _ <<<"$entry"
  [ -f "$data/$recording/manifest.json" ] || continue
  cp -R "$data/$recording" "$out/data/$recording"
  sed 's/"num_threads": [0-9]*/"num_threads": 1/' "$repo/$config" > "$out/config/$recording.jsonc"
done
# The table, as lines the python step reads (a line per recording, fields separated by tabs).
table="$(for entry in "${recordings[@]}"; do IFS='|' read -r n _ f s m d b u <<<"$entry"; printf '%s\t%s\t%s\t%s\t%s\t%s\t%s\n' "$n" "$f" "$s" "$m" "$d" "$b" "$u"; done)"
python3 -I - "$out/data" "$table" <<'PY'
import json, os, sys
root, table = sys.argv[1], sys.argv[2]
entries = []
for line in table.splitlines():
    name, fly, setting, memory, desktop, back, up = line.split("\t")
    manifest_path = os.path.join(root, name, "manifest.json")
    if not os.path.isfile(manifest_path):
        continue
    with open(manifest_path) as f:
        manifest = json.load(f)
    # The bytes a full play downloads: the brotli copies (what Caddy serves to br clients).
    download = manifest.get("br_bytes", manifest.get("gz_bytes", manifest["raw_bytes"]))
    entry = {
        "name": name,
        "config": f"config/{name}.jsonc",
        "flySpeed": float(fly),
        "setting": setting,
        "downloadMB": round(download / 1e6),
        "desktopOnly": desktop == "1",
        "followCamera": {"backM": float(back), "upM": float(up)},
    }
    if memory:
        entry["memoryMB"] = int(memory)
    entries.append(entry)
with open(os.path.join(root, "recordings.json"), "w") as f:
    json.dump(entries, f, indent=1)
print("recordings:", ", ".join(e["name"] for e in entries))
PY
echo "site ready: $out"
