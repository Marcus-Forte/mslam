#!/usr/bin/env bash
# One command: converts the recording to chunks (once), builds the WebAssembly SLAM and the browser
# demo, assembles the site and serves it on http://localhost:<port>/ (default 8080).
#
#   web-demo/run.sh [port]
#
# Needs Docker. The native steps run in the dev container (mdnf1992/cpp-dev, started on demand with the
# repository and the workspace tmp/ mounted); the wasm build runs in the pinned emscripten/emsdk image.
# Large files (chunks, the wasm build, the site) go to $WORK (default: the workspace tmp/ directory,
# next to repos/), never into the repository. Both recordings are converted (existing chunks are kept);
# RECORDING=<name> converts only that one. Each recording names its configuration and fly speed below.
set -euo pipefail

repo="$(cd "$(dirname "$0")/.." && pwd)"
port="${1:-8080}"
work="${MSLAM_WORK_DIR:-$(cd "$repo/../.." && pwd)/tmp}"
# name | configuration (copied into the site; the browser needs num_threads 1) | fly speed m/s
recordings=(
  "living_room_garden|test/integration/mslam.jsonc|3"
  "neighboorhood|test/integration/mslam_neighborhood.jsonc|12"
)
native_image="mdnf1992/cpp-dev"
emsdk_image="emscripten/emsdk:7.0.1@sha256:73aece2e0ab748487945ad117b79fc4d277e9f656e54fc800a9b1a0a6562715b"
container="mslam-claude"
data="$work/mslam-web-data"
site="$work/mslam-web-site"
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
  recording="${entry%%|*}"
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

log "site in $site"
rm -rf "$site"
mkdir -p "$site/wasm" "$site/config" "$site/data"
cp -R "$repo/viewer/dist/." "$site/"
cp "$wasm_build/wasm/mslam_web.js" "$wasm_build/wasm/mslam_web.wasm" "$site/wasm/"
# Each recording's configuration: the repository's file, with num_threads 1 (the browser replay is
# single-threaded; the results do not depend on the thread count).
for entry in "${recordings[@]}"; do
  IFS='|' read -r recording config fly <<<"$entry"
  [ -f "$data/$recording/manifest.json" ] || continue
  cp -R "$data/$recording" "$site/data/$recording"
  # A configuration without the key already runs one thread (the default).
  sed 's/"num_threads": [0-9]*/"num_threads": 1/' "$repo/$config" > "$site/config/$recording.jsonc"
done
python3 -I - "$site/data" "$(printf '%s\n' "${recordings[@]}" | sed 's/^\([^|]*\)|[^|]*|/\1|/')" <<'PY'
import json, os, sys
root = sys.argv[1]
entries = []
for line in sys.argv[2].splitlines():
    name, _, fly = line.partition("|")
    if os.path.isfile(os.path.join(root, name, "manifest.json")):
        entries.append({"name": name, "config": f"config/{name}.jsonc", "flySpeed": float(fly)})
with open(os.path.join(root, "recordings.json"), "w") as f:
    json.dump(entries, f, indent=1)
print("recordings:", ", ".join(e["name"] for e in entries))
PY

log "serving http://localhost:$port/ (Ctrl-C to stop)"
exec python3 -I "$repo/web-demo/serve.py" "$site" "$port"
