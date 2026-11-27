#!/usr/bin/env bash
# One command: converts the recording to chunks (once), builds the WebAssembly SLAM and the browser
# demo, assembles the site and serves it on http://localhost:<port>/ (default 8080).
#
#   web-demo/run.sh [port]
#
# Needs Docker. The native steps run in the dev container (mdnf1992/cpp-dev, started on demand with the
# repository and the workspace tmp/ mounted); the wasm build runs in the pinned emscripten/emsdk image.
# Large files (chunks, the wasm build, the site) go to $WORK (default: the workspace tmp/ directory,
# next to repos/), never into the repository. Set RECORDING to pick another .pbscan under test/data.
set -euo pipefail

repo="$(cd "$(dirname "$0")/.." && pwd)"
port="${1:-8080}"
work="${MSLAM_WORK_DIR:-$(cd "$repo/../.." && pwd)/tmp}"
recording="${RECORDING:-living_room_garden}"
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

log "chunks for $recording"
if [ ! -f "$data/$recording/manifest.json" ]; then
  native "cmake --preset gcc >/dev/null && cmake --build build/gcc --target pbscan_to_chunks >/dev/null && \
    build/gcc/wasm/pbscan_to_chunks test/data/$recording.pbscan /workspaces/tmp/mslam-web-data/$recording && \
    bash wasm/precompress.sh /workspaces/tmp/mslam-web-data/$recording"
else
  echo "found $data/$recording (delete it to convert again)"
fi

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
cp "$repo/test/integration/mslam.jsonc" "$site/config/mslam.jsonc"
for dir in "$data"/*/; do
  [ -f "$dir/manifest.json" ] || continue
  cp -R "$dir" "$site/data/$(basename "$dir")"
done
python3 -I - "$site/data" <<'PY'
import json, os, sys
root = sys.argv[1]
names = sorted(d for d in os.listdir(root) if os.path.isfile(os.path.join(root, d, "manifest.json")))
with open(os.path.join(root, "recordings.json"), "w") as f:
    json.dump(names, f)
print("recordings:", ", ".join(names))
PY

log "serving http://localhost:$port/ (Ctrl-C to stop)"
exec python3 -I "$repo/web-demo/serve.py" "$site" "$port"
