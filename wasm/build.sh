#!/usr/bin/env bash
# Builds the WebAssembly replay (mslam_replay.js and mslam_replay.wasm) with Emscripten. Run it in
# the official emscripten/emsdk image, with the repository and the dependency directory mounted
# (wasm/fetch_deps.sh builds that directory):
#
#   docker run --rm -v "$PWD":/workspaces/mslam -v <workspace tmp>:/workspaces/tmp \
#     -w /workspaces/mslam emscripten/emsdk:7.0.1@sha256:73aece2e0ab748487945ad117b79fc4d277e9f656e54fc800a9b1a0a6562715b \
#     bash wasm/build.sh /workspaces/tmp/wasm-deps /workspaces/tmp/mslam-wasm
#
# Outputs: mslam_replay.js/.wasm (node) and mslam_web.js/.wasm (browser module, ES module).
# Then: node <build dir>/wasm/mslam_replay.js <config.jsonc> <recording.flat|manifest.json> [repeats]
set -euo pipefail

deps="${1:?usage: build.sh <deps dir> <build dir>}"
build="${2:?usage: build.sh <deps dir> <build dir>}"
source_dir="$(cd "$(dirname "$0")/.." && pwd)"

# Optional third argument: extra CMake options, e.g. "-DMSLAM_WASM_MAXIMUM_MEMORY=512MB" (tests).
read -r -a extra <<<"${3:-}"
emcmake cmake -S "$source_dir" -B "$build" -G "Unix Makefiles" \
  -DMSLAM_WASM=ON -DMSLAM_WASM_DEPS="$deps" -DCMAKE_BUILD_TYPE=Release "${extra[@]}"
cmake --build "$build" --target mslam_replay mslam_web -- -j"$(nproc)"
