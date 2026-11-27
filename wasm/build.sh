#!/usr/bin/env bash
# Builds the WebAssembly replay (mslam_replay.js and mslam_replay.wasm) with Emscripten. Run it in
# the official emscripten/emsdk image, with the repository and the dependency directory mounted
# (wasm/fetch_deps.sh builds that directory):
#
#   docker run --rm -v "$PWD":/workspaces/mslam -v <workspace tmp>:/workspaces/tmp \
#     -w /workspaces/mslam emscripten/emsdk:latest \
#     bash wasm/build.sh /workspaces/tmp/wasm-deps /workspaces/tmp/mslam-wasm
#
# Then: node <build dir>/wasm/mslam_replay.js <config.jsonc> <recording.flat> [repeats]
set -euo pipefail

deps="${1:?usage: build.sh <deps dir> <build dir>}"
build="${2:?usage: build.sh <deps dir> <build dir>}"
source_dir="$(cd "$(dirname "$0")/.." && pwd)"

emcmake cmake -S "$source_dir" -B "$build" -G "Unix Makefiles" \
  -DMSLAM_WASM=ON -DMSLAM_WASM_DEPS="$deps" -DCMAKE_BUILD_TYPE=Release
cmake --build "$build" --target mslam_replay -- -j"$(nproc)"
