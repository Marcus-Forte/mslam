#!/usr/bin/env bash
# Assembles the dependency directory of the WebAssembly build (cmake/wasm.cmake). Run it in the
# native dev container (mdnf1992/cpp-dev), which has the Debian packages of the native build:
#
#   docker exec mslam-claude bash /workspaces/mslam/wasm/fetch_deps.sh /workspaces/tmp/wasm-deps
#
# Eigen (libeigen3-dev 5.0.1), spdlog (1.17.0) and fmt (12.2.1) are copied from /usr: headers only,
# so the same versions as the native build. jsoncpp 1.9.8 comes from the upstream tarball below (the
# headers and sources of one tree), checked against its SHA-256.
set -euo pipefail

deps="${1:?usage: fetch_deps.sh <deps dir>}"
jsoncpp_url=https://github.com/open-source-parsers/jsoncpp/archive/refs/tags/1.9.8.tar.gz
jsoncpp_sha256=51828cf3574281d2b79ec2a1c56a9e4c20cc1103711321ea96384cffb8d2d904

rm -rf "$deps"
mkdir -p "$deps/include" "$deps/share/eigen3" "$deps/jsoncpp-src"
cp -r /usr/include/eigen3 "$deps/include/"
cp -r /usr/share/eigen3/cmake "$deps/share/eigen3/"
cp -r /usr/include/spdlog /usr/include/fmt "$deps/include/"

tarball="$(mktemp)"
curl -fsSL -o "$tarball" "$jsoncpp_url"
echo "$jsoncpp_sha256  $tarball" | sha256sum -c -
tar -xzf "$tarball" -C "$deps/jsoncpp-src" --strip-components=1
# The sources include <jsoncpp/json/...> (the Debian layout of libjsoncpp-dev), so do the same.
mkdir -p "$deps/include/jsoncpp"
cp -r "$deps/jsoncpp-src/include/json" "$deps/include/jsoncpp/"
rm -f "$tarball"
echo "dependencies in $deps"
