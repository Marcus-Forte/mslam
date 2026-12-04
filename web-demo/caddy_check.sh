#!/usr/bin/env bash
# Serves a built site with the real Caddy rules of the server and checks what a browser would see for a chunk
# URL with the content-hash query (chunk_NNNN.mslc?v=<hash>): the .br copy is served through the plain path
# (content negotiation ignores the query), with the immutable Cache-Control, and the copies are not reachable
# by their own names. The `slam.facanhaforte.com` block of the server's Caddyfile is used as it is, with only
# the address changed to :8090. Nothing on the server is touched. Needs Docker.
#
#   web-demo/caddy_check.sh <site dir> <server Caddyfile>
#   web-demo/caddy_check.sh ~/workspace/tmp/slam-demo-public ~/workspace/server/Caddyfile
set -euo pipefail

[ "$#" -eq 2 ] || { echo "usage: web-demo/caddy_check.sh <site dir> <server Caddyfile>" >&2; exit 2; }
site="$(cd "$1" && pwd)"
caddyfile="$2"
image="caddy:2.11.9-alpine"
port=8090
name="mslam-caddy-check"
tmp="$(mktemp -d)"
trap 'docker rm -f "$name" >/dev/null 2>&1 || true; rm -rf "$tmp"' EXIT

# The block of the demo: from its address line to the closing brace at column 0.
awk '/^slam\.facanhaforte\.com[[:space:]]*\{/ {on=1; print ":'"$port"' {"; next} on {print} on && /^\}/ {exit}' "$caddyfile" > "$tmp/Caddyfile"
[ -s "$tmp/Caddyfile" ] || { echo "no slam.facanhaforte.com block in $caddyfile" >&2; exit 1; }
# Plain HTTP on a local port: no certificates, no global options.
printf '{\n\tauto_https off\n\tadmin off\n}\n' | cat - "$tmp/Caddyfile" > "$tmp/Caddyfile.full"

docker rm -f "$name" >/dev/null 2>&1 || true
docker run -d --name "$name" -p "$port:$port" -v "$tmp/Caddyfile.full:/etc/caddy/Caddyfile:ro" -v "$site:/srv/slam-demo:ro" "$image" >/dev/null
for _ in $(seq 1 40); do curl -s -o /dev/null "http://localhost:$port/" && break; sleep 0.25; done

fail=0
check() { if [ "$2" = "$3" ]; then echo "ok   $1 ($2)"; else echo "FAIL $1: got '$2', wanted '$3'"; fail=1; fi; }
header() { tr -d '\r' | awk -v key="$1" 'tolower($1) == tolower(key ":") {sub(/^[^:]*: */, ""); print; exit}'; }

# A chunk of each recording: its first one, with the hash from the manifest.
for recording in $(ls "$site/data"); do
  [ -f "$site/data/$recording/manifest.json" ] || continue
  file="$(python3 -I -c 'import json,sys; c=json.load(open(sys.argv[1]))["chunks"][0]; print(c["file"], c.get("hash", ""))' "$site/data/$recording/manifest.json")"
  chunk="${file% *}"; hash="${file#* }"
  [ -n "$hash" ] || { echo "FAIL $recording: the manifest has no chunk hashes"; fail=1; continue; }
  url="http://localhost:$port/data/$recording/$chunk?v=$hash"
  plain="http://localhost:$port/data/$recording/$chunk"
  echo "== $recording: $chunk?v=$hash"
  head="$(curl -s -D - -o /dev/null -H 'Accept-Encoding: br' "$url")"
  check "status with ?v=" "$(printf '%s' "$head" | head -1 | tr -d '\r' | awk '{print $2}')" 200
  check "content-encoding with ?v= (Accept-Encoding: br)" "$(printf '%s' "$head" | header content-encoding)" br
  check "cache-control with ?v=" "$(printf '%s' "$head" | header cache-control)" "public, max-age=31536000, immutable"
  check "content-length with ?v= is that of the .br copy" "$(printf '%s' "$head" | header content-length)" "$(wc -c < "$site/data/$recording/$chunk.br" | tr -d ' ')"
  head="$(curl -s -D - -o /dev/null -H 'Accept-Encoding: gzip' "$url")"
  check "content-encoding with ?v= (Accept-Encoding: gzip)" "$(printf '%s' "$head" | header content-encoding)" gzip
  # The body decodes to the chunk whose hash the manifest records.
  got="$(curl -s -H 'Accept-Encoding: gzip' "$url" | gunzip | shasum -a 256 | cut -c1-12)"
  check "the gzip body decodes to the chunk with that hash" "$got" "$hash"
  head="$(curl -s -D - -o /dev/null "$plain")"
  check "cache-control of the plain path (unchanged)" "$(printf '%s' "$head" | header cache-control)" "public, max-age=31536000, immutable"
  check "the .br copy is not served by its own name" "$(curl -s -o /dev/null -w '%{http_code}' "$plain.br?v=$hash")" 404
  check "manifest.json is revalidated" "$(curl -s -D - -o /dev/null "http://localhost:$port/data/$recording/manifest.json" | header cache-control)" no-cache
done
[ "$fail" -eq 0 ] && echo "all Caddy checks passed" || { echo "Caddy checks failed"; exit 1; }
