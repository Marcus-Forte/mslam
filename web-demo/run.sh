#!/usr/bin/env bash
# One command for the local demo: builds the site (web-demo/build_site.sh) into the workspace tmp/
# directory and serves it on http://localhost:<port>/ (default 8080). Ctrl-C stops the server.
#
#   web-demo/run.sh [port]
#
# Build only, for the server: web-demo/build_site.sh <out dir> (see server/readme.md, "SLAM demo").
set -euo pipefail

repo="$(cd "$(dirname "$0")/.." && pwd)"
port="${1:-8080}"
work="${MSLAM_WORK_DIR:-$(cd "$repo/../.." && pwd)/tmp}"
site="$work/mslam-web-site"

"$repo/web-demo/build_site.sh" "$site"

echo
echo "serving http://localhost:$port/ (Ctrl-C to stop)"
exec python3 -I "$repo/web-demo/serve.py" "$site" "$port"
