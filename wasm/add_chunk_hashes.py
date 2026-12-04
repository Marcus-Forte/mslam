#!/usr/bin/env python3
"""Records a content hash per chunk in a recording's manifest.json.

The hash of a chunk is the first 12 hex digits of the SHA-256 of the raw (uncompressed) chunk file, stored as
`hash` in the chunk's manifest entry. The page requests `chunk_NNNN.mslc?v=<hash>`: the path, which Caddy's
immutable cache header and `precompressed br gzip` go by, stays the same, but the cache key of a browser
changes with the content. A copy cached for the plain name (a year, immutable) is then never used again, and
neither is one cached before a chunk changed. Runs on every build of the site (cheap, idempotent), and from
wasm/precompress.sh.

    python3 -I wasm/add_chunk_hashes.py <chunk directory>
"""
import hashlib
import json
import os
import sys

HASH_HEX_DIGITS = 12


def chunk_hash(path: str) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()[:HASH_HEX_DIGITS]


def main(argv: list[str]) -> int:
    if len(argv) != 2:
        print("usage: add_chunk_hashes.py <chunk directory>", file=sys.stderr)
        return 2
    directory = argv[1]
    manifest_path = os.path.join(directory, "manifest.json")
    with open(manifest_path) as f:
        manifest = json.load(f)
    for chunk in manifest["chunks"]:
        path = os.path.join(directory, chunk["file"])
        # An empty or cut chunk (an interrupted write) must never get a hash: it would be published as good.
        if os.path.getsize(path) != chunk["bytes"]:
            print(f'{path}: {os.path.getsize(path)} bytes, the manifest says {chunk["bytes"]}', file=sys.stderr)
            return 1
        chunk["hash"] = chunk_hash(path)
    with open(manifest_path, "w") as f:
        json.dump(manifest, f, indent=1)
    print(f'{manifest["name"]}: {len(manifest["chunks"])} chunk hashes')
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
