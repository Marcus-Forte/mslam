#!/usr/bin/env python3
"""Static server for the streaming SLAM demo, with precompressed files.

Serves a directory like Caddy with `precompressed br gzip`: a request for X gets X.br when the
client accepts br and that file exists, else X.gz for gzip, else X. The browser decodes the body
itself, so the worker's fetch() of a chunk sees the chunk bytes and the transfer size shows the
compression. Only the standard library; paths are confined to the root.

    python3 -I web-demo/serve.py <root> [port]
"""

import http.server
import os
import sys
from urllib.parse import unquote, urlsplit

CONTENT_TYPES = {
    ".html": "text/html; charset=utf-8",
    ".js": "text/javascript; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".json": "application/json",
    ".jsonc": "text/plain; charset=utf-8",
    ".wasm": "application/wasm",
    ".mslc": "application/octet-stream",
}


class Handler(http.server.SimpleHTTPRequestHandler):
    root = "."

    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=self.root, **kwargs)

    def log_message(self, fmt, *args):  # keep the terminal for the demo's own messages
        if os.environ.get("MSLAM_DEMO_LOG"):
            super().log_message(fmt, *args)

    def translate_path(self, path):
        path = unquote(urlsplit(path).path)
        if path in ("", "/"):
            path = "/index.html"
        full = os.path.normpath(os.path.join(self.root, path.lstrip("/")))
        if not full.startswith(os.path.normpath(self.root) + os.sep):
            return os.path.join(self.root, "__forbidden__")
        return full

    def do_GET(self):
        self.send_file(head_only=False)

    def do_HEAD(self):
        self.send_file(head_only=True)

    def send_file(self, head_only):
        source = self.translate_path(self.path)
        if not os.path.isfile(source):
            self.send_error(404, "not found")
            return
        accepted = self.headers.get("Accept-Encoding", "")
        choice = None
        for coding, suffix in (("br", ".br"), ("gzip", ".gz")):
            if coding in accepted and os.path.isfile(source + suffix):
                choice = (coding, source + suffix)
                break
        path, encoding = (choice[1], choice[0]) if choice else (source, None)

        extension = os.path.splitext(source)[1]
        self.send_response(200)
        self.send_header("Content-Type", CONTENT_TYPES.get(extension, "application/octet-stream"))
        self.send_header("Content-Length", str(os.path.getsize(path)))
        self.send_header("Cache-Control", "no-cache")
        if encoding:
            self.send_header("Content-Encoding", encoding)
        self.send_header("Vary", "Accept-Encoding")
        self.end_headers()
        if not head_only:
            with open(path, "rb") as body:
                while True:
                    block = body.read(1 << 20)
                    if not block:
                        break
                    self.wfile.write(block)


def main(argv):
    if len(argv) not in (2, 3):
        print(__doc__)
        return 2
    root = os.path.abspath(argv[1])
    port = int(argv[2]) if len(argv) == 3 else 8080
    Handler.root = root
    server = http.server.ThreadingHTTPServer(("127.0.0.1", port), Handler)
    print(f"serving {root} on http://localhost:{port}/", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
