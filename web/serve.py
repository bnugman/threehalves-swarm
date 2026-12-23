#!/usr/bin/env python3
"""Zero-dependency HTTP server for the Threehalves Three.js grassy-hills minigame.

Serves:
  /             -> ./web/
  /urdf/...     -> ../SatyressPublic/urdf/... (read-only upstream assets)
"""

from __future__ import annotations

import argparse
import functools
import http.server
import os
import posixpath
import socketserver
import urllib.parse
from pathlib import Path

WEB_DIR = Path(__file__).resolve().parent
REPO_ROOT = WEB_DIR.parent
UPSTREAM_URDF_DIR = (REPO_ROOT.parent / "SatyressPublic" / "urdf").resolve()


class ThreehalvesHandler(http.server.SimpleHTTPRequestHandler):
    def translate_path(self, path: str) -> str:
        parsed = urllib.parse.urlsplit(path)
        clean = posixpath.normpath(urllib.parse.unquote(parsed.path))
        if clean == "/urdf" or clean.startswith("/urdf/"):
            rel = clean[len("/urdf"):].lstrip("/")
            full = (UPSTREAM_URDF_DIR / rel).resolve()
            if not str(full).startswith(str(UPSTREAM_URDF_DIR)):
                return str(WEB_DIR / "__forbidden__")
            return str(full)
        rel = clean.lstrip("/")
        if rel == "":
            rel = "index.html"
        full = (WEB_DIR / rel).resolve()
        if not str(full).startswith(str(WEB_DIR)):
            return str(WEB_DIR / "__forbidden__")
        return str(full)

    def end_headers(self) -> None:
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Cache-Control", "no-cache")
        super().end_headers()

    def log_message(self, format: str, *args) -> None:
        # Keep terminal quiet except errors
        pass


class ThreadedHTTPServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    allow_reuse_address = True
    daemon_threads = True


def main() -> None:
    parser = argparse.ArgumentParser(description="Serve Threehalves Three.js minigame")
    parser.add_argument("--port", type=int, default=8088)
    parser.add_argument("--host", default="127.0.0.1")
    args = parser.parse_args()

    if not UPSTREAM_URDF_DIR.exists():
        raise SystemExit(f"Upstream URDF directory not found: {UPSTREAM_URDF_DIR}")

    server = ThreadedHTTPServer((args.host, args.port), ThreehalvesHandler)
    print(f"[threehalves-web] http://{args.host}:{args.port}/ (URDF -> {UPSTREAM_URDF_DIR})", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
