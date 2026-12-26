# SPDX-License-Identifier: GPL-3.0-only
"""HTTP server for the viewer: live frames from a trainer, recorded replays, or both.

Standalone, to rewatch a finished run without training:
    rl/.venv/bin/python rl/server.py            # http://localhost:8765/?replay=<run>

Only binds 127.0.0.1. Serves files from rl/viewer and the replay.bin of runs.
"""

import argparse
import json
import re
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
VIEWER = HERE / "viewer"
RUNS = HERE / "runs"
TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript", ".json": "application/json",
         ".bin": "application/octet-stream"}


def runs_with_replay():
    if not RUNS.exists():
        return []
    rs = [p.parent for p in RUNS.glob("*/replay.bin")]
    return [dict(run=r.name, mtime=(r / "replay.bin").stat().st_mtime) for r in sorted(rs, key=lambda r: -(r / "replay.bin").stat().st_mtime)]


def serve(port, live=None):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def send(self, body, ctype, code=200):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path, _, query = self.path.partition("?")
            q = dict(p.split("=", 1) for p in query.split("&") if "=" in p)
            try:
                if path == "/frames" and live:
                    fr = live.frames_since(int(q.get("since", -1)))
                    head = np.array([len(fr), live.layout["n"]], np.int32).tobytes()
                    meta = np.array([[f[0], f[1]] for f in fr], np.int32).tobytes()
                    self.send(head + meta + b"".join(f[2] for f in fr), "application/octet-stream")
                elif path == "/stats" and live:
                    with live.lock:
                        body = json.dumps(dict(curves=live.curves, status=live.status)).encode()
                    self.send(body, "application/json")
                elif path == "/layout" and live:
                    self.send(json.dumps(live.layout).encode(), "application/json")
                elif path == "/runs":
                    self.send(json.dumps(dict(live=bool(live), replays=runs_with_replay())).encode(), "application/json")
                elif path == "/replay.bin":
                    run = q.get("run", "")
                    f = RUNS / run / "replay.bin"
                    # Run names are folder names only; refuse anything path-like.
                    if not re.fullmatch(r"[A-Za-z0-9_.-]+", run) or not f.is_file():
                        return self.send(b"no replay recorded for that run", "text/plain", 404)
                    self.send(f.read_bytes(), "application/octet-stream")
                else:
                    name = "index.html" if path in ("/", "") else path.lstrip("/")
                    f = (VIEWER / name).resolve()
                    if VIEWER not in f.parents or not f.is_file():
                        return self.send(b"not found", "text/plain", 404)
                    self.send(f.read_bytes(), TYPES.get(f.suffix, "application/octet-stream"))
            except (BrokenPipeError, ConnectionResetError):
                pass

    srv = ThreadingHTTPServer(("127.0.0.1", port), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8765)
    a = ap.parse_args()
    serve(a.port)
    rs = runs_with_replay()
    print(f"replays: {[r['run'] for r in rs] or 'none yet (run rl/record.py <run>)'}")
    print(f"open http://localhost:{a.port}/?replay={rs[0]['run'] if rs else '<run>'}", flush=True)
    threading.Event().wait()
