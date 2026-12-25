"""Stdlib-only HTTP + SSE server for the ns3sionna dashboard.

Endpoints:
  GET  /               -> index.html (self-contained UI)
  GET  /api/sessions   -> JSON session list for multi-session routers
                          ({"sessions": [...], "default": N|null}); empty list
                          when no session provider is configured.
  GET  /api/snapshot   -> JSON metrics snapshot (?session=N to pick one)
  GET  /api/walls      -> scene wall segments (?session=N)
  GET  /api/trajectory -> node trails for the map (?session=N)
  GET  /events         -> Server-Sent Events: one JSON snapshot per second
                          (?session=N streams that session)
  GET  /healthz        -> "ok"
  POST /api/rt_mode    -> switch a session's RT parameter bundle at runtime
                          (JSON body {"mode": 1|2|3, "session": N|null})

Two operating modes:

* **legacy (single session)** — constructed with a ``collector`` (and optional
  ``walls_provider``/``trajectory_provider``/``rt_mode_setter``); used by the
  in-process ``attach.start_dashboard`` path. No ``?session`` handling.
* **multi-session** — constructed with a ``session_resolver`` (and optionally
  ``sessions_provider``); used by the ROUTER adapter. Every read endpoint
  resolves ``?session=N`` (None = default session) to that session's collector
  and providers. The legacy ``collector`` is unused in this mode.

The resolver returns a duck-typed context object exposing ``.collector``,
``.trajectory()``, ``.walls()`` and ``.rt_mode_setter`` (see
``router._SessionContext``); this module never imports it.

ThreadingHTTPServer with daemon threads: a stuck viewer can never block the
server process shutdown, and SSE viewers each get their own thread.
"""
from __future__ import annotations

import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Optional
from urllib.parse import parse_qs, urlsplit

SSE_INTERVAL_S = 1.0
INDEX_FILENAME = "index.html"


def _parse_session_param(query: str) -> Optional[int]:
    """``?session=N`` -> int, else None (absent / malformed / non-positive)."""
    try:
        raw = parse_qs(query).get("session", [None])[0]
    except Exception:
        return None
    if raw is None:
        return None
    try:
        n = int(raw)
    except (TypeError, ValueError):
        return None
    return n if n > 0 else None


def _make_handler(collector, index_bytes: bytes,
                  walls_provider=None, trajectory_provider=None,
                  rt_mode_setter=None,
                  sessions_provider=None, session_resolver=None):
    multi = session_resolver is not None

    def _ctx_for(session_num):
        """Resolve a request to a context (multi) or the legacy tuple (single)."""
        if multi:
            try:
                return session_resolver(session_num)
            except Exception:
                return None
        return None

    class DashboardHandler(BaseHTTPRequestHandler):
        server_version = "ns3sionna-dashboard/1.0"

        def log_message(self, fmt, *args):  # noqa: A002 (silence access logs)
            pass

        def _send(self, code: int, body: bytes, content_type: str) -> None:
            self.send_response(code)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _send_json(self, obj, code: int = 200) -> None:
            self._send(code, json.dumps(obj).encode(), "application/json")

        # -- endpoint helpers ------------------------------------------------

        def _snapshot_for(self, session_num):
            """Collector for a session, or None when unavailable."""
            if multi:
                ctx = _ctx_for(session_num)
                return getattr(ctx, "collector", None) if ctx is not None else None
            return collector

        def do_POST(self):  # noqa: N802 (stdlib naming)
            """Write endpoints. Only /api/rt_mode exists.

            Fail-soft: any error becomes a JSON error response; the handler
            never raises and the server keeps running.
            """
            path = self.path.split("?", 1)[0]
            if path != "/api/rt_mode":
                self._send_json({"ok": False, "error": "unknown endpoint"}, 404)
                return
            try:
                length = int(self.headers.get("Content-Length") or 0)
                body = json.loads(self.rfile.read(length) or b"{}")
                mode = int(body.get("mode"))
                session = body.get("session")
                session = int(session) if session is not None else None
            except (ValueError, TypeError) as exc:
                self._send_json({"ok": False,
                                 "error": f"expected JSON body with mode 1|2|3: {exc}"},
                                400)
                return
            # Resolve the per-session setter (multi) or the legacy one (single).
            setter = rt_mode_setter
            if multi:
                ctx = _ctx_for(session)
                setter = getattr(ctx, "rt_mode_setter", None) if ctx is not None else None
            if setter is None:
                self._send_json({"ok": False,
                                 "error": "rt_mode control not available"}, 503)
                return
            try:
                # Per-session setters take (mode, session=...); legacy take (mode).
                if multi:
                    preset = setter(mode, session=session)
                else:
                    preset = setter(mode)
            except ValueError as exc:          # invalid mode number
                self._send_json({"ok": False, "error": str(exc)}, 400)
                return
            except Exception as exc:           # env not ready etc.
                self._send_json({"ok": False,
                                 "error": f"rt_mode switch failed: {exc}"}, 503)
                return
            resp = {"ok": True, "mode": mode, "preset": preset}
            if session is not None:
                resp["session"] = session
            self._send_json(resp)

        def do_GET(self):  # noqa: N802 (stdlib naming)
            parts = urlsplit(self.path)
            path = parts.path
            query = parts.query
            if path == "/healthz":
                self._send(200, b"ok", "text/plain; charset=utf-8")
            elif path in ("/", "/index.html"):
                self._send(200, index_bytes, "text/html; charset=utf-8")
            elif path == "/api/sessions":
                if sessions_provider is None:
                    self._send_json({"sessions": [], "default": None})
                    return
                try:
                    self._send_json(sessions_provider())
                except Exception as exc:  # never take down the connection path
                    self._send_json({"sessions": [], "default": None,
                                     "error": str(exc)})
            elif path == "/api/snapshot":
                self._handle_snapshot(_parse_session_param(query))
            elif path == "/api/walls":
                self._handle_walls(_parse_session_param(query))
            elif path == "/api/trajectory":
                self._handle_trajectory(_parse_session_param(query))
            elif path == "/events":
                self._send_sse(_parse_session_param(query))
            else:
                self._send(404, b"not found", "text/plain; charset=utf-8")

        def _handle_snapshot(self, session_num):
            col = self._snapshot_for(session_num)
            if col is None:
                if multi:
                    self._send_json({"error": "no session yet (waiting for ns-3)"},
                                    404)
                else:
                    self._send_json({"error": "collector unavailable"}, 500)
                return
            try:
                payload = json.dumps(col.snapshot()).encode()
                self._send(200, payload, "application/json")
            except Exception as exc:  # never take down the connection path
                self._send(500, json.dumps({"error": str(exc)}).encode(),
                           "application/json")

        def _handle_walls(self, session_num):
            if multi:
                ctx = _ctx_for(session_num)
                if ctx is None:
                    self._send_json({"segments": [], "bbox": None, "meshes": 0,
                                     "note": "no session yet"})
                    return
                try:
                    self._send_json(ctx.walls())
                except Exception as exc:
                    self._send_json({"segments": [], "bbox": None, "meshes": 0,
                                     "note": f"walls failed: {exc}"})
                return
            if walls_provider is None:
                self._send_json({"segments": [], "bbox": None, "meshes": 0,
                                 "note": "walls provider not configured"})
                return
            try:
                self._send_json(walls_provider())
            except Exception as exc:
                self._send_json({"segments": [], "bbox": None, "meshes": 0,
                                 "note": f"walls failed: {exc}"})

        def _handle_trajectory(self, session_num):
            if multi:
                ctx = _ctx_for(session_num)
                if ctx is None:
                    self._send_json({"nodes": [], "sim_time_ns": None,
                                     "note": "no session yet"})
                    return
                try:
                    self._send_json(ctx.trajectory())
                except Exception as exc:
                    self._send_json({"nodes": [], "sim_time_ns": None,
                                     "note": f"trajectory failed: {exc}"})
                return
            if trajectory_provider is None:
                self._send_json({"nodes": [], "sim_time_ns": None,
                                 "note": "trajectory provider not configured"})
                return
            try:
                self._send_json(trajectory_provider())
            except Exception as exc:
                self._send_json({"nodes": [], "sim_time_ns": None,
                                 "note": f"trajectory failed: {exc}"})

        def _send_sse(self, session_num):
            col = self._snapshot_for(session_num)
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "close")
            self.end_headers()
            if col is None:
                # No session (yet): emit a heartbeat so the viewer stays connected
                # and picks up the session as soon as one opens.
                try:
                    while True:
                        self.wfile.write(b": waiting for session\n\n")
                        self.wfile.flush()
                        time.sleep(SSE_INTERVAL_S)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
                return
            try:
                while True:
                    payload = json.dumps(col.snapshot())
                    self.wfile.write(f"data: {payload}\n\n".encode())
                    self.wfile.flush()
                    time.sleep(SSE_INTERVAL_S)
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass  # viewer gone

    return DashboardHandler


class DashboardHttpServer:
    """Wraps ThreadingHTTPServer; start() never raises (fail-soft contract)."""

    def __init__(self, collector, host: str = "127.0.0.1", port: int = 8080,
                 index_path: Optional[Path] = None,
                 walls_provider=None, trajectory_provider=None,
                 rt_mode_setter=None,
                 sessions_provider=None, session_resolver=None):
        self.collector = collector
        self.host = host
        self.port = int(port)
        if index_path is None:
            index_path = Path(__file__).resolve().parent / INDEX_FILENAME
        self.index_bytes = Path(index_path).read_bytes()
        handler = _make_handler(collector, self.index_bytes,
                                walls_provider=walls_provider,
                                trajectory_provider=trajectory_provider,
                                rt_mode_setter=rt_mode_setter,
                                sessions_provider=sessions_provider,
                                session_resolver=session_resolver)
        self._httpd = ThreadingHTTPServer((host, self.port), handler)
        self._httpd.daemon_threads = True
        self._thread: Optional[threading.Thread] = None

    @property
    def bound_port(self) -> int:
        return self._httpd.server_address[1]

    def start(self) -> threading.Thread:
        self._thread = threading.Thread(target=self._httpd.serve_forever,
                                        name="dashboard-http", daemon=True)
        self._thread.start()
        return self._thread

    def shutdown(self) -> None:
        try:
            self._httpd.shutdown()
            self._httpd.server_close()
        except Exception:
            pass