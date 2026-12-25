"""Entry point used by ns3sionna_server.py when --dashboard is given.

Contract: start_dashboard NEVER raises. Any
failure (port busy, missing index.html, GPUtil problems) is logged and
reported as None so the ZMQ server keeps running without a dashboard.
"""
from __future__ import annotations

import os
import sys
import threading
from typing import Callable, Optional

from .collector import MetricsCollector
from .cpu import start_cpu_poller
from .gpu import start_gpu_poller
from .http_server import DashboardHttpServer
from .walls import WallCache


class DashboardHandle:
    """Returned to the server; keeps the pieces alive and allows shutdown."""

    def __init__(self, collector: MetricsCollector, server: DashboardHttpServer,
                 gpu_thread: threading.Thread, port: int,
                 cpu_thread: Optional[threading.Thread] = None):
        self.collector = collector
        self.server = server
        self.gpu_thread = gpu_thread
        self.cpu_thread = cpu_thread
        self.port = port

    def stop(self) -> None:
        self.server.shutdown()


def _make_walls_provider(env_provider: Callable[[], object],
                         collector: MetricsCollector,
                         cache: WallCache) -> Callable[[], dict]:
    """Builds the /api/walls payload from the running server's scene.

    Scene XML path = env.model_folder + sim_init scene_file (both live on the
    server object / collector config). Static geometry, cached per file.
    """
    def get() -> dict:
        try:
            env = env_provider()
        except Exception:
            env = None
        if env is None:
            return {"segments": [], "bbox": None, "meshes": 0,
                    "note": "server env not available yet"}
        folder = getattr(env, "model_folder", None)
        fname = collector.config_snapshot().get("scene_file")
        if not folder or not fname:
            return {"segments": [], "bbox": None, "meshes": 0,
                    "note": "scene not initialized yet (waiting for sim_init)"}
        return cache.get(os.path.join(folder, fname))
    return get


def _make_rt_mode_setter(env_provider: Callable[[], object]) -> Callable[[int], dict]:
    """Builds the POST /api/rt_mode handler.

    Resolves the live server env on every call (the holder is filled once
    sim_init arrives) and delegates to env.set_rt_mode(). Raises ValueError
    for invalid modes (-> HTTP 400) and RuntimeError when the env is not
    available yet (-> HTTP 503); the HTTP handler turns both into JSON.
    """
    def set_mode(mode: int) -> dict:
        env = env_provider()
        if env is None:
            raise RuntimeError("server env not available yet (waiting for sim_init)")
        setter = getattr(env, "set_rt_mode", None)
        if setter is None:
            raise RuntimeError("server env does not support rt_mode switching")
        return setter(mode)
    return set_mode


def start_dashboard(env_provider: Callable[[], object],
                    zmq_port: int = 5555,
                    http_port: int = 8080,
                    host: str = "127.0.0.1",
                    scenario_yaml: Optional[str] = None) -> Optional[DashboardHandle]:
    """Start collector + GPU/CPU pollers + HTTP/SSE server. None on failure."""
    try:
        collector = MetricsCollector(env_provider=env_provider,
                                     zmq_port=zmq_port,
                                     scenario_yaml=scenario_yaml)
        walls_provider = _make_walls_provider(env_provider, collector, WallCache())
        server = DashboardHttpServer(collector, host=host, port=http_port,
                                     walls_provider=walls_provider,
                                     trajectory_provider=collector.trajectory,
                                     rt_mode_setter=_make_rt_mode_setter(env_provider))
        actual_port = server.bound_port
        server.start()
        gpu_thread = start_gpu_poller(collector)
        cpu_thread = start_cpu_poller(collector)
        handle = DashboardHandle(collector, server, gpu_thread, actual_port,
                                 cpu_thread=cpu_thread)
        print(f"[dashboard] listening on http://{host}:{actual_port} "
              f"(UI: /, JSON: /api/snapshot, SSE: /events)", flush=True)
        return handle
    except Exception as exc:
        print(f"[dashboard] DISABLED (non-fatal): {exc}", file=sys.stderr, flush=True)
        return None