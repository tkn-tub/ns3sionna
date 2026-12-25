"""Optional web dashboard for the ns3sionna simulation server / router.

Two activation paths:
  * multi-session: ``ns3sionna_router.py --dashboard`` (dashboard.router.
    RouterDashboard), one collector per ZMQ session;
  * single-session: a patched ``ns3sionna_server.py --dashboard``
    (dashboard.attach.start_dashboard).
Stdlib-only core (numpy is an optional enhancement); fail-soft: the server
and router never depend on this package to keep running.
"""
from .attach import DashboardHandle, start_dashboard
from .collector import MetricsCollector
from .walls import WallCache, extract_walls, parse_ply_files

__all__ = ["DashboardHandle", "start_dashboard", "MetricsCollector",
           "WallCache", "extract_walls", "parse_ply_files"]