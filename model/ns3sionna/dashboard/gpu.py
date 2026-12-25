"""GPU statistics for the dashboard via GPUtil (already a server dependency).

Never raises: any failure (no GPUtil, no GPU, driver hiccup) yields None and
the dashboard shows "n/a" instead of breaking the run.
"""
from __future__ import annotations

import threading
import time
from typing import Optional

GPU_INDEX_DEFAULT = 0
GPU_POLL_INTERVAL_S = 2.0


def read_gpu_stats(index: int = GPU_INDEX_DEFAULT) -> Optional[dict]:
    """One-shot GPU stats dict, or None. Never raises."""
    try:
        import GPUtil  # type: ignore

        gpus = GPUtil.getGPUs()
        if not gpus:
            return None
        g = gpus[index] if 0 <= index < len(gpus) else gpus[0]
        return {
            "index": int(g.id),
            "name": str(g.name),
            "util_pct": round(float(g.load) * 100.0, 1),
            "mem_used_mib": round(float(g.memoryUsed), 1),
            "mem_total_mib": round(float(g.memoryTotal), 1),
            "temp_c": round(float(g.temperature), 1),
        }
    except Exception:
        return None


def start_gpu_poller(collector, index: int = GPU_INDEX_DEFAULT,
                     interval_s: float = GPU_POLL_INTERVAL_S) -> threading.Thread:
    """Daemon thread that refreshes collector.set_gpu() every interval_s."""

    def loop() -> None:
        while True:
            collector.set_gpu(read_gpu_stats(index))
            time.sleep(interval_s)

    t = threading.Thread(target=loop, name="dashboard-gpu-poller", daemon=True)
    t.start()
    return t