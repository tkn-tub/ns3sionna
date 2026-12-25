"""CPU statistics for the dashboard (Linux /proc/stat, stdlib only).

Complements gpu.py: system-wide CPU utilisation from /proc/stat deltas
plus load average and core count. Never raises: any failure (non-Linux
host, unreadable /proc/stat) yields None and the dashboard shows "n/a"
instead of breaking the run.
"""
from __future__ import annotations

import os
import threading
import time
from typing import Optional, Tuple

CPU_POLL_INTERVAL_S = 2.0
PROC_STAT_PATH = "/proc/stat"  # module-level for monkeypatching in tests


def _read_proc_stat() -> Optional[Tuple[int, int]]:
    """(idle_jiffies, total_jiffies) from the aggregate /proc/stat "cpu" line.

    Fields: user nice system idle iowait irq softirq steal (guest/guest_nice
    are already accounted for in user and therefore excluded). idle = idle +
    iowait. None on non-Linux hosts or unreadable /proc/stat.
    """
    try:
        with open(PROC_STAT_PATH, "r", encoding="ascii") as fh:
            for line in fh:
                if line.startswith("cpu "):
                    parts = [int(x) for x in line.split()[1:9]]
                    if len(parts) < 8:
                        return None
                    idle = parts[3] + parts[4]
                    return idle, sum(parts)
                if not line.startswith("cpu"):
                    break  # per-CPU lines follow the aggregate line
        return None
    except Exception:
        return None


class CpuMeter:
    """System-wide CPU utilisation from consecutive /proc/stat samples.

    First sample() after construction returns None (one interval is needed
    for a meaningful delta); afterwards it returns the utilisation over the
    elapsed interval. Never raises.
    """

    def __init__(self) -> None:
        self._prev = _read_proc_stat()

    def sample(self) -> Optional[dict]:
        cur = _read_proc_stat()
        if cur is None:
            self._prev = None
            return None
        prev = self._prev
        self._prev = cur
        if prev is None:
            return None
        idle_delta = cur[0] - prev[0]
        total_delta = cur[1] - prev[1]
        if total_delta <= 0:
            return None
        out: dict = {
            "util_pct": round(100.0 * (1.0 - idle_delta / total_delta), 1),
            "cores": os.cpu_count(),
        }
        try:
            load1, load5, load15 = os.getloadavg()
            out["load_1m"] = round(load1, 2)
            out["load_5m"] = round(load5, 2)
            out["load_15m"] = round(load15, 2)
        except (OSError, ValueError):
            pass
        return out


def start_cpu_poller(collector, interval_s: float = CPU_POLL_INTERVAL_S,
                     meter: Optional[CpuMeter] = None) -> threading.Thread:
    """Daemon thread that refreshes collector.set_cpu() every interval_s.

    Each sample covers exactly one interval (the loop sleeps first), so the
    first pushed value appears after ~interval_s. `meter` is injectable for
    tests.
    """
    if meter is None:
        meter = CpuMeter()

    def loop() -> None:
        while True:
            time.sleep(interval_s)
            collector.set_cpu(meter.sample())

    t = threading.Thread(target=loop, name="dashboard-cpu-poller", daemon=True)
    t.start()
    return t