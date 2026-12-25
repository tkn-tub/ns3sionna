"""Unit tests for dashboard.cpu (stdlib-only, no Sionna needed)."""
import time

import pytest

from dashboard import cpu as cpu_mod
from dashboard.collector import MetricsCollector


class FakeCollector:
    """Records set_cpu() calls (duck-type of MetricsCollector)."""

    def __init__(self):
        self.values = []

    def set_cpu(self, value):
        self.values.append(value)


class TestProcStatParsing:
    def test_parses_aggregate_line(self, tmp_path, monkeypatch):
        fake = tmp_path / "stat"
        fake.write_text(
            "cpu  100 5 50 800 40 3 2 1 0 0\n"
            "cpu0 50 2 25 400 20 1 1 0 0 0\n"
            "intr 12345\n")
        monkeypatch.setattr(cpu_mod, "PROC_STAT_PATH", str(fake))
        # idle = idle(800) + iowait(40) = 840; total = sum of first 8 fields
        assert cpu_mod._read_proc_stat() == (840, 1001)

    def test_missing_file_is_none(self, tmp_path, monkeypatch):
        monkeypatch.setattr(cpu_mod, "PROC_STAT_PATH",
                            str(tmp_path / "does-not-exist"))
        assert cpu_mod._read_proc_stat() is None

    def test_no_aggregate_line_is_none(self, tmp_path, monkeypatch):
        fake = tmp_path / "stat"
        fake.write_text("intr 12345\n")
        monkeypatch.setattr(cpu_mod, "PROC_STAT_PATH", str(fake))
        assert cpu_mod._read_proc_stat() is None


class TestCpuMeter:
    def test_delta_over_interval(self, monkeypatch):
        # constructor consumes (100, 1000); first sample sees (180, 1200):
        # idle +80 of total +200 -> 60 % busy
        seq = iter([(100, 1000), (180, 1200)])
        monkeypatch.setattr(cpu_mod, "_read_proc_stat", lambda: next(seq, None))
        meter = cpu_mod.CpuMeter()
        out = meter.sample()
        assert out is not None
        assert out["util_pct"] == pytest.approx(60.0)
        assert out["cores"] is not None and out["cores"] > 0

    def test_first_sample_none_when_prev_missing(self, monkeypatch):
        # e.g. /proc/stat became unreadable between construction and sample
        seq = iter([None, (100, 1000), (180, 1200)])
        monkeypatch.setattr(cpu_mod, "_read_proc_stat", lambda: next(seq, None))
        meter = cpu_mod.CpuMeter()
        assert meter.sample() is None   # prev missing -> store current, None
        out = meter.sample()            # now the delta is available
        assert out["util_pct"] == pytest.approx(60.0)

    def test_zero_delta_is_none(self, monkeypatch):
        monkeypatch.setattr(cpu_mod, "_read_proc_stat", lambda: (500, 1000))
        meter = cpu_mod.CpuMeter()
        assert meter.sample() is None  # total_delta == 0 -> no reading

    def test_proc_unavailable_is_none(self, monkeypatch):
        # e.g. macOS dev host: no /proc/stat -> graceful None, never raises
        monkeypatch.setattr(cpu_mod, "_read_proc_stat", lambda: None)
        meter = cpu_mod.CpuMeter()
        assert meter.sample() is None

    def test_loadavg_optional(self, monkeypatch):
        # idle +1 of total +10 -> 90 % busy
        seq = iter([(0, 100), (1, 110)])
        monkeypatch.setattr(cpu_mod, "_read_proc_stat", lambda: next(seq, None))

        def boom():
            raise OSError("no loadavg")

        monkeypatch.setattr(cpu_mod.os, "getloadavg", boom)
        meter = cpu_mod.CpuMeter()
        out = meter.sample()  # delta (0,100) -> (1,110) = 90 % busy
        assert out is not None
        assert "load_1m" not in out
        assert out["util_pct"] == pytest.approx(90.0)


class TestPoller:
    def test_poller_pushes_meter_samples(self):
        col = FakeCollector()

        class FakeMeter:
            def __init__(self):
                self.n = 0

            def sample(self):
                self.n += 1
                return {"util_pct": float(self.n), "cores": 1}

        cpu_mod.start_cpu_poller(col, interval_s=0.05, meter=FakeMeter())
        deadline = time.time() + 3.0
        while time.time() < deadline and len(col.values) < 2:
            time.sleep(0.05)
        assert len(col.values) >= 2
        assert col.values[-1]["util_pct"] >= 2.0

    def test_snapshot_carries_polled_cpu(self):
        col = MetricsCollector(zmq_port=5555)

        class StaticMeter:
            def sample(self):
                return {"util_pct": 33.3, "cores": 8}

        cpu_mod.start_cpu_poller(col, interval_s=0.05, meter=StaticMeter())
        deadline = time.time() + 3.0
        while time.time() < deadline:
            if col.snapshot()["runtime"]["cpu"] is not None:
                break
            time.sleep(0.05)
        snap_cpu = col.snapshot()["runtime"]["cpu"]
        assert snap_cpu is not None
        assert snap_cpu["util_pct"] == pytest.approx(33.3)
        assert snap_cpu["cores"] == 8