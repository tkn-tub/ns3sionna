"""Fail-soft contract tests for dashboard.attach (and gpu module)."""
import json
import socket
import urllib.error
import urllib.request

import pytest

from dashboard.attach import start_dashboard
from dashboard.gpu import read_gpu_stats


class FakeEnv:
    pass


def test_start_returns_handle_and_serves():
    handle = start_dashboard(lambda: FakeEnv(), zmq_port=5555,
                             http_port=0, host="127.0.0.1")
    try:
        assert handle is not None
        assert handle.port > 0
        with urllib.request.urlopen(f"http://127.0.0.1:{handle.port}/healthz",
                                    timeout=5) as resp:
            assert resp.read() == b"ok"
    finally:
        handle.stop()


def test_busy_port_returns_none_without_raising():
    sock = socket.socket()
    sock.bind(("127.0.0.1", 0))
    sock.listen(1)
    busy_port = sock.getsockname()[1]
    try:
        handle = start_dashboard(lambda: FakeEnv(), http_port=busy_port)
        assert handle is None  # fail-soft: None, no exception
    finally:
        sock.close()


def test_scenario_yaml_reaches_config():
    handle = start_dashboard(lambda: FakeEnv(), http_port=0,
                             scenario_yaml="config/scenario.yaml")
    try:
        import json
        with urllib.request.urlopen(
                f"http://127.0.0.1:{handle.port}/api/snapshot", timeout=5) as resp:
            payload = json.loads(resp.read())
        assert payload["config"]["scenario_yaml"] == "config/scenario.yaml"
    finally:
        handle.stop()


class TestGpuModule:
    def test_read_gpu_stats_never_raises(self):
        # With or without a GPU: dict or None, never an exception.
        result = read_gpu_stats()
        assert result is None or isinstance(result, dict)
        if isinstance(result, dict):
            for key in ("index", "name", "util_pct", "mem_used_mib",
                        "mem_total_mib", "temp_c"):
                assert key in result

    def test_read_gpu_stats_out_of_range_index(self):
        # must not raise even for an impossible index
        result = read_gpu_stats(index=99)
        assert result is None or isinstance(result, dict)


class TestRtModeWiring:
    """POST /api/rt_mode end-to-end through start_dashboard."""

    @staticmethod
    def _post(port, body):
        req = urllib.request.Request(f"http://127.0.0.1:{port}/api/rt_mode",
                                     data=body, method="POST",
                                     headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=5) as resp:
                return resp.status, json.loads(resp.read())
        except urllib.error.HTTPError as exc:
            return exc.code, json.loads(exc.read())

    def test_post_reaches_env_set_rt_mode(self):
        class RtEnv:
            def __init__(self):
                self.calls = []
                self.rt_mode = 2

            def set_rt_mode(self, mode):
                self.calls.append(mode)
                self.rt_mode = mode
                return {"name": "fast", "rt_max_depth": 3}

        env = RtEnv()
        handle = start_dashboard(lambda: env, http_port=0)
        try:
            status, payload = self._post(handle.port, json.dumps({"mode": 1}).encode())
            assert status == 200
            assert payload["ok"] is True and payload["mode"] == 1
            assert payload["preset"]["name"] == "fast"
            assert env.calls == [1] and env.rt_mode == 1
            # the live snapshot exposes the new mode for the UI highlight
            with urllib.request.urlopen(f"http://127.0.0.1:{handle.port}/api/snapshot",
                                        timeout=5) as resp:
                snap = json.loads(resp.read())
            assert snap["config"]["rt"]["rt_mode"] == 1
        finally:
            handle.stop()

    def test_env_not_available_is_503(self):
        handle = start_dashboard(lambda: None, http_port=0)
        try:
            status, payload = self._post(handle.port, json.dumps({"mode": 2}).encode())
            assert status == 503
            assert payload["ok"] is False and "not available" in payload["error"]
        finally:
            handle.stop()

    def test_env_without_setter_is_503(self):
        # old server copies without set_rt_mode: documented error, no crash
        handle = start_dashboard(lambda: FakeEnv(), http_port=0)
        try:
            status, payload = self._post(handle.port, json.dumps({"mode": 2}).encode())
            assert status == 503
            assert payload["ok"] is False and "rt_mode" in payload["error"]
        finally:
            handle.stop()


class TestCollectorWiring:
    def test_handle_exposes_collector(self):
        handle = start_dashboard(lambda: FakeEnv(), http_port=0)
        try:
            handle.collector.note_init({"scene_file": "x.xml"})
            handle.collector.note_error("oops")
            import json
            with urllib.request.urlopen(
                    f"http://127.0.0.1:{handle.port}/api/snapshot", timeout=5) as resp:
                payload = json.loads(resp.read())
            assert payload["server"]["state"] == "initialized"
            assert payload["server"]["last_error"] == "oops"
        finally:
            handle.stop()