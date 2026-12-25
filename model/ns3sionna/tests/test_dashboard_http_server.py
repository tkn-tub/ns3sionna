"""Endpoint tests for dashboard.http_server (stdlib http + SSE)."""
import json
import urllib.error
import urllib.request

import pytest

from dashboard.collector import MetricsCollector
from dashboard.http_server import DashboardHttpServer


@pytest.fixture()
def collector():
    col = MetricsCollector(zmq_port=5555)
    col.note_init({"scene_file": "apartment.xml", "mode": 2})
    col.note_csi_request(num_links=3, latency_s=0.02, num_samples=3)
    return col


@pytest.fixture()
def server(collector):
    srv = DashboardHttpServer(collector, host="127.0.0.1", port=0)
    srv.start()
    yield srv
    srv.shutdown()


def get(url, timeout=5):
    with urllib.request.urlopen(url, timeout=timeout) as resp:
        return resp.status, resp.read(), resp.headers


def post(url, payload: bytes, timeout=5):
    """POST with a JSON body; returns (status, body) incl. error responses."""
    req = urllib.request.Request(url, data=payload, method="POST",
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            return resp.status, resp.read()
    except urllib.error.HTTPError as exc:
        return exc.code, exc.read()


class TestEndpoints:
    def test_healthz(self, server):
        status, body, _ = get(f"http://127.0.0.1:{server.bound_port}/healthz")
        assert status == 200
        assert body == b"ok"

    def test_index_html(self, server):
        status, body, headers = get(f"http://127.0.0.1:{server.bound_port}/")
        assert status == 200
        assert headers["Content-Type"].startswith("text/html")
        assert b"ns3sionna" in body
        assert b"EventSource" in body
        # self-contained: no external resources (no CDN, no absolute URLs)
        assert b"http://" not in body
        assert b"cdn" not in body.lower()

    def test_index_via_alias(self, server):
        status, body, _ = get(f"http://127.0.0.1:{server.bound_port}/index.html")
        assert status == 200
        assert b"ns3sionna" in body

    def test_snapshot_json(self, server):
        status, body, headers = get(f"http://127.0.0.1:{server.bound_port}/api/snapshot")
        assert status == 200
        assert headers["Content-Type"] == "application/json"
        payload = json.loads(body)
        assert payload["server"]["zmq_port"] == 5555
        assert payload["server"]["state"] == "initialized"
        assert payload["runtime"]["csi_requests_total"] == 1
        assert payload["config"]["scene_file"] == "apartment.xml"

    def test_unknown_path_404(self, server):
        with pytest.raises(urllib.error.HTTPError) as excinfo:
            get(f"http://127.0.0.1:{server.bound_port}/nope")
        assert excinfo.value.code == 404

    def test_sse_first_chunk(self, server):
        req = urllib.request.Request(f"http://127.0.0.1:{server.bound_port}/events")
        with urllib.request.urlopen(req, timeout=5) as resp:
            assert resp.headers["Content-Type"] == "text/event-stream"
            first = resp.readline().decode()
        assert first.startswith("data: ")
        payload = json.loads(first[len("data: "):])
        assert "runtime" in payload and "server" in payload

    def test_query_string_ignored(self, server):
        status, body, _ = get(f"http://127.0.0.1:{server.bound_port}/healthz?x=1")
        assert status == 200
        assert body == b"ok"


class TestMapEndpoints:
    def test_trajectory_provider(self, collector):
        srv = DashboardHttpServer(
            collector, host="127.0.0.1", port=0,
            trajectory_provider=lambda: {"nodes": [{"id": 1, "kind": "sta",
                                                    "trail": [[0.0, 0.0]]}],
                                         "sim_time_ns": 5, "note": None})
        srv.start()
        try:
            status, body, _ = get(f"http://127.0.0.1:{srv.bound_port}/api/trajectory")
            assert status == 200
            payload = json.loads(body)
            assert payload["nodes"][0]["kind"] == "sta"
            assert payload["sim_time_ns"] == 5
        finally:
            srv.shutdown()

    def test_walls_provider(self, collector):
        srv = DashboardHttpServer(
            collector, host="127.0.0.1", port=0,
            walls_provider=lambda: {"segments": [[0.0, 0.0, 1.0, 1.0]],
                                    "bbox": [0.0, 0.0, 1.0, 1.0],
                                    "meshes": 1, "note": None})
        srv.start()
        try:
            status, body, _ = get(f"http://127.0.0.1:{srv.bound_port}/api/walls")
            assert status == 200
            payload = json.loads(body)
            assert payload["segments"] == [[0.0, 0.0, 1.0, 1.0]]
        finally:
            srv.shutdown()

    def test_providers_absent_is_soft(self, server):
        # the plain fixture server has no providers -> documented note, no 500
        status, body, _ = get(f"http://127.0.0.1:{server.bound_port}/api/trajectory")
        assert status == 200
        assert "not configured" in json.loads(body)["note"]
        status, body, _ = get(f"http://127.0.0.1:{server.bound_port}/api/walls")
        assert status == 200
        assert "not configured" in json.loads(body)["note"]

    def test_provider_exception_is_soft(self, collector):
        def bad():
            raise RuntimeError("boom")
        srv = DashboardHttpServer(collector, host="127.0.0.1", port=0,
                                  walls_provider=bad, trajectory_provider=bad)
        srv.start()
        try:
            for ep in ("/api/walls", "/api/trajectory"):
                status, body, _ = get(f"http://127.0.0.1:{srv.bound_port}{ep}")
                assert status == 200
                assert "failed" in json.loads(body)["note"]
        finally:
            srv.shutdown()


class TestRtModeEndpoint:
    """POST /api/rt_mode: the dashboard's only write endpoint."""

    def _server_with_setter(self, collector, setter):
        srv = DashboardHttpServer(collector, host="127.0.0.1", port=0,
                                  rt_mode_setter=setter)
        srv.start()
        return srv

    def test_valid_mode_calls_setter_and_returns_preset(self, collector):
        calls = []

        def setter(mode):
            calls.append(mode)
            return {"name": "ultra", "rt_max_depth": 7}

        srv = self._server_with_setter(collector, setter)
        try:
            status, body = post(f"http://127.0.0.1:{srv.bound_port}/api/rt_mode",
                                json.dumps({"mode": 3}).encode())
            assert status == 200
            payload = json.loads(body)
            assert payload == {"ok": True, "mode": 3,
                               "preset": {"name": "ultra", "rt_max_depth": 7}}
            assert calls == [3]
        finally:
            srv.shutdown()

    def test_invalid_mode_value_is_400(self, collector):
        def setter(mode):
            raise ValueError(f"rt_mode must be one of [1, 2, 3], got {mode}")

        srv = self._server_with_setter(collector, setter)
        try:
            status, body = post(f"http://127.0.0.1:{srv.bound_port}/api/rt_mode",
                                json.dumps({"mode": 9}).encode())
            assert status == 400
            payload = json.loads(body)
            assert payload["ok"] is False and "rt_mode" in payload["error"]
        finally:
            srv.shutdown()

    def test_setter_runtime_failure_is_503(self, collector):
        def setter(mode):
            raise RuntimeError("server env not available yet")

        srv = self._server_with_setter(collector, setter)
        try:
            status, body = post(f"http://127.0.0.1:{srv.bound_port}/api/rt_mode",
                                json.dumps({"mode": 1}).encode())
            assert status == 503
            assert json.loads(body)["ok"] is False
        finally:
            srv.shutdown()

    def test_malformed_body_is_400(self, collector):
        srv = self._server_with_setter(collector, lambda mode: {})
        try:
            for bad in (b"not json", b"{}", b'{"mode": "x"}', b""):
                status, body = post(f"http://127.0.0.1:{srv.bound_port}/api/rt_mode", bad)
                assert status == 400, bad
                assert json.loads(body)["ok"] is False
        finally:
            srv.shutdown()

    def test_no_setter_is_503(self, server):
        # the plain fixture server has no rt_mode_setter
        status, body = post(f"http://127.0.0.1:{server.bound_port}/api/rt_mode",
                            json.dumps({"mode": 2}).encode())
        assert status == 503
        assert "not available" in json.loads(body)["error"]

    def test_unknown_post_endpoint_is_404(self, collector):
        srv = self._server_with_setter(collector, lambda mode: {})
        try:
            status, _ = post(f"http://127.0.0.1:{srv.bound_port}/api/nope", b"{}")
            assert status == 404
        finally:
            srv.shutdown()


class TestLifecycle:
    def test_bound_port_ephemeral(self, server):
        assert server.bound_port > 0

    def test_shutdown_is_idempotent(self, collector):
        srv = DashboardHttpServer(collector, host="127.0.0.1", port=0)
        srv.start()
        port = srv.bound_port
        srv.shutdown()
        srv.shutdown()  # must not raise
        with pytest.raises(OSError):
            get(f"http://127.0.0.1:{port}/healthz", timeout=2)