"""Stage-5 ns-3 coupling runner: drive the tgax WiFi example against a
running Sionna RT server and parse its outputs into pandas DataFrames.

Contract (tests/stage5/test_ns3_smoke.py):

    simulate(config: dict, out_dir: Path, seed: int) -> pandas.DataFrame

`simulate` runs one ns-3 simulation (the C++ example
``tgax/ns3/tgax_wifi_sim.cc``, registered as the ns-3 example
``ns3sionna-tgax-wifi-sim``), waits for it to finish and returns the per-STA KPI
DataFrame parsed from ``<out_dir>/kpi.csv`` (one row per STA, indexed by
``sta_index``). The run manifest (config echo + git hash + versions + seed,
AGENTS.md rule 8) is written to ``<out_dir>/run_manifest.yaml``; the example
itself writes ``kpi.csv``, ``phy_rx.csv``, ``throughput_series.csv`` and
``meta.csv`` into ``out_dir``.

Server handling
---------------
The Sionna RT server (``contrib/sionna/model/ns3sionna/ns3sionna_server.py``,
started as ``python -u ns3sionna_server.py`` from that directory; readiness is
a TCP probe of port 5555, import takes ~2-3 min on ai1) is managed like this:

* ``config["server_url"]`` (default ``tcp://localhost:5555``) names the server.
* If a server is already listening there (e.g. the session-scoped pytest
  fixture in tests/stage5/conftest.py), it is used as-is and NOT stopped.
* Otherwise ``simulate`` starts one itself (log: ``<out_dir>/server.log``),
  waits up to ``config["server_start_timeout_s"]`` (default 300 s) and stops
  it again when the run finishes.

Config keys (all optional except ``scene``; defaults match the example CLI)
---------------------------------------------------------------------------
scene               str   ABSOLUTE path to the Mitsuba scene XML (the server
                          resolves ``os.path.join(model_folder, scene)`` and
                          os.path.join drops the prefix for absolute paths)
ap_positions        list[(x, y, z)]   AP positions; one entry per BSS
sta_positions       list[(x, y, z)]   STA positions
sta_bss             list[int]         BSS (AP) index per STA; default all 0
ap_antennas         int   1..8 (default 1)
sta_antennas        int   1..4 (default 1)
mimo_mode           "siso" | "beamforming" (default "siso")
channel             int   WiFi channel number (default 42)
channel_width_mhz   int   20/40/80 (default 80)
tx_power_dbm        float (default 30.0)
noise_figure_db     float (default 7.0)
run_s               float (default 6.0)
traffic_start_s     float (default 1.0)
data_rate_mbps      float (default 600.0)
rate_adaptation     "fixed" | "minstrel" (default "fixed")
mcs                 int   fixed HE MCS (default 3)
mode                int   Sionna server mode, 2 = P2MP (default 2)
sub_mode            int   (default 16)
caching             bool  ns-3 propagation cache (default True)
report_interval_ms  int   (default 100)
verbose             bool  (default False)
server_url          str   (default "tcp://localhost:5555")
server_start_timeout_s int (default 300)
run_timeout_s       int   ns-3 subprocess timeout [s] (default 1800)
binary              str   explicit path to the ns-3 example binary
server_dir          str   explicit server directory
server_python       str   python executable for the server (default sys.executable)
env                 dict  extra environment variables for both subprocesses
"""

from __future__ import annotations

import os
import socket
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import pandas as pd
import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_NS3_ROOT = REPO_ROOT.parents[3]

DEFAULT_SERVER_URL = "tcp://localhost:5555"
DEFAULT_SERVER_START_TIMEOUT_S = 300
DEFAULT_RUN_TIMEOUT_S = 1800


class SimulationError(RuntimeError):
    """Raised when the ns-3 run or the Sionna server fails."""


# ---------------------------------------------------------------------------
# paths / binary discovery
# ---------------------------------------------------------------------------
def ns3_root(config: dict | None = None) -> Path:
    """ns-3.40 tree containing the built example (override: config["ns3_root"]
    or $TGAX_NS3_ROOT)."""
    if config and config.get("ns3_root"):
        return Path(config["ns3_root"])
    env = os.environ.get("TGAX_NS3_ROOT")
    if env:
        return Path(env)
    return DEFAULT_NS3_ROOT


def find_example_binary(config: dict | None = None) -> Path:
    """Locate the built ns-3 TGax example, or use an explicit binary."""
    if config and config.get("binary"):
        p = Path(config["binary"])
        if not p.is_file():
            raise SimulationError(f"configured binary not found: {p}")
        return p
    build_dir = ns3_root(config) / "build" / "contrib" / "sionna" / "examples"
    candidates = sorted(p for p in build_dir.glob("ns3.*-ns3sionna-tgax-wifi-sim-*") if p.is_file())
    if not candidates:
        raise SimulationError(
            f"no TGax example binary under {build_dir}; build ns3sionna-tgax-wifi-sim"
        )
    if len(candidates) > 1:
        raise SimulationError(f"multiple example binaries found: {candidates}")
    return candidates[0]


def server_directory(config: dict | None = None) -> Path:
    """Directory holding ns3sionna_server.py (the server must be started
    with this as cwd, as in scripts/run_upstream_example.sh)."""
    if config and config.get("server_dir"):
        return Path(config["server_dir"])
    return ns3_root(config) / "contrib" / "sionna" / "model" / "ns3sionna"


# ---------------------------------------------------------------------------
# server lifecycle
# ---------------------------------------------------------------------------
@dataclass
class ServerHandle:
    """A started ns3sionna server (or a pointer to an already-running one)."""

    url: str
    owned: bool  # True -> this handle started it and must stop it
    process: subprocess.Popen | None = None
    log_path: Path | None = None

    def stop(self) -> None:
        if not self.owned or self.process is None:
            return
        self.process.terminate()
        try:
            self.process.wait(timeout=30)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait(timeout=10)


def parse_server_url(url: str) -> tuple[str, int]:
    """'tcp://host:port' -> (host, port)."""
    if not url.startswith("tcp://"):
        raise SimulationError(f"only tcp:// server URLs are supported: {url}")
    host_port = url[len("tcp://"):]
    host, _, port = host_port.partition(":")
    if not host or not port:
        raise SimulationError(f"malformed server URL: {url}")
    return host, int(port)


def server_ready(url: str, timeout: float = 1.0) -> bool:
    """True if something accepts TCP connections on the server URL now."""
    host, port = parse_server_url(url)
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except OSError:
        return False


def wait_for_server(url: str, process: subprocess.Popen | None,
                    timeout_s: int, log_path: Path | None = None) -> None:
    """Block until the server accepts connections; raise SimulationError if it
    dies or the budget expires (Stage-0 pattern: the TCP port is the
    authoritative readiness signal; log-grep is unreliable due to buffering)."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if server_ready(url):
            return
        if process is not None and process.poll() is not None:
            tail = ""
            if log_path is not None and log_path.is_file():
                lines = log_path.read_text(errors="replace").splitlines()
                tail = "\n".join(lines[-30:])
            raise SimulationError(
                f"sionna server died during startup (exit {process.returncode})."
                f" Tail of {log_path}:\n{tail}"
            )
        time.sleep(1.0)
    tail = ""
    if log_path is not None and log_path.is_file():
        lines = log_path.read_text(errors="replace").splitlines()
        tail = "\n".join(lines[-30:])
    raise SimulationError(
        f"sionna server not listening on {url} after {timeout_s}s."
        f" Tail of {log_path}:\n{tail}"
    )


def start_server(config: dict | None, out_dir: Path) -> ServerHandle:
    """Start ns3sionna_server.py (fresh log in out_dir) and wait for it."""
    out_dir.mkdir(parents=True, exist_ok=True)
    server_dir = server_directory(config)
    script = server_dir / "ns3sionna_server.py"
    if not script.is_file():
        raise SimulationError(f"server script not found: {script}")
    url = (config or {}).get("server_url", DEFAULT_SERVER_URL)
    if server_ready(url):
        raise SimulationError(
            f"a server is already listening on {url}; refuse to start a second "
            "one (set server_url to a free port or reuse the running server)"
        )
    python = (config or {}).get("server_python", sys.executable)
    log_path = out_dir / "server.log"
    env = os.environ.copy()
    if config and config.get("env"):
        env.update({str(k): str(v) for k, v in config["env"].items()})
    with open(log_path, "wb") as log:
        process = subprocess.Popen(  # noqa: S603 - fixed script, no shell
            [python, "-u", "ns3sionna_server.py"],
            cwd=str(server_dir),
            stdout=log,
            stderr=subprocess.STDOUT,
            env=env,
        )
    timeout_s = int((config or {}).get("server_start_timeout_s",
                                       DEFAULT_SERVER_START_TIMEOUT_S))
    wait_for_server(url, process, timeout_s, log_path)
    return ServerHandle(url=url, owned=True, process=process, log_path=log_path)


# ---------------------------------------------------------------------------
# command construction
# ---------------------------------------------------------------------------
def _fmt_positions(positions) -> str:
    """[(x, y, z), ...] -> 'x,y;z;y,z;...' (the example's CLI format)."""
    return ";".join(f"{float(x)},{float(y)},{float(z)}" for x, y, z in positions)


def build_command(config: dict, out_dir: Path, seed: int, server_url: str,
                  binary: Path) -> list[str]:
    """Assemble the example's CLI arguments from the config dict."""
    if not config.get("scene"):
        raise SimulationError("config['scene'] is required (absolute path)")
    scene = Path(config["scene"])
    if not scene.is_absolute():
        raise SimulationError(f"config['scene'] must be an absolute path: {scene}")
    if not config.get("ap_positions") or not config.get("sta_positions"):
        raise SimulationError("config['ap_positions'] and config['sta_positions'] "
                              "are required")

    cmd = [
        str(binary),
        f"--scene={scene}",
        f"--serverUrl={server_url}",
        f"--apPositions={_fmt_positions(config['ap_positions'])}",
        f"--staPositions={_fmt_positions(config['sta_positions'])}",
        f"--outputDir={out_dir}",
        f"--seed={seed}",
    ]
    if config.get("sta_bss") is not None:
        cmd.append("--staBss=" + ";".join(str(int(b)) for b in config["sta_bss"]))
    simple_keys = (
        ("ap_antennas", "apAntennas"),
        ("sta_antennas", "staAntennas"),
        ("mimo_mode", "mimoMode"),
        ("channel", "channel"),
        ("channel_width_mhz", "channelWidth"),
        ("tx_power_dbm", "txPowerDbm"),
        ("noise_figure_db", "noiseFigureDb"),
        ("run_s", "run"),
        ("traffic_start_s", "trafficStart"),
        ("data_rate_mbps", "dataRateMbps"),
        ("rate_adaptation", "rateAdaptation"),
        ("mcs", "mcs"),
        ("mode", "mode"),
        ("sub_mode", "subMode"),
        ("report_interval_ms", "reportIntervalMs"),
    )
    for cfg_key, cli_key in simple_keys:
        if config.get(cfg_key) is not None:
            cmd.append(f"--{cli_key}={config[cfg_key]}")
    if config.get("caching") is not None:
        cmd.append(f"--caching={'true' if config['caching'] else 'false'}")
    if config.get("per_bss_ssid"):
        cmd.append("--perBssSsid=true")
    if config.get("dual_polarization"):
        cmd.append("--dualPolarization=true")
    if config.get("rts_cts"):
        cmd.append("--rtsCts=true")
    if config.get("verbose"):
        cmd.append("--verbose")
    return cmd


# ---------------------------------------------------------------------------
# run manifest (AGENTS.md rule 8)
# ---------------------------------------------------------------------------
def _git_hash() -> str | None:
    try:
        out = subprocess.run(  # noqa: S603,S607 - fixed args, no shell
            ["git", "-C", str(REPO_ROOT), "rev-parse", "HEAD"],
            capture_output=True, text=True, timeout=10,
        )
        return out.stdout.strip() if out.returncode == 0 else None
    except (OSError, subprocess.SubprocessError):
        return None


def _package_versions() -> dict:
    from importlib.metadata import version, PackageNotFoundError

    versions = {}
    for pkg in ("sionna", "sionna-rt", "mitsuba", "drjit", "torch", "numpy",
                "pandas", "trimesh"):
        try:
            versions[pkg] = version(pkg)
        except PackageNotFoundError:
            versions[pkg] = None
    return versions


def write_run_manifest(out_dir: Path, config: dict, seed: int, cmd: list[str],
                       server_url: str) -> None:
    """Rule 8: every run writes config copy + git hash + versions + seed into
    its output folder."""
    manifest = {
        "seed": int(seed),
        "server_url": server_url,
        "command": cmd,
        "git_hash": _git_hash(),
        "package_versions": _package_versions(),
        "python": sys.version,
        "timestamp_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "config": {k: (str(v) if isinstance(v, Path) else v)
                   for k, v in config.items()},
    }
    (out_dir / "run_manifest.yaml").write_text(
        yaml.safe_dump(manifest, sort_keys=False))


# ---------------------------------------------------------------------------
# parsing
# ---------------------------------------------------------------------------
def load_kpis(out_dir: Path) -> pd.DataFrame:
    """Per-STA KPI DataFrame from <out_dir>/kpi.csv, indexed by sta_index."""
    path = Path(out_dir) / "kpi.csv"
    if not path.is_file():
        raise SimulationError(f"missing KPI output: {path}")
    df = pd.read_csv(path)
    if df.empty:
        raise SimulationError(f"{path} contains no rows")
    return df.set_index("sta_index", drop=False)


def load_meta(out_dir: Path) -> dict:
    """meta.csv (key,value) as a dict; values are tried as float/int first."""
    path = Path(out_dir) / "meta.csv"
    if not path.is_file():
        raise SimulationError(f"missing meta output: {path}")
    meta = {}
    for line in path.read_text().splitlines()[1:]:
        if not line:
            continue
        key, _, value = line.partition(",")
        for cast in (int, float):
            try:
                value = cast(value)
                break
            except ValueError:
                continue
        meta[key] = value
    return meta


# ---------------------------------------------------------------------------
# top-level entry point
# ---------------------------------------------------------------------------
def simulate(config: dict, out_dir: Path, seed: int) -> pd.DataFrame:
    """Run one ns-3 WiFi simulation on the ray-traced channel and return the
    per-STA KPI DataFrame (see module docstring for the config schema)."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    config = dict(config)  # do not mutate the caller's dict

    binary = find_example_binary(config)
    server_url = config.get("server_url", DEFAULT_SERVER_URL)

    # Server: reuse a running one (session fixture), else start+stop our own.
    if server_ready(server_url):
        handle = ServerHandle(url=server_url, owned=False)
    else:
        handle = start_server(config, out_dir)

    try:
        cmd = build_command(config, out_dir, seed, handle.url, binary)
        write_run_manifest(out_dir, config, seed, cmd, handle.url)

        env = os.environ.copy()
        if config.get("env"):
            env.update({str(k): str(v) for k, v in config["env"].items()})

        run_log = out_dir / "ns3_run.log"
        timeout_s = int(config.get("run_timeout_s", DEFAULT_RUN_TIMEOUT_S))
        with open(run_log, "wb") as log:
            proc = subprocess.run(  # noqa: S603 - fixed binary, no shell
                cmd,
                cwd=str(out_dir),
                stdout=log,
                stderr=subprocess.STDOUT,
                env=env,
                timeout=timeout_s,
            )
        if proc.returncode != 0:
            lines = run_log.read_text(errors="replace").splitlines()
            raise SimulationError(
                f"ns-3 run failed (exit {proc.returncode}). "
                f"Tail of {run_log}:\n" + "\n".join(lines[-40:])
            )
        return load_kpis(out_dir)
    finally:
        handle.stop()