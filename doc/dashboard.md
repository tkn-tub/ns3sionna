# Web dashboard

The dashboard is an optional, self-contained live UI for ns3sionna runs.
It visualises what the running simulation actually reports — request
counters and latency, computed links, look-ahead depth, GPU/CPU load, a
top-view scene map with node trails, wideband path loss — and allows
switching the numerical RT preset while a run is in flight.

![Live dashboard during a Munich mobility run](img/dashboard.png)

The UI, its HTTP/JSON/SSE API and the collector are part of
`model/ns3sionna/dashboard/` and depend only on the Python standard
library at their core (numpy is an optional enhancement; GPUtil and
trimesh degrade to a documented note when unavailable). The server and
router never depend on the package to keep running: every dashboard
entry point is fail-soft and reports failures as `None`/notes.

## Activation

Two activation paths, both orthogonal to the RT execution mode (the
dashboard does **not** force in-process mode):

* **Multi-session router** — `ns3sionna_router.py --dashboard
  [--dashboard-port 8080]` (`dashboard.router.RouterDashboard`), one
  collector per ZMQ session, session tabs in the UI:

  ```bash
  python -u ns3sionna_router.py --bind tcp://127.0.0.1:5555 --rt-fast \
      --mobility-checkpoint --dashboard --dashboard-port 8080
  ```

* **Single-session server** — `ns3sionna_server.py --dashboard`
  (`dashboard.attach.start_dashboard`), which never raises: a busy port
  or a missing UI file is logged and the ZMQ server keeps running
  without a dashboard.

Open `http://localhost:8080` (for remote hosts, forward the port, e.g.
`ssh -L 8080:127.0.0.1:8080 host`). The HTML is read once at server
construction, so UI changes require a router/server restart; the JSON
API and the simulation itself are unaffected.

## Design rule: no invented numbers

Every value the UI shows is generically extractable from one of three
sources:

1. the ZMQ wire (request/reply protobufs, per CFR reply),
2. router CLI arguments,
3. the worker startup handshake (backend, static RT/mobility config,
   initial `rt_mode`).

Anything else renders as `—`. There are no fabricated defaults and no
per-deployment hardcoding; the collector keeps reporting the underlying
fields in the snapshot API even when a panel no longer displays them.

## Cards and series

| Area | Content and semantics |
| --- | --- |
| CSI computations | Requests per minute and total (wire-derived counters). |
| Links computed | Cumulative links; last request *N* links; average links per request over a 60 s window. A link is one `rx_node` entry summed over all `ChannelState`s of a reply (P2MP: one state per look-ahead step). |
| Request latency | Router-measured reply latency: average of the last 10, p95, max, plus a sparkline. |
| GPU / CPU | GPUtil (`dashboard/gpu.py`) and `/proc/stat` deltas (`dashboard/cpu.py`); `n/a` when unavailable. |
| RT mode | Active preset and runtime buttons (see below). |
| Look-ahead | Current and peak states = look-ahead depth × receiver count. Depth is the number of `ChannelState` entries of a reply; only replies with more than one state (genuine mode-3 LAH predictions) feed the tracker — single-state replies are the mode-2 fallback and would otherwise flicker the readout. The byte figure is a 48 B/state accounting estimate, not a wire measurement. |
| Simulation time | Simulated time, speed factor versus wall clock, wall time. |
| Nodes | Node count and mobility models from `sim_init`. |
| Node map | Top-view silhouette of the scene meshes (edge projection of the Mitsuba XML via trimesh; trails from wire positions). No invented wall rectangles. |
| Wideband path loss | `wb_loss = −10·log10(mean|h|²)` over subcarriers, reconstructed router-side from the raw CFR (TX-power independent). The snapshot additionally carries the MI-based effective-SNR series per link (`dashboard/snr_metric.py`), computed server-side from the same matrices when numpy is available. |
| Configuration panel | `sim_init` and handshake fields (scenario, frequency, bandwidth, CSI dimensions, RT backend, RT mode, …); unreported fields show `—`. |

## Session tabs and retention

The router keeps one tab per ZMQ session. Active sessions plus the most
recently closed ones are retained for post-run review (`recent_max=5`,
`RouterDashboard` default). All dashboard state is in memory: a router
restart clears the tabs (post-process a run's artifacts before
restarting).

## Runtime RT-mode control

The RT-mode buttons (`1 fast`, `2 normal`, `3 ultra`) send
`POST /api/rt_mode` with `{"mode": N}` and take effect with the next CSI
request:

| Preset | Parameters |
| --- | --- |
| 1 fast | depth 3 · 1 M paths/source · no diffuse reflection, no diffraction |
| 2 normal | depth 5 · 1 M paths/source · all interactions (fork default) |
| 3 ultra | depth 7 · 3 M paths/source · all interactions (assumption bundle) |

The ultra budget is 3 M paths/source rather than 10 M: 10 M combined with
depth 7 OOMed on the shared H100 (human decision of 2026-12-22, recorded
in `RT_PRESETS`).

Control works for both execution modes. In-process it calls
`SionnaEnv.set_rt_mode`; with an isolated worker it uses the prefix-based
control channel (`\x02` + JSON `{"mode": N}`, JSON ack — the CSI message
proto is unchanged). The switch is journaled like any other control
operation (`ReplayWorker.control`), so `rt_mode` survives a worker crash:
journal replay → checkpoint restore → retry restores the selected mode
(see [RT worker recovery](rt-worker-recovery.md)). The startup `--rt-mode`
flag remains in-process-only; runtime switching is independent of it.

## HTTP API

| Endpoint | Purpose |
| --- | --- |
| `GET /` | Self-contained UI (`index.html`, cached at construction). |
| `GET /healthz` | Liveness probe. |
| `GET /api/sessions` | Session list for tabs (`{"sessions": [...], "default": N|null}`). |
| `GET /api/snapshot?session=N` | Metrics snapshot: runtime counters, windows, look-ahead, links, snr series, config. |
| `GET /api/walls?session=N` | Wall segments for the map. |
| `GET /api/trajectory?session=N` | Node trail points. |
| `GET /events?session=N` | Server-sent events (the UI falls back to snapshot polling if the stream drops). |
| `POST /api/rt_mode` | Runtime RT-mode switch, `{"mode": N}`. |

## Modules

| Module | Role |
| --- | --- |
| `dashboard/router.py` | Router bridge: session lifecycle hooks, wire-derived metrics (links, look-ahead depth, Tc), rt_mode control, session registry. |
| `dashboard/collector.py` | Thread-safe per-session metrics state; push events in, snapshot copies out. |
| `dashboard/http_server.py` | Stdlib `ThreadingHTTPServer` with the endpoints above. |
| `dashboard/index.html` | Self-contained UI (no external assets). |
| `dashboard/attach.py` | Fail-soft entry point for `ns3sionna_server.py --dashboard`. |
| `dashboard/cpu.py`, `dashboard/gpu.py` | System statistics, fail-soft. |
| `dashboard/walls.py` | Scene wall silhouette from the Mitsuba XML (trimesh optional). |
| `dashboard/snr_metric.py` | MI-based effective SNR mirroring the ns-3 SU-MIMO model (numpy optional). |

## Demo: Munich mobility run

The bundled Munich example (`examples/example-munich-mobility-sionna.cc`,
SISO with one moving STA and one fixed AP, mode-3 P2MP with look-ahead)
makes a good dashboard demo. Steps from a fresh checkout:

1. **Build** ns-3.40 with `contrib/sionna` and examples enabled (README,
   "Build the ns-3 module"):

   ```bash
   ./ns3 configure --enable-examples --enable-tests \
       --enable-modules=sionna,wifi,internet,applications,buildings
   ./ns3 build
   ```

2. **Python environment** with Sionna 2.2.0 (README, "Set up the Python
   server"; `requirements_cpuonly.txt` on CPU-only hosts).

3. **Start the ROUTER with the dashboard** (from
   `contrib/sionna/model/ns3sionna`):

   ```bash
   python -u ns3sionna_router.py --bind tcp://127.0.0.1:5555 \
       --rt-fast --mobility-checkpoint --dashboard --dashboard-port 8080
   ```

   `--rt-fast` selects preset 1 at startup; presets can be switched at
   runtime from the dashboard. Wait for `Sionna ROUTER ready` and the
   `[router-dashboard] listening` line. On a remote host, forward the
   port first (`ssh -L 8080:127.0.0.1:8080 <host>`) and open
   <http://localhost:8080>.

4. **Start the demo** from the ns-3.40 root in a second terminal:

   ```bash
   build/contrib/sionna/examples/ns3.40-ns3sionna-example-munich-mobility-sionna-default \
       --simDurationSec=120
   ```

   (equivalent to `./ns3 run example-munich-mobility-sionna
   --simDurationSec=120`). The example connects to `tcp://localhost:5555`
   and writes `example-munich-mobility-sionna-*.csv` into the working
   directory.

5. **Watch**: within a few seconds a `Session 1` tab appears (scene
   `munich/munich.xml`, mode 3) with the LIVE badge. The cards fill in
   from the first CSI requests; the node map shows STA 0
   (RandomWalkMobility) and AP 1 (ConstantMobility) with trails; the
   look-ahead card shows 256 states for genuine mode-3 LAH replies. The
   RT-mode buttons switch presets at runtime ("takes effect with the next
   CSI request").

6. **End and review**: when the sim duration elapses the session closes;
   its tab stays available for review (last five closed sessions are
   retained). Export what you need from the API before restarting the
   router — all dashboard state is in memory.

Demo facts: uplink requests mostly fall back to mode 2 (mobile TX), about
1% are mode-3 downlink LAH requests with 256-state look-ahead; seed = ns-3
`RngSeedManager` 1. Known scale limit: on CUDA backends the ultra preset's
3,000,000 samples/source × max depth 7 leaves room for at most 204
look-ahead states (drjit 2^32 flat-array index limit; a 256-state request
under ultra was rejected only after a full worker timeout/restart/replay
cycle, observed 2026-12-25). The server therefore clamps the effective
look-ahead depth to the largest value that fits, warns once per session,
and keeps simulating; `sub_mode` itself is unchanged, so switching back to
the normal/fast preset restores the full 256 states automatically.

## Tests

Dashboard and worker tests live flat in `model/ns3sionna/tests/`
(`test_dashboard_*.py`, `test_router_dashboard_hooks.py`,
`test_rt_worker.py`). Run them from `model/ns3sionna`:

```bash
python -m pytest tests/test_dashboard_*.py tests/test_router_dashboard_hooks.py tests/test_rt_worker.py -q
```

The CPU regression workflow installs a pinned pytest and runs these
modules as a dedicated step, so dashboard changes are covered on every
push and pull request.