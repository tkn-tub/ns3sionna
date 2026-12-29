# Passive Objekte in ns3sionna — Framework-Referenz

Diese Referenz beschreibt die Migration aus dem Quellbranch
`feature/device-free-localization`.
[Lauffähiges Micro-Doppler-Beispiel](../examples/example-sionna-micro-doppler-attached-phone.sh)

## 1. Zweck und Scope

Passive Objekte sind **Nicht-Funk-Streuer** (z. B. ein gekleideter, gehender
Mensch), die Strahlen in der Raytracing-Szene **reflektieren, streuen und
absorbieren**, aber **nie TX- oder RX-Knoten** werden. Sie dienen der
Device-free Lokalisierung (DFL): Die Streuersignatur im Kanal verändert sich,
während sich die Umgebung oder Mobilteilnehmer bewegen.

Zusätzlich können **Radio-Knoten starr an ein passives Objekt angekoppelt**
werden (z. B. ein Smartphone in der Hand der gehenden Person): Der angekoppelte
Node bewegt sich konsistent mit dem Parent mit (Option A, server-seitig), und
seine Position wird mit jeder CSI-Antwort in das ns-3-Mobility-Modell
zurückgespiegelt (Position-Feedback).

## 2. ID-Konvention und Trennung

- Passive IDs sind **≥ 1 000 000** (`PASSIVE_OBJECT_ID_MIN` in
  `model/ns3sionna/ns3sionna_server.py`). Radio-Knoten bekommen kleine IDs.
- Die IDs müssen **eindeutig sein und dürfen nicht mit Radio-Node-IDs kollidieren** (Server-Validierung beim Start).
- Diese Trennung erlaubt der Analyse-Seite, GT-Zeilen sauber zu splitten:
  `id >= 1_000_000` → passive Meshes, `id < 1_000_000` → angekoppelte
  Radio-Knoten (z. B. `PASSIVE_ID_MIN` im Attached-Phone-Beispiel).

## 3. Protobuf-Schema (`model/message.proto`)

`SimInitMessage.passive_objects = 16`, Message `PassiveObject`:

| Feld | Nr. | Bedeutung |
|---|---|---|
| `id` | 1 | ≥ 1 000 000 |
| `mesh_file` | 2 | OBJ-Datei, relativ zum Scene-Ordner; leer wenn `animation` gesetzt |
| `material` | 3 | Radio-Materialname; leer → Server-Default `human_body` |
| `mobility` | 4 | `NodeInfo.WaypointModel` (server-seitige Mobility) |
| `orientation` | 5 | explizite Ausrichtung in Grad (nicht mit `animation` kombinierbar) |
| `align_to_heading` | 6 | Mesh in Fahrtrichtung drehen (Forward-Achse +x) |
| `animation` | 7 | `PassiveAnimation { manifest_file = 1 }` (Geh-Manifest-JSON) |
| `attachments` | 8 | `repeated Attachment { node_id = 1, offset = 2, follow_heading = 3 }` |

`NodeInfo.WaypointModel` (Mobility-oneof Feld 5, auch für Radio-Knoten nutzbar):
`repeated Waypoint { position = 1, pause_s = 2 }` + `speed = 2` (konstant, > 0).
Deterministisch (kein RNG): erster Waypoint = Startposition (Pause wird ignoriert),
nach dem letzten Waypoint bleibt das Objekt stehen. Waypoint-Positionen referenzieren
den **AABB-Zentrum** des Meshes.

**Attachment-Semantik:** `offset` im lokalen Frame des passiven Objekts
(nach der Lade-Rotation bei `align_to_heading`: forward = +x, left = +y, up = +z).
`follow_heading = true` rotiert den offset mit der Fahrtrichtung (starr
körpermontiert); `false` = fester Welt-Offset. Die Velocity des angekoppelten
Nodes wird auf die translationale Velocity des Parents gesetzt (rotatorischer
Doppler an Waypoint-Ecken wird **nicht** modelliert).

## 4. C++-Helper (`helper/sionna-helper.h/.cc`)

- Structs `SionnaHelper::SionnaPassiveObject` (inkl. `std::vector<SionnaPassiveAttachment>
  attachments`) und `SionnaPassiveAttachment { nodeId, offset, followHeading }`.
- API: `SionnaHelper::AddPassiveObject(const SionnaPassiveObject&)`.
- Serialisierung ins Proto **mit Validierung** vor dem Versand:
  - Attachment-Offsets müssen endlich sein (`std::isfinite`),
  - kein Radio-Node darf doppelt an dasselbe Objekt attached sein,
  - jeder `attachment.nodeId` muss eine existierende Radio-Node im Szenario referenzieren.

## 5. ns-3-Seite

- **`SionnaMobilityModel::MODEL_WAYPOINT`** (`model/sionna-mobility-model.*`):
  `AddWaypoint()` und `SetWaypointSpeed()` konfigurieren den Pfad in ns-3.
  Sionna führt die Bewegung für Radio-Knoten und passive Objekte
  deterministisch mit `update_to_time()` aus.
- **Position-Feedback** (`model/sionna-propagation-cache.cc`, `GetPropagationLoss(a,b,txPowerDbm)`):
  Die server-seitig bestimmte Position eines angekoppelten Nodes wird mit jeder
  CSI-Antwort per `SetPosition` in das ns-3-Mobility-Modell zurückgespiegelt.
  **Position-only** (`DoGetVelocity()` bleibt (0,0,0)), path-abhängig (nur das
  3-Argument-Overload). Die GT-CSV bleibt authoritative für Position **und** Velocity.

## 6. Server-Verhalten (`model/ns3sionna/ns3sionna_server.py`)

### 6.1 Initialisierung (`_init_passive_objects`, beim `SimInitMessage`)

Zwei-Pass-Design: erst komplette Validierung ohne Szenen-Mutation, dann Laden.
Validierungen (exakte Fehlermeldungen):

- `MODE_P2MP_LAH is not supported with passive objects` (LAH-Pfad lehnt ab, s. §8),
- `fixed_coherence_time_ms must be > 0 when passive objects are configured`,
- `id < 1_000_000` bzw. ID-Kollision mit Radio-Node/anderem passiven Objekt,
- `mesh_file` **XOR** `animation` (statisches Mesh vs. Geh-Animation),
- explizite `orientation` nicht unterstützt für animierte Meshes (nutze `align_to_heading`),
- ein Radio-Node darf höchstens an **ein** passives Objekt attached sein,
- Mesh-Datei existiert; das Animations-Manifest wird read-only geladen, bevor die Szene verändert wird.

Geladen wird: OBJ-Mesh (oder erster Frame des Manifests) in die Mitsuba-3-Szene,
Radio-Material (`_resolve_passive_material`, Default `human_body`),
server-seitige Waypoint-Mobility.

### 6.2 Pro CSI-Request (Reihenfolge in `_place_tx_rx_nodes`)

1. `_update_nodes_to_time(req_sim_time, …)` — Radio-Nodes vorschalten,
2. `_place_passive_objects(req_sim_time)` — Waypoint-Mobility vorschalten,
   Mesh-Transformation aktualisieren, Velocity setzen, **GT-Zeile pro Objekt**,
3. `_place_attached_nodes(req_sim_time)` — angekoppelte Nodes werden platziert bei
   `parent_pos + R_z(heading)·offset`, Node-Mobility **überschrieben**,
   Velocity = Parent-Velocity, **GT-Zeile pro Node**,
4. `_place_tx_rx_node(...)` — TX/RX-Placement, dann Ray-Trace.

Placement-Details:

- **Heading** = `atan2(vy, vx)` der Parent-Velocity solange in Bewegung;
  stationär (Waypoint-Pause / nach Ankunft) bleibt die letzte Fahrtrichtung erhalten.
- **Geh-Animation:** Mesh-Vertices werden pro Request per Vertex-Morphing zwischen
  benachbarten Pose-Frames interpoliert; die Gang-Phase folgt der zurückgelegten
  Distanz entlang der Waypoints (eine Gang-Periode = ein Stride → keine Foot-Sliding).
  Manifest-Frames werden über das Token `####` adressiert; Forward-Rotation auf +x.
- **Orientation:** `align_to_heading` dreht das Mesh in Fahrtrichtung (Sionna-Euler,
  Heading um z); sonst exportierte Ausrichtung.

### 6.3 Ground-Truth-CSV (`NS3SIONNA_PASSIVE_GT_CSV`)

Header: `time_ns,id,x,y,z,vx,vy,vz`. Eine Zeile **pro Request** und Objekt —
Meshes mit `id ≥ 1e6`, angekoppelte Radio-Knoten mit `id < 1e6`. Default-Datei:
`passive_ground_truth.csv` im Server-Arbeitsverzeichnis. Diese CSV ist die
authoritative Trajektorie (Position **und** Velocity) für Offline-Analysen.

## 7. Nutzung (Beispiel `example-sionna-micro-doppler-attached-phone.cc`)

```cpp
SionnaHelper::SionnaPassiveObject passive;
passive.id = 1000001;
passive.meshFile = "";                       // bei Animation: erster Frame via Manifest
passive.animationManifest = "meshes/human_walk/human_walk_animation.json";
passive.material = "human_body";
passive.speed = 1.0;                         // m/s
// Waypoints: "x,y,z[:pause];x,y,z[:pause];..." (AABB-Zentren)
passive.waypoints.emplace_back(Vector(2.2, 3.9, 0.86), 0.0);
// … weitere Waypoints …
passive.alignToHeading = true;

SionnaHelper::SionnaPassiveAttachment attachment;
attachment.nodeId = phoneNodeId;             // muss existierende Radio-Node sein
attachment.offset = Vector(0.3, 0.0, 0.0);   // 0.3 m vorwärts im Körper-Frame
attachment.followHeading = true;             // starr körpermontiert
passive.attachments.push_back(attachment);

helper.AddPassiveObject(passive);
```

CLI-Flags des Beispiels: `--passiveMesh` / `--passiveAnimManifest`,
`--passiveWaypoints`, `--passiveSpeed`, `--attachOffsetX/Y/Z`,
`--attachFollowHeading`. Die Python-Analyse splittet die GT-CSV via
`PASSIVE_ID_MIN = 1_000_000` in Mensch- und Phone-Trajektorie.

## 8. RT-Pfad-Interaktion

- **Classic-Pfad (P2MP):** vollständig unterstützt (1 TX / 1 RX, Look-ahead-frei).
- **LAH-Pfad (`MODE_P2MP_LAH`):** **nicht unterstützt** — der Server wirft beim
  Start `MODE_P2MP_LAH is not supported with passive objects`. Look-ahead-Zustände
  und passive Scatterer sind derzeit nicht kombinierbar (bewusste Scope-Entscheidung).

## 9. Tests und Live-Verifikation

Die automatische CPU-Suite enthält `test_passive_objects.py` mit Tests
für Waypoint-Kinematik, Validierung, Animation, Attachments und
Protobuf-Round-trips. Ein Protobuf-Test prüft die getrennten Felder für
die RIS-Konfiguration (15) und passive Objekte (16).
Die [ai1-Befehle](#ai1-build-und-tests-mit-sionna220) aus der Migration führen diese Tests
sowie die bestehenden IRS-Regressionen aus. Der native Versuch prüft
zudem die CSI-Aufnahmen und den Positionsabgleich zwischen ns-3 und
der Ground-Truth-Trajektorie des angekoppelten Telefons.

## 10. Bewusste Grenzen

- Feedback ist **position-only**; Velocity stammt authoritative aus der GT-CSV.
- **Rotatorischer Doppler** an Waypoint-Ecken wird nicht modelliert (Velocity =
  translationale Parent-Velocity).
- Passive Objekte nur im **Classic-RT-Pfad** (LAH lehnt ab, §8).
- Passive Objekte werden **nie** TX/RX; IDs ≥ 1e6 halten sie von Radio-Nodes fern.
- Waypoint-Mobility ist deterministisch (kein RNG); Kollisions-/Okklusions-Logik
  zwischen passiven Objekten existiert nicht (Meshes können sich überlappen).
- Die Geh-Animation interpoliert zwischen Frames (kein physikalisch korrektes
  Fuß-Kontakt-Modell); Foot-Sliding wird über die distanzbasierte Gang-Phase vermieden.

## 11. Interaktion mit dem RIS-Modell und Serverbetrieb

Passive Objekte und ein RIS können im klassischen positionsbasierten
RT-Pfad in derselben Szene konfiguriert werden. Die direkte RIS-
Fokus-API für einen angekoppelten TX oder RX wird abgelehnt. Explizite
Zellphasen sind auch in dieser Konfiguration möglich.
Der ROUTER verwendet standardmäßig isolierte Worker mit Mobility-Checkpoint.
Nach einem Worker-Ausfall lädt er die Meshes erneut, stellt Waypoint-Zustand,
Gehphase und Heading wieder her und schreibt die Ground-Truth-Datei ab
dem letzten bestätigten Stand fort. Jede gleichzeitige Sitzung benötigt
einen eigenen Ground-Truth-Pfad.
[RIS-Anleitung](ris.md) · [RT-Worker-Recovery](rt-worker-recovery.md)

## ai1-Build und Tests mit sionna220

Der Lauf verwendet den bestehenden Scratch-Build und installiert keine
Pakete. Im letzten ai1-Lauf waren Python 3.12.16, Sionna RT 2.2.0,
Mitsuba 3.9.1, Dr.Jit 1.5.0, NumPy 2.5.4 und PyTorch 2.15.0+cu132
installiert. Die Prüfung protokolliert die vorhandenen Versionen.
Die Regressionen laufen auf der CPU. Das animierte Live-Beispiel nutzt
anschließend den CUDA-Backend auf ai1 mit diffuser Streuung.
Für den Funktionsnachweis wird RT-Preset 2 auf 4096 Samples pro Quelle
und drei Interaktionen begrenzt. Der Lauf prüft die Integration und
liefert keine Materialkalibrierung.

```bash
set -euo pipefail
irs_run=/scratch/zubow/ns3sionna-2.0-irs/stage1.HnuGgw6F
irs_host=zubow@ai1.tkn.tu-berlin.de
irs_jump=lab00.tkn.tu-berlin.de
COPYFILE_DISABLE=1 tar -cf - \
  examples/CMakeLists.txt examples/example-sionna-micro-doppler-attached-phone.{cc,py,sh} \
  helper/sionna-helper.{cc,h} model/message.proto model/sionna-mobility-model.{cc,h} \
  model/ns3sionna/{mobility.py,ns3sionna_server.py,ns3sionna_router.py,rt_worker_session.py} \
  model/ns3sionna/tests/test_passive_objects.py model/ns3sionna/models/simple_room/meshes/human_walk \
  tools/{run_cpu_regressions,t15_doppler_gate,t15_plot_results,t16_packet_csi_analysis}.py | \
  ssh -J "$irs_jump" -o BatchMode=yes -o ConnectTimeout=8 "$irs_host" \
    "tar -xf - -C '$irs_run/ns-3.40/contrib/sionna'"
ssh -J "$irs_jump" -o BatchMode=yes -o ConnectTimeout=8 "$irs_host" \
  "TMPDIR='$irs_run/tmp' /home/ccs/zubow/miniconda3/bin/conda run -n sionna220 --no-capture-output bash -s -- '$irs_run'" <<'AI1_PASSIVE_OBJECTS'
set -euo pipefail
irs_run=$1
cd "$irs_run/ns-3.40"
server="$PWD/contrib/sionna/model/ns3sionna"
run_dir=$(mktemp -d "$irs_run/logs/passive-objects.XXXXXX")
printf 'Validation logs: %s\n' "$run_dir"
export DRJIT_CACHE_DIR="$irs_run/cache/drjit"
export XDG_CACHE_HOME="$irs_run/cache"
export TMPDIR="$irs_run/tmp"
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$server"
export MPLBACKEND=Agg
python --version 2>&1 | tee "$run_dir/versions.log"
CUDA_VISIBLE_DEVICES='' python "$server/tests/test_imports.py" 2>&1 | tee -a "$run_dir/versions.log"
cmake --build cmake-cache --parallel 4 --target \
  ns3sionna-example-sionna-micro-doppler-attached-phone ns3sionna-example-passive-irs libsionna-test test-runner \
  2>&1 | tee "$run_dir/build.log"
build/utils/*test-runner* --suite=sionna --verbose 2>&1 | tee "$run_dir/native-tests.log"
for suite in test_passive_objects test_irs_stage1 test_passive_irs test_lookahead_storage test_rt_worker; do
  CUDA_VISIBLE_DEVICES='' python -m unittest discover -s "$server/tests" -p "$suite.py" -v \
    2>&1 | tee "$run_dir/$suite.log"
done

nvidia-smi --query-gpu=index,name,driver_version --format=csv | tee "$run_dir/gpu.log"
python "$server/tests/test_imports.py" 2>&1 | tee "$run_dir/cuda-versions.log"
grep -Fx 'Mitsuba variant: cuda_ad_mono_polarized' "$run_dir/cuda-versions.log"
export NS3SIONNA_PASSIVE_GT_CSV="$run_dir/passive_ground_truth.csv"
export MPLCONFIGDIR="$run_dir/matplotlib"
export RUN_DIR="$run_dir"
python -u - "$server/models" >"$run_dir/server.log" 2>&1 <<'PY' &
import sys
from ns3sionna_server import SionnaEnv

env = SionnaEnv(model_folder=sys.argv[1], rt_mode=2, VERBOSE=False)
env.rt_samples_per_src = 4096
env.rt_max_depth = 3
env.run("tcp://127.0.0.1:*")
PY
server_pid=$!
trap 'kill "$server_pid" 2>/dev/null || true; wait "$server_pid" 2>/dev/null || true' EXIT
for ((attempt=0; attempt<60; attempt++)); do
    if grep -q '^Sionna server socket ready at ' "$run_dir/server.log"; then break; fi
    kill -0 "$server_pid"
    sleep 1
done
endpoint=$(sed -n 's/^Sionna server socket ready at //p' "$run_dir/server.log")
test -n "$endpoint"
SERVER_ADDRESS="$endpoint" PYTHON=python SIM_END_SEC=2 ECHO_INTERVAL_MS=8 \
  CACHING=true COHERENCE_MS=4 timeout 300 \
  bash contrib/sionna/examples/example-sionna-micro-doppler-attached-phone.sh \
  2>&1 | tee "$run_dir/micro-doppler.log"
wait "$server_pid"

python - "$run_dir" <<'PY' | tee "$run_dir/feedback.log"
import sys
from pathlib import Path
import numpy as np

root = Path(sys.argv[1])
gt = np.loadtxt(root / "passive_ground_truth.csv", delimiter=",", skiprows=1)
rx = np.loadtxt(root / "example-sionna-micro-doppler-attached-phone-time-pos.csv", delimiter=",")
assert rx.ndim == 2 and len(rx) > 100, f"Insufficient packet CSI samples: {rx.shape}"
ids = np.unique(gt[:, 1])
assert len(ids) == 2 and ids[0] < 1_000_000 <= ids[1], ids
phone = gt[gt[:, 1] == ids[0]]
person = gt[gt[:, 1] == ids[1]]
assert np.ptp(person[:, 3]) > 0.5 and np.ptp(phone[:, 3]) > 0.5
# ns-3 feeds back the last CSI position. Interpolation across a
# waypoint corner would introduce positions the server never returned.
samples = np.searchsorted(phone[:, 0] / 1e9, rx[:, 0], side="right") - 1
assert np.all(samples >= 0)
errors = np.linalg.norm(rx[:, 1:4] - phone[samples, 2:5], axis=1)
assert np.all(np.isfinite(errors)) and errors.max() < 0.02, errors.max()
assert list(root.glob("attached-phone_spectrogram_*.png"))
print(f"CSI packets={len(rx)} phone_gt_rows={len(phone)} person_gt_rows={len(person)} "
      f"position_error_median_mm={np.median(errors)*1000:.3f} "
      f"position_error_max_mm={errors.max()*1000:.3f}")
PY
AI1_PASSIVE_OBJECTS
```

## Validierungsergebnis auf ai1

Der Build, die native ns-3-Suite `sionna` und alle 89 Python-Tests
bestanden mit `sionna220`, darunter 46 Tests für passive Objekte und
die bestehenden RIS-Regressionen.

Der CUDA-Smoke-Test nutzte eine NVIDIA H100 NVL mit
`cuda_ad_mono_polarized`. In zwei simulierten Sekunden lieferte das
Beispiel 119 erfasste CSI-Pakete, je 140 Ground-Truth-Zeilen für Mensch
und Telefon sowie ein Micro-Doppler-Spektrogramm. Der Vergleich der
ns-3-Paketposition mit dem jeweils letzten Ground-Truth-Snapshot
ergab eine Abweichung von 0,004 mm im Median und 0,006 mm im Maximum.
In der Spektralanalyse entstanden 123 gleichmäßig abgetastete Werte
bei 125 Hz. Dieser kurze Lauf prüfte die Integration und die
Positionstreue, ohne die physikalische Doppler-Signatur zu kalibrieren.

Die Build- und CPU-Logs liegen auf ai1 unter
`/scratch/zubow/ns3sionna-2.0-irs/stage1.HnuGgw6F/logs/passive-objects.pSjFxJ/`.
Der erfolgreiche CUDA-Lauf liegt unter
`/scratch/zubow/ns3sionna-2.0-irs/stage1.HnuGgw6F/logs/passive-objects.5Haf0o/`.
