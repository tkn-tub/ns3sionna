# Statische passive IRS

`SionnaHelper::ConfigurePassiveIrs` überträgt ein Panel beim nächsten `Start()`.
Die Stage-1-Beispiele verwenden Positionsmodus, `MODE_P2P` und je einen isotropen,
vertikal polarisierten Port auf Sender- und Empfängerseite. Aktiviere dafür
`ConfigureTransmitArray(1, 1, 0.5, 0.5, "iso", "V")` und dieselbe
Konfiguration für `ConfigureReceiveArray`. Eine Sitzung ohne Panel verwendet
die bisherige Kanalberechnung. Profilwechsel und Lookahead sind in
[Stage 2](irs-stage2.md) beschrieben.

```cpp
helper.SetMode(SionnaHelper::MODE_P2P);
helper.ConfigureTransmitArray(1, 1, 0.5, 0.5, "iso", "V");
helper.ConfigureReceiveArray(1, 1, 0.5, 0.5, "iso", "V");
helper.ConfigurePassiveIrs(Vector(0.1, 2.0, 1.0), 0, 0, 0,
                           1, 2, 0.025, 0.025, {0, 1.57}, 0.8);
```

Der Mittelpunkt und die Zellabstände sind in Metern angegeben. Das lokale
Panel liegt in der YZ-Ebene mit Vorderseite `+X`. Zeilen zählen entlang `+Z`,
Spalten entlang `+Y`. Zur Pose gehört die Rotation
`Rz(Azimut) Ry(-Elevation) Rx(Roll)` in Grad. Das Profil enthält je Zelle
eine Phase in Radiant, in Zeilenreihenfolge mit der Spalte als schnellem Index.
Der letzte Parameter ist der modellierte Leistungswirkungsgrad in `[0, 1]`.
Ein Profil mit Wirkungsgrad null liefert keinen IRS-Beitrag. Um zu einem
Punkt zu fokussieren, kann das Skript für jede Zelle die Phase
`2π fc (dTX + dRX) / c` modulo `2π` bestimmen und bei Bedarf quantisieren.
Die Koeffizienten bleiben über die OFDM-Töne fest eingestellt.

Der skalare Zellbeitrag verwendet Zellfläche `A`, Winkel `θTX`, `θRX` zur
Flächennormalen und Distanz `dTX`, `dRX`. Die Feldamplitude skaliert wie
`A sqrt(η cos(θTX) cos(θRX)) / (4π dTX dRX)`. Diese Apertur-Näherung setzt
kleine, unabhängig streuende Zellen mit idealisierter Winkelantwort voraus.
Die sphärischen Laufzeiten über die gesamte Apertur erlauben einen Fokus im
Nahfeld des Panels. Die absolute Hardwareantwort braucht Messkalibrierung.
Stage 1 prüft die Teilstrecken gegen die Szenengeometrie. Ein Treffer blockiert
die betreffende Teilstrecke. Zusätzliche Wandinteraktionen mit der IRS gehören
zur erweiterten Stufe. Modell und Koordinatenvertrag sind im
[IRS-Entwurf](irs-design.md) beschrieben. [Tang et al.](https://arxiv.org/abs/1911.05326)

## Automatische IRS-Tests

Der bestehende CPU-Regressionslauf führt `test_passive_irs` und
`test_irs_stage1` bei Pushes und Pull Requests aus. Die Tests prüfen die
analytische Einzelzellreferenz, beide Sichtstrecken, die Panelorientierung,
Fokussierung und die Phasenreferenz. Die 16×16-Regression berechnet die
komplexen IRS-Beiträge der drei Profile für alle 256 Töne aus einer
unabhängigen Aperturreferenz. Die Baseline stammt aus derselben RT-Szene.
Der ns-3-End-to-End-Test startet einen echten Sionna-REP-Server auf einem
freien Loopback-Port. Das native Beispiel ruft Laufzeit, Dämpfung und die
komplexe CFR auf dem 768-Ton-Schutzraster über `SionnaHelper`, ZeroMQ und den
Propagationscache ab. Der Test vergleicht alle Werte mit der analytischen
Referenz für zwei Zellen. Der RT-Backend bleibt für die Sichttests aktiv.

### ai1-Befehle für die beiden automatischen Stage-1-Tests

Der Lauf verwendet die bestehende Conda-Umgebung `sionna220` und baut das
geänderte native Beispiel im vorhandenen Stage-1-Build. Logs und temporäre
Testdateien bleiben unter dem zugehörigen Scratch-Verzeichnis.

```bash
set -euo pipefail
irs_run=/scratch/zubow/ns3sionna-2.0-irs/stage1.HnuGgw6F
irs_host=zubow@ai1.tkn.tu-berlin.de
irs_jump=lab00.tkn.tu-berlin.de
COPYFILE_DISABLE=1 tar -cf - examples/example-passive-irs.cc \
  examples/compare-passive-irs-16x16.py model/ns3sionna/tests/test_irs_stage1.py \
  tools/run_cpu_regressions.py | ssh -J "$irs_jump" -o BatchMode=yes -o ConnectTimeout=8 "$irs_host" \
  "tar -xf - -C '$irs_run/ns-3.40/contrib/sionna'"
ssh -J "$irs_jump" -o BatchMode=yes -o ConnectTimeout=8 "$irs_host" \
  "TMPDIR='$irs_run/tmp' /home/ccs/zubow/miniconda3/bin/conda run -n sionna220 --no-capture-output bash -s -- '$irs_run'" <<'AI1_AUTO'
set -euo pipefail
irs_run=$1
cd "$irs_run/ns-3.40"
server="$PWD/contrib/sionna/model/ns3sionna"
export CUDA_VISIBLE_DEVICES=''
export DRJIT_CACHE_DIR="$irs_run/cache/drjit"
export XDG_CACHE_HOME="$irs_run/cache"
export TMPDIR="$irs_run/tmp"
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$server"
python --version 2>&1 | tee "$irs_run/logs/stage1-auto-versions.log"
python "$server/tests/test_imports.py" 2>&1 | tee -a "$irs_run/logs/stage1-auto-versions.log"
cmake --build cmake-cache --parallel 4 --target ns3sionna-example-passive-irs \
  2>&1 | tee "$irs_run/logs/stage1-auto-build.log"
python -m unittest discover -s "$server/tests" -p 'test_irs_stage1.py' -v \
  2>&1 | tee "$irs_run/logs/stage1-auto-tests.log"
python -m unittest discover -s "$server/tests" -p 'test_passive_irs.py' -v \
  2>&1 | tee "$irs_run/logs/stage1-unit-tests.log"
AI1_AUTO
```

Der Lauf auf ai1 mit `sionna220` und `llvm_ad_mono_polarized` baute das
native Beispiel erfolgreich. Die 16×16-CPU-Regression und der ns-3-End-to-End-Test
bestanden gemeinsam in 6,13 s. Die acht bestehenden IRS-Tests bestanden in
1,88 s. Die Protokolle stehen unter `logs/stage1-auto-build.log`,
`logs/stage1-auto-tests.log` und `logs/stage1-unit-tests.log`.

## Vorgesehene Befehle für ai1

Aus dem lokalen Checkout auf `irs`. Der Lauf erhält ein eigenes Verzeichnis
unter `/scratch/zubow/ns3sionna-2.0-irs`. Der ns-3-Stand entspricht der CPU-CI.
Der CPU-Lauf verwendet die bestehende Conda-Umgebung `sionna220`. Die
Versionsbefehle protokollieren die tatsächlich auf ai1 verwendeten Pakete und
das Mitsuba-Backend. Transfer, Build und Tests starten nach Freigabe.

```bash
irs_host=${IRS_SSH_HOST:-zubow@ai1.tkn.tu-berlin.de}
irs_jump=${IRS_SSH_JUMP:-lab00.tkn.tu-berlin.de}
irs_run=$(ssh -n -J "$irs_jump" -o BatchMode=yes -o ConnectTimeout=8 "$irs_host" 'mkdir -p /scratch/zubow/ns3sionna-2.0-irs && mktemp -d /scratch/zubow/ns3sionna-2.0-irs/stage1.XXXXXXXX')
printf 'ai1 workspace: %s\n' "$irs_run"
git ls-files --cached --others --exclude-standard -z |
  rsync -a -e "ssh -J $irs_jump" --from0 --files-from=- ./ "$irs_host:$irs_run/sionna/"
git rev-parse HEAD | ssh -J "$irs_jump" "$irs_host" "cat > '$irs_run/base-revision.txt'"

ssh -J "$irs_jump" "$irs_host" bash -s -- "$irs_run" <<'AI1'
set -euo pipefail
irs_run=$1
cd "$irs_run"
mkdir -p logs results cache tmp
git clone --branch ns-3.40 https://github.com/nsnam/ns-3-dev-git.git ns-3.40 2>&1 | tee logs/ns3-source.log
git -C ns-3.40 checkout --detach 4fdc985b5d5b800992e0ce87df7a727e32033794 2>&1 | tee -a logs/ns3-source.log
mv sionna ns-3.40/contrib/sionna
AI1

ssh -J "$irs_jump" "$irs_host" \
  "TMPDIR='$irs_run/tmp' /home/ccs/zubow/miniconda3/bin/conda run -n sionna220 --no-capture-output bash -s -- '$irs_run'" <<'AI1_CONDA'
set -euo pipefail
irs_run=$1
cd "$irs_run/ns-3.40"
export CUDA_VISIBLE_DEVICES=''
export DRJIT_CACHE_DIR="$irs_run/cache/drjit"
export XDG_CACHE_HOME="$irs_run/cache"
export TMPDIR="$irs_run/tmp"
export PYTHONDONTWRITEBYTECODE=1
{
  python3 --version
  g++ --version
  cmake --version
  ninja --version
  protoc --version
  pkg-config --modversion libzmq protobuf
} 2>&1 | tee "$irs_run/logs/conda-system-versions.log"
server="$PWD/contrib/sionna/model/ns3sionna"
python -m pip freeze | tee "$irs_run/logs/python-versions.log"
python "$server/tests/test_imports.py" 2>&1 | tee "$irs_run/logs/imports.log"

./ns3 configure --enable-examples --enable-tests \
  --enable-modules=sionna,wifi,internet,applications,buildings,lte \
  2>&1 | tee "$irs_run/logs/configure.log"
cmake --build cmake-cache --parallel 4 2>&1 | tee "$irs_run/logs/build.log"
export PYTHONPATH="$server"
python -m unittest discover -s "$server/tests" -p 'test_passive_irs.py' -v \
  2>&1 | tee "$irs_run/logs/irs-tests.log"
python -m unittest discover -s "$server/tests" -p 'test_mimo_data_contract.py' -v \
  2>&1 | tee "$irs_run/logs/cfr-tests.log"
python -m unittest discover -s "$server/tests" -p 'test_router_dashboard_hooks.py' -v \
  2>&1 | tee "$irs_run/logs/router-tests.log"
build/utils/*test-runner* --suite=sionna --verbose 2>&1 | tee "$irs_run/logs/native-tests.log"

run_irs_example() (
  result=$1
  arguments=$2
  rep_log="$irs_run/logs/rep-$result.log"
  python -u "$server/ns3sionna_server.py" --model_folder "$server/models" \
    --rt_fast --single_run --bind 'tcp://127.0.0.1:*' > "$rep_log" 2>&1 &
  irs_server_pid=$!
  trap 'kill "$irs_server_pid" 2>/dev/null || true' EXIT
  for attempt in $(seq 1 60); do
    kill -0 "$irs_server_pid"
    if grep -q 'Sionna server socket ready' "$rep_log"; then break; fi
    sleep 1
  done
  endpoint=$(sed -n 's/^Sionna server socket ready at //p' "$rep_log")
  test -n "$endpoint"
  timeout 120 ./ns3 run --no-build "ns3sionna-example-passive-irs --serverUrl=$endpoint $arguments" \
    2>&1 | tee "$irs_run/results/$result.log"
  wait "$irs_server_pid"
)
run_irs_example baseline '--irs=0'
run_irs_example irs '--irs=1'
run_irs_example backside '--irs=1 --azimuth=180'
run_irs_example phase-profile '--irs=1 --secondPhase=3.141592653589793'
AI1_CONDA
```

## Validierung auf ai1

Der Lauf unter `/scratch/zubow/ns3sionna-2.0-irs/stage1.HnuGgw6F` verwendete
Python 3.12.16, Sionna und Sionna RT 2.2.0, Mitsuba 3.9.1 mit
`llvm_ad_mono_polarized`, Dr.Jit 1.5.0, NumPy 2.5.4 und PyTorch 2.15.0+cu132.
Der Build verwendete GCC 14.2.0, CMake 3.31.6, Ninja 1.12.1, Protobuf 27.1
und ZeroMQ 4.3.5. Die ausführlichen Versionslisten stehen unter `logs/`.
Der Build, die native Suite `sionna`, acht IRS-Tests, 14 CFR-Vertragstests und
13 ROUTER-Regressionstests waren erfolgreich.

| Beispielkonfiguration | Erste Ankunft (ns) | Wideband Loss (dB) | Normierte CFR am mittleren Ton |
| --- | ---: | ---: | --- |
| Ohne IRS | 5 | 47.2001 | `0.854609 + 0.0773819j` |
| IRS, Phasen `(0, 0)` | 5 | 47.2647 | `0.852391 + 0.0757697j` |
| IRS abgewandt, Azimut 180° | 5 | 47.2001 | `0.854609 + 0.0773819j` |
| IRS, Phasen `(0, π)` | 5 | 47.1967 | `0.854927 + 0.0745525j` |

Die Rückseite stimmt in der Beispielausgabe mit der Baseline überein. Das
Ändern der zweiten Zellphase ändert bei gleicher erster Ankunft die komplexe
CFR. Die Werte stammen aus dem Zweizellen-Beispiel und dienen als
Funktionsprüfung. Die vier Ausgaben stehen unter `results/`.

## Vergleich mit 16 × 16 Zellen

Der Vergleich misst denselben statischen SISO-Link in `simple_room` bei
5,21 GHz mit 256 Tönen über 20 MHz. Die IRS liegt bei `(0.1, 2.0, 1.0)` m
mit der Vorderseite `+X`. Ihre 256 Zellen mit 2,5 cm Rasterabstand belegen
eine Fläche von 40 × 40 cm. TX und RX bleiben bei `(1.0, 1.5, 1.0)` m und
`(2.0, 2.5, 1.0)` m. Alle Fälle verwenden denselben RT-Seed.

Das fokussierte Profil kompensiert die Wegphase der Strecke über jede Zelle
bei der Trägerfrequenz. Der Vergleich erfasst die Wideband-Dämpfung des
Gesamtkanals und die mittlere Leistung des isolierten IRS-Beitrags, den das
Skript bei gemeinsamer Zeitreferenz als komplexe Differenz zur Baseline
berechnet. Die Ausgabe enthält außerdem die Sichtbarkeit der Zellen und die
komplexe CFR pro Ton. Dazu wird dieselbe `SionnaEnv`-Kanalroutine mit dem
Protobuf-Vertrag aus dem ns-3-Lauf aufgerufen. Der vorhandene Build liefert
die Protobuf-Bindings.

```bash
set -euo pipefail
irs_run=/scratch/zubow/ns3sionna-2.0-irs/stage1.HnuGgw6F
irs_host=zubow@ai1.tkn.tu-berlin.de
irs_jump=lab00.tkn.tu-berlin.de
ssh -J "$irs_jump" -o BatchMode=yes -o ConnectTimeout=8 "$irs_host" \
  "cat > '$irs_run/ns-3.40/contrib/sionna/examples/compare-passive-irs-16x16.py'" \
  < examples/compare-passive-irs-16x16.py
ssh -J "$irs_jump" -o BatchMode=yes -o ConnectTimeout=8 "$irs_host" \
  "TMPDIR='$irs_run/tmp' /home/ccs/zubow/miniconda3/bin/conda run -n sionna220 --no-capture-output bash -s -- '$irs_run'" <<'AI1_COMPARE'
set -euo pipefail
irs_run=$1
project="$irs_run/ns-3.40/contrib/sionna"
server="$project/model/ns3sionna"
export CUDA_VISIBLE_DEVICES=''
export DRJIT_CACHE_DIR="$irs_run/cache/drjit"
export XDG_CACHE_HOME="$irs_run/cache"
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$server"
output=$(mktemp -d "$irs_run/results/irs16x16.XXXXXXXX")
printf 'Results: %s\n' "$output"
python --version 2>&1 | tee "$output/versions.log"
python "$server/tests/test_imports.py" 2>&1 | tee -a "$output/versions.log"
python "$project/examples/compare-passive-irs-16x16.py" --output "$output/cfr.csv" \
  2>&1 | tee "$output/comparison.log"
AI1_COMPARE
```

Der CPU-Lauf mit `sionna220` lief in `results/irs16x16.TNxkBWW1` innerhalb
des oben genannten Scratch-Verzeichnisses. Die erste Ankunft lag in allen
drei Fällen bei 5 ns. Bei beiden IRS-Profilen waren alle 256 Zellen auf
beiden Teilstrecken sichtbar.

| Konfiguration | Wideband-Dämpfung des Gesamtkanals (dB) | Leistungsverhältnis des Gesamtkanals zur Baseline (dB) | Isolierter IRS-Kanalgewinn (dB) |
| --- | ---: | ---: | ---: |
| Ohne IRS | 48.16 | 0.00 | — |
| Einheitliche Phase | 49.86 | −1.70 | −59.67 |
| Auf den RX fokussiert | 52.48 | −4.32 | −45.87 |

Die Fokussierung erhöht die Leistung des IRS-Beitrags gegenüber dem
einheitlichen Profil um 13,80 dB. Im Gesamtkanal überlagert sich das stärkere
IRS-Signal für dieses Profil überwiegend destruktiv mit dem Umgebungskanal.
Der gemeinsame Phasenoffset des Panels wurde bei diesem Vergleich fest
gehalten. `cfr.csv` enthält die drei komplexen Kanalantworten für alle
256 Töne, `comparison.log` die ungerundeten Messwerte.

## Gemeinsamen Phasenoffset für das fokussierte Profil optimieren

Sei `B[k]` der Umgebungskanal und `I[k]` der isolierte Beitrag des
fokussierten IRS-Profils. Ein gemeinsamer Offset `φ` dreht alle Beiträge um
denselben Winkel. Das Ziel ist der Mittelwert von `|B[k] + exp(jφ) I[k]|²`
über alle 256 Töne. Sein einziger von `φ` abhängiger Term ist der Realteil
von `exp(jφ) sum(conj(B[k]) I[k])` mit einem positiven Vorfaktor. Das
Maximum liegt bei `φ = -arg(sum(conj(B[k]) I[k]))`. Das Skript misst das
so konfigurierte Panel separat und vergleicht seine komplexe CFR pro Ton
mit der analytischen Vorhersage. Szene, Subcarrier-Gitter, IRS-Größe und
Wirkungsgrad entsprechen dem vorherigen Vergleich.

```bash
set -euo pipefail
irs_run=/scratch/zubow/ns3sionna-2.0-irs/stage1.HnuGgw6F
irs_host=zubow@ai1.tkn.tu-berlin.de
irs_jump=lab00.tkn.tu-berlin.de
ssh -J "$irs_jump" -o BatchMode=yes -o ConnectTimeout=8 "$irs_host" \
  "cat > '$irs_run/ns-3.40/contrib/sionna/examples/compare-passive-irs-16x16.py'" \
  < examples/compare-passive-irs-16x16.py
ssh -J "$irs_jump" -o BatchMode=yes -o ConnectTimeout=8 "$irs_host" \
  "TMPDIR='$irs_run/tmp' /home/ccs/zubow/miniconda3/bin/conda run -n sionna220 --no-capture-output bash -s -- '$irs_run'" <<'AI1_OFFSET'
set -euo pipefail
irs_run=$1
project="$irs_run/ns-3.40/contrib/sionna"
server="$project/model/ns3sionna"
export CUDA_VISIBLE_DEVICES=''
export DRJIT_CACHE_DIR="$irs_run/cache/drjit"
export XDG_CACHE_HOME="$irs_run/cache"
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$server"
output=$(mktemp -d "$irs_run/results/irs16x16-offset.XXXXXXXX")
printf 'Results: %s\n' "$output"
python --version 2>&1 | tee "$output/versions.log"
python "$server/tests/test_imports.py" 2>&1 | tee -a "$output/versions.log"
python "$project/examples/compare-passive-irs-16x16.py" --optimize-offset \
  --output "$output/cfr.csv" 2>&1 | tee "$output/comparison.log"
AI1_OFFSET
```

Der Lauf mit `sionna220` ergab einen gemeinsamen Offset von
**+2,745972 rad (+157,3326°)**. Die Tabelle gibt erst das linear über alle
256 Töne gemittelte Leistungsverhältnis `P_RX / P_TX` in dB an und dann den
Unterschied zur Baseline bei gleicher Sendeleistung.

| Profil | Mittlere Empfangsleistung relativ zur Sendeleistung (dB) | Relativ zur Baseline (dB) |
| --- | ---: | ---: |
| Ohne IRS | −48,16 | 0,00 |
| Einheitliche Phase | −49,86 | −1,70 |
| RX-Fokus mit Offset 0 | −52,48 | −4,32 |
| RX-Fokus mit optimiertem Offset | −40,99 | +7,17 |

Die Optimierung gewinnt 11,49 dB gegenüber dem Fokus mit Offset 0. Der
isolierte IRS-Kanalgewinn bleibt bei −45,87 dB. Der gemeinsame Offset dreht
seine Phase relativ zum Umgebungskanal und ändert so die kohärente Summe.
Der separate Sionna-Lauf stimmte auf allen 256 Tönen mit der Vorhersage
überein. `cfr.csv`, `comparison.log` und `versions.log` liegen unter
`results/irs16x16-offset.fOAxVWhE` innerhalb des Stage-1-Scratch-Verzeichnisses.
