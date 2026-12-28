# IRS Stage 2 · Profilwechsel aus dem ns-3-Skript

Das Panel und sein Startprofil werden vor `helper.Start()` wie in
[Stage 1](irs-stage1.md) konfiguriert. Für einen Profilwechsel ruft das
Skript `UpdatePassiveIrsProfile` in einem normalen ns-3-Event auf.
Der Vektor enthält für jede Zelle eine Phase in Radiant in derselben
Zeilenreihenfolge wie das Startprofil. Die Panelgeometrie bleibt fest.

```cpp
Simulator::Schedule(MilliSeconds(10), [&helper] {
    helper.UpdatePassiveIrsProfile({0.0, 3.141592653589793});
});
```

Der Helper sendet `IrsProfileUpdate` über den bestehenden ZMQ-Socket. Die
Nachricht trägt eine aufsteigende Sitzungsrevision, `Simulator::Now()` in
Nanosekunden und die vollständige Phasenliste. Der Server bestätigt die aktive
Revision mit `IrsProfileUpdateAck`. Ein erneuter identischer Befehl für die
aktive Revision ist idempotent. Eine ungültige Phasenliste, eine abweichende
Revision oder ein rückdatierter Befehl wird abgewiesen. Bei unklarem
Transportausgang bricht ns-3 ab, damit Client und Server keine verschiedenen
Profile verwenden.

Das Profil wirkt atomar in der ns-3-Ereignisreihenfolge. Geht zum selben
Zeitpunkt eine Kanalabfrage vor dem Update-Event ein, gilt das bisherige
Profil. Ab dem bestätigten Update verwendet der nächste Kanalzugriff das neue
Profil. ZMQ-Wartezeit verbraucht Wall-Clock-Zeit und keine Simulationszeit.
Stage 2 modelliert die Out-of-Band-Steuerung mit sofortiger Hardwareumschaltung.

Eine bestätigte Revision macht alle Propagations-Snapshots der Sitzung
ungültig. Jeder Cache am Helper erkennt die Änderung beim nächsten Lookup
oder Lesen seiner Speicherstatistik und leert auch die alten Lookahead-Einträge
mit zukünftigen Zeitstempeln. Bereits an die PHY übergebene Übertragungssnapshots
folgen der bisherigen PPDU-Semantik. Für die weiterhin skalare IRS sind
positionsbasiertes P2P, P2MP und Lookahead verfügbar. Ein Lookahead-Batch erhält
das Profil, das bei seiner Abfrage aktiv ist.

REP und ROUTER unterstützen denselben Protobuf-Befehl. Der isolierte ROUTER
stellt das zuletzt bestätigte Profil zusammen mit dem Worker-Checkpoint wieder
her. Im Replay-Modus wird der Befehl in Reihenfolge mit den Kanalabfragen
wiederholt. Die lokale CPU-Regression simuliert einen Worker-Ausfall direkt
nach der Bestätigung, bevor eine weitere Kanalabfrage einen Checkpoint erzeugt.

## Build und Tests auf ai1

Der Lauf verwendet die bestehende Conda-Umgebung `sionna220` und den Stage-1-
Build unter `/scratch/zubow/ns3sionna-2.0-irs`. Der Importcheck erfasst die
verwendeten Versionen. Erwartet werden Python 3.12.16, Sionna RT 2.2.0,
Mitsuba 3.9.1 und Dr.Jit 1.5.0 mit `llvm_ad_mono_polarized`. Es werden die
Protobuf-Bindings neu erzeugt und die betroffenen C++-Ziele inkrementell gebaut.

```bash
set -euo pipefail
irs_run=/scratch/zubow/ns3sionna-2.0-irs/stage1.HnuGgw6F
irs_host=zubow@ai1.tkn.tu-berlin.de
irs_jump=lab00.tkn.tu-berlin.de
COPYFILE_DISABLE=1 tar -cf - \
  examples/example-passive-irs.cc helper/sionna-helper.cc helper/sionna-helper.h \
  model/message.proto model/sionna-propagation-cache.cc model/sionna-propagation-cache.h \
  model/ns3sionna/passive_irs.py model/ns3sionna/ns3sionna_server.py \
  model/ns3sionna/ns3sionna_router.py model/ns3sionna/rt_worker.py \
  model/ns3sionna/rt_worker_session.py model/ns3sionna/tests/test_irs_stage1.py | \
  ssh -J "$irs_jump" -o BatchMode=yes -o ConnectTimeout=8 "$irs_host" \
  "tar -xf - -C '$irs_run/ns-3.40/contrib/sionna'"
ssh -J "$irs_jump" -o BatchMode=yes -o ConnectTimeout=8 "$irs_host" \
  "TMPDIR='$irs_run/tmp' /home/ccs/zubow/miniconda3/bin/conda run -n sionna220 --no-capture-output bash -s -- '$irs_run'" <<'AI1_STAGE2'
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
python --version 2>&1 | tee "$irs_run/logs/stage2-versions.log"
python "$server/tests/test_imports.py" 2>&1 | tee -a "$irs_run/logs/stage2-versions.log"
cmake --build cmake-cache --parallel 4 --target ns3sionna-example-passive-irs libsionna-test test-runner \
  2>&1 | tee "$irs_run/logs/stage2-build.log"
build/utils/*test-runner* --suite=sionna --verbose 2>&1 | tee "$irs_run/logs/stage2-native-tests.log"
for suite in test_irs_stage1 test_passive_irs test_lookahead_storage test_rt_worker test_router_dashboard_hooks; do
  python -m unittest discover -s "$server/tests" -p "$suite.py" -v \
    2>&1 | tee "$irs_run/logs/stage2-$suite.log"
done
AI1_STAGE2
```

## Ergebnis auf ai1

Der inkrementelle Build und die native Suite `sionna` bestanden mit
`sionna220` und dem Backend `llvm_ad_mono_polarized`. Im nativen
Umschalttest lagen beim Event bei 10 ms zwei Snapshots des alten Profils im
Cache. Die erste Abfrage nach dem bestätigten Update holte einen neuen Batch
mit drei Snapshots. Die für 20 ms gespeicherte CFR gehörte zum neuen Profil.
Der Server verarbeitete insgesamt zwei Kanalabfragen. Die CFR nach der
Umschaltung, ihre Laufzeit und ihre Dämpfung stimmten mit der analytischen
Zweizellen-Referenz überein.

Auch der simulierte Worker-Ausfall unmittelbar nach der Bestätigung und die
Prüfungen auf atomare Ablehnung und idempotente Wiederholung bestanden. Die
fünf Python-Suiten des dokumentierten Laufs meldeten zusammen 41 erfolgreiche
Tests. Die Protokolle liegen unter
`/scratch/zubow/ns3sionna-2.0-irs/stage1.HnuGgw6F/logs/stage2-*.log`.

## Lookahead-Profilwechsel mit bewegtem RX auf ai1

Der zusätzliche End-to-End-Test lässt den RX bei `(2, 2.5, 1)` m starten
und mit 10 m/s in `+X`-Richtung laufen. Der TX bleibt fest. ns-3 fordert
zunächst drei CSI-Snapshots mit 10 ms Abstand an. Bei 10 ms liest es zuerst
den alten Lookahead-Snapshot und schaltet dann das Profil um. Die Abfragen
bei 20 und 30 ms nutzen die neue Vorhersage. Der Test erwartet insgesamt
zwei RT-Abfragen. Er kontrolliert die aus dem Cache an das ns-3-Mobilitätsmodell
übertragene RX-Position sowie Laufzeit, Dämpfung und komplexe CFR über alle
768 Töne gegen die analytische Trajektorie und das jeweils aktive Profil.

Der Lauf verwendet die bestehende Conda-Umgebung `sionna220` und baut das
geänderte Beispiel inkrementell. Der Importcheck protokolliert die auf ai1
verwendeten Versionen und das CPU-Backend.

```bash
set -euo pipefail
irs_run=/scratch/zubow/ns3sionna-2.0-irs/stage1.HnuGgw6F
irs_host=zubow@ai1.tkn.tu-berlin.de
irs_jump=lab00.tkn.tu-berlin.de
COPYFILE_DISABLE=1 tar -cf - examples/example-passive-irs.cc \
  model/ns3sionna/tests/test_irs_stage1.py | \
  ssh -J "$irs_jump" -o BatchMode=yes -o ConnectTimeout=8 "$irs_host" \
  "tar -xf - -C '$irs_run/ns-3.40/contrib/sionna'"
ssh -J "$irs_jump" -o BatchMode=yes -o ConnectTimeout=8 "$irs_host" \
  "TMPDIR='$irs_run/tmp' /home/ccs/zubow/miniconda3/bin/conda run -n sionna220 --no-capture-output bash -s -- '$irs_run'" <<'AI1_MOVING_IRS'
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
python --version 2>&1 | tee "$irs_run/logs/stage2-moving-versions.log"
python "$server/tests/test_imports.py" 2>&1 | tee -a "$irs_run/logs/stage2-moving-versions.log"
cmake --build cmake-cache --parallel 4 --target ns3sionna-example-passive-irs \
  2>&1 | tee "$irs_run/logs/stage2-moving-build.log"
python -m unittest discover -s "$server/tests" -p 'test_irs_stage1.py' -v \
  2>&1 | tee "$irs_run/logs/stage2-moving-tests.log"
AI1_MOVING_IRS
```

Der Lauf auf ai1 mit `sionna220` und `llvm_ad_mono_polarized` bestand.
Der native Client sah folgenden Verlauf bei konstantem `y = 2,5 m` und
`z = 1,0 m`:

| Zeitpunkt | Beobachtete RX-Position x (m) | IRS-Profil im CSI |
| --- | ---: | --- |
| 10 ms vor dem Wechsel | 2,10 | Alt |
| 10 ms nach dem Wechsel | 2,10 | Neu |
| 20 ms | 2,20 | Neu |
| 30 ms | 2,30 | Neu |

Alle vier Laufzeiten, Dämpfungen und komplexen CFRs stimmten mit der
analytischen Referenz überein. Es gab genau zwei RT-Abfragen, bei 0 und
10 ms. Die Abfragen bei 20 und 30 ms verwendeten den neu vorausberechneten
Batch. Der gesamte Testlauf meldete sechs erfolgreiche Tests in 12,59 s.
Das Protokoll liegt unter `logs/stage2-moving-tests.log` im Scratch-Verzeichnis.

## Fokus-API für Knoten und Zielpunkte

`FocusPassiveIrs` berechnet die Zellphasen aus der TX-Position und der
Position des RX-Knotens oder eines Weltkoordinatenpunkts. Beide Enden der
Strecke müssen vor dem Panel liegen. Der optionale gemeinsame Phasenoffset
ist in Radiant angegeben und hat den Standardwert null.

```cpp
Simulator::Schedule(MilliSeconds(10), [&helper, ap, sta] {
    helper.FocusPassiveIrs(ap, sta, 0.37);
});

Simulator::Schedule(MilliSeconds(30), [&helper, ap] {
    helper.FocusPassiveIrs(ap, Vector(2.4, 2.25, 1.0));
});
```

Das Protobuf-Feld `IrsProfileUpdate.focus` trägt die TX-ID und entweder eine
RX-ID oder einen Punkt in Metern. Sionna wertet die Knotenpositionen zum
Zeitpunkt des ns-3-Events aus. Die Zellphase entspricht der Wegphase bei der
Trägerfrequenz plus gemeinsamem Offset modulo `2π`. Das bestätigte Profil
bleibt zwischen Aufrufen fest. Das gilt auch für Lookahead-Snapshots, deren
RX-Position sich in der Zukunft ändert. Eine abgewiesene Fokusanforderung
lässt das aktive Profil und den bestätigten Mobilitätszustand unverändert.
Der Worker-Checkpoint enthält die ausgewerteten Zellphasen, sodass ein
Neustart den Fokus am ursprünglich gewählten Ort erhält.

### Build und Tests der Fokus-API auf ai1

Der Lauf verwendet den bestehenden `sionna220`-Build auf ai1. Er baut die
geänderten Protobuf-Bindings und betroffenen nativen Ziele inkrementell.
Der Importcheck protokolliert die tatsächlich verwendeten Versionen. Erwartet
werden Python 3.12.16, Sionna RT 2.2.0, Mitsuba 3.9.1 und Dr.Jit 1.5.0 mit
`llvm_ad_mono_polarized`.

```bash
set -euo pipefail
irs_run=/scratch/zubow/ns3sionna-2.0-irs/stage1.HnuGgw6F
irs_host=zubow@ai1.tkn.tu-berlin.de
irs_jump=lab00.tkn.tu-berlin.de
COPYFILE_DISABLE=1 tar -cf - \
  examples/example-passive-irs.cc examples/compare-passive-irs-16x16.py \
  helper/sionna-helper.cc helper/sionna-helper.h model/message.proto \
  model/ns3sionna/passive_irs.py model/ns3sionna/ns3sionna_server.py \
  model/ns3sionna/rt_worker_session.py model/ns3sionna/tests/test_irs_stage1.py | \
  ssh -J "$irs_jump" -o BatchMode=yes -o ConnectTimeout=8 "$irs_host" \
  "tar -xf - -C '$irs_run/ns-3.40/contrib/sionna'"
ssh -J "$irs_jump" -o BatchMode=yes -o ConnectTimeout=8 "$irs_host" \
  "TMPDIR='$irs_run/tmp' /home/ccs/zubow/miniconda3/bin/conda run -n sionna220 --no-capture-output bash -s -- '$irs_run'" <<'AI1_FOCUS'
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
python --version 2>&1 | tee "$irs_run/logs/stage2-focus-versions.log"
python "$server/tests/test_imports.py" 2>&1 | tee -a "$irs_run/logs/stage2-focus-versions.log"
cmake --build cmake-cache --parallel 4 --target ns3sionna-example-passive-irs libsionna-test test-runner \
  2>&1 | tee "$irs_run/logs/stage2-focus-build.log"
build/utils/*test-runner* --suite=sionna --verbose 2>&1 | tee "$irs_run/logs/stage2-focus-native.log"
for suite in test_irs_stage1 test_passive_irs test_lookahead_storage test_rt_worker; do
  python -m unittest discover -s "$server/tests" -p "$suite.py" -v \
    2>&1 | tee "$irs_run/logs/stage2-focus-$suite.log"
done
AI1_FOCUS
```

Der Build auf ai1 mit `sionna220` und `llvm_ad_mono_polarized` war erfolgreich.
Die native Suite `sionna` und alle 32 Python-Tests des dokumentierten Laufs
bestanden. Der Knotenfokus wurde bei 10 ms für die RX-Position `(2.1, 2.5, 1)` m
mit einem gemeinsamen Offset von `+0.37 rad` gesetzt. Die Lookahead-Snapshots
bei 20 und 30 ms verwendeten weiterhin dieses Profil, während der RX die
Positionen `(2.2, 2.5, 1)` m und `(2.3, 2.5, 1)` m erreichte. Laufzeit,
Dämpfung und komplexe CFR stimmten auf dem gesamten nativen 768-Ton-Raster mit
der analytischen Referenz überein. Der Zielpunkttest bestätigte den Offset
`−0.4 rad`. Der Worker-Recovery-Test bestätigte, dass der Fokus nach einem
Neustart am ursprünglichen Ort bleibt, obwohl der Zielknoten weitergelaufen
ist. Die Protokolle stehen unter `logs/stage2-focus-*.log` im
Stage-1-Scratch-Verzeichnis auf ai1.
