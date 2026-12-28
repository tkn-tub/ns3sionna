# IRS Stage 5 · Spekulare Wandreflexionen vor und nach dem Panel

Stage 5 ergänzt zwei unabhängig aktivierbare Pfadfamilien mit genau einer
Interaktion an einer statischen, planaren Wand und einer Interaktion am IRS.
Das Panel behält sein skalares, kopolarisiertes Zellmodell. Die erste
Implementierung verwendet explizit ausgewählte Wandflächen, isotrope
`iso/V`-Ports und vertikale Wände. Für Geometrien mit vertikaler
Komponente in der Einfallsebene muss die skalare Kopolarprojektion
gesondert validiert werden. Die erste Materialvalidierung verwendet
horizontale Ausbreitung mit vertikaler TE-Polarisation.

## Konfiguration im ns-3-Skript

`ConfigurePassiveIrs()` allein wählt den direkten IRS-Pfad. Für die
erweiterte Ausbreitung folgt ein Aufruf von
`ConfigurePassiveIrsPropagation()` vor `Start()`. Die Flags
`IRS_DIRECT`, `IRS_WALL_BEFORE` und `IRS_WALL_AFTER` lassen sich
kombinieren. Eine Wand enthält Mittelpunkt, Azimut der reflektierenden
Normalen, Breite, Höhe und den komplexen Feldkoeffizienten. Die
Wandfläche muss auf einer tatsächlichen Fläche der Sionna-Szene liegen.
Die zusätzlichen Flags betreffen die IRS-Pfade. Die gewöhnlichen
Umgebungspfade bleiben über Sionnas RT-Konfiguration steuerbar.

Das Beispiel `ns3sionna-example-passive-irs` verwendet mit
`--irsWallPaths=direct|before|after|both|full` die mitgelieferte
Wandszene. `both` schaltet die zwei Wandfamilien ein. `full` enthält
zusätzlich die direkte IRS-Reflexion. Jeder dieser Modi verwendet
dieselbe Position des Panels und dieselben Antennenpositionen.

## Geometrie und Feld

Für `TX → Wand → IRS → RX` wird jeder TX-Port an der Wand gespiegelt.
Der Schnitt der Geraden vom Spiegelbild zur IRS-Zelle mit der Wand ist
der Reflexionspunkt. Der RX-Port bleibt auf der direkten Zelle–RX-Strecke.
Für `TX → IRS → Wand → RX` wird entsprechend der RX-Port gespiegelt
und die TX–Zelle-Strecke bleibt direkt.

Je Port und Zelle gelten dieselben geometrischen Prüfungen.

- Port und Zelle liegen auf der reflektierenden Seite der Wand. Der
  Schnitt liegt auf der endlichen Wandfläche und streng zwischen Zelle
  und Spiegelpunkt. Ein streifender oder degenerierter Schnitt entfällt.
- Mitsuba prüft die offenen Segmente vor und nach dem Wandpunkt sowie
  die direkte Strecke auf der anderen IRS-Seite. Der Wandpunkt darf
  beim Test der offenen Segmente als gewünschter Endpunkt berührt werden.
- Die IRS prüft ihre Vorderseite und ihren Kosinusfaktor mit der Richtung
  der angrenzenden physischen Strecke. Auf einer reflektierten Teilstrecke
  ist das die Richtung von der IRS-Zelle zum Wandpunkt.
- Eine Wand ist eine logische planare Fläche. Die beiden Dreiecke eines
  Rechtecks zählen auf ihrer gemeinsamen Kante als ein Reflexionspunkt.

Der direkte Feldfaktor pro Teilstrecke bleibt
`sqrt(cos(theta_irs)) / d`. Für die reflektierte Teilstrecke wird er zu
`Gamma_wall(theta_wall, f_c) * sqrt(cos(theta_irs)) / (d1 + d2)`.
`Gamma_wall` ist ein komplexer Feldkoeffizient einschließlich seiner
Phase. Die Wandstrecke verwendet die gesamte optische Länge des
Spiegelpfads. Die Erstversion hält den Materialkoeffizienten über das
Band konstant und wertet die Laufzeitphase für jede Subcarrier-Frequenz
aus. Der implementierte Wandkoeffizient wird pro Wand explizit konfiguriert.
Er kann aus Messung oder Materialrechnung stammen. Ein Adapter für die
winkelabhängige Auswertung von Sionna-Radiomaterialien ist ein Folgeschritt.
[Sionna RT zur Bildmethode und zum Feldabfall](https://nvlabs.github.io/sionna/rt/tech-report/S3.html)

Für jede Zelle wird genau einmal
`A_cell / (4π) * sqrt(eta_cell) * exp(j * phase_cell)`
zwischen beide Teilstrecken gesetzt. Mit `T0` und `R0` als direkten
TX- bzw. RX-Teilstrecken und `Tw` und `Rw` als Summen über gültige
Wandteilstrecken ergibt sich bei absoluter Phasenreferenz

```text
H_total = H_RT
        + R0 diag(g) T0
        + R0 diag(g) Tw
        + Rw diag(g) T0
```

Der zweite, dritte und vierte Term entsprechen dem direkten IRS-Pfad,
der Wand vor dem IRS und der Wand nach dem IRS. `Rw diag(g) Tw` würde
zwei Wandinteraktionen enthalten und liegt außerhalb dieser Stufe.
Der Kompositor richtet alle Terme wie in Stage 3 an der frühesten
gültigen Ankunft des Links aus und normalisiert die kombinierte Matrix
einmal. Die einzelnen Beiträge für Diagnosezwecke verwenden dieselbe Zeitreferenz
oder behalten ihre absoluten Laufzeiten. So lässt sich ihre komplexe
Summe unabhängig nachrechnen.

## Umsetzung

1. **Geometrie und getrennte Schalter.** Die Bildmethode arbeitet als
   separater Python-Baustein neben `PassiveIrs` und nutzt die gleiche
   Mitsuba-Szene für Sichtprüfungen. Zwei standardmäßig deaktivierte
   Optionen wählen die Wandseite relativ zum IRS. Diagnoseausgaben
   benennen Pfadfamilie, Wand, RX-/TX-Port, Zelle, Reflexionspunkt,
   absolute Laufzeit und komplexen Koeffizienten vor CFR-Normierung.
   Die vorhandene CSI- und ZMQ-Schnittstelle braucht für diesen
   Diagnoseschritt keine Änderung.
2. **Weiterführender Materialabgleich.** Ein unabhängiger Sionna-`PathSolver`-Lauf
   setzt für jeweils eine reflektierte Teilstrecke einen virtuellen
   Einzelport an der IRS-Zelle. Mit einer einzelnen Wand, einem
   Reflexionsereignis, expliziten Portpositionen und deaktivierter LoS
   werden Wand-ID, Reflexionspunkt, Laufzeit und der auf die skalare
   Konvention umgerechnete Feldkoeffizient verglichen. Dafür
   `Paths.vertices`, `objects`, `interactions`, `tau` und `a`
   gemeinsam auswerten. Materialvergleich bei identischen Einstellungen
   für Dicke, Streuung, Polarisation und Trägerfrequenz durchführen.
   [Sionna-Dokumentation zu Paths](https://nvlabs.github.io/sionna/rt/developer/dev_understanding_paths.html)
3. **Komposition und Integration.** Die neuen Beiträge im gemeinsamen
   `_compose_link_channel`-Pfad einspeisen. Klassische Abfragen und
   Look-ahead nutzen damit dieselbe Implementierung. Zellblöcke und
   Wandzahl begrenzen den Aufwand. Ein Profilwechsel ändert nur die
   Zellgewichte. Geometriewerte können bei identischen Portpositionen
   wiederverwendet werden. Für den bewegten RX werden Wandpunkt,
   Sichtbarkeit und Laufzeit je Vorhersagezeitpunkt ausgewertet.

Die Alternative, virtuelle TX/RX an allen Zellen als Produktionssolver
einzusetzen, bietet direkten Zugang zu Sionnas Material- und
Pfadmodell. Sie benötigt zusätzliche Array-Konfiguration, begrenzte
Batches und die Umrechnung von Antennen- auf Aperturfelder. Beim
Umrechnen bleiben Pfade einzeln erhalten. Normierte Teil-CFRs würden
sowohl die relativen Feldstärken als auch deren gemeinsame Zeitreferenz
verlieren. Ein eigener IRS-fähiger `PathSolver` ist erst für allgemeinere
Interaktionsfolgen sinnvoll. Der Standard-Solver modelliert
spekulare Wandreflexionen. Die phasenprogrammierte Zellinteraktion
bleibt Teil des IRS-Modells.
[Sionna-Pfadsolver](https://nvlabs.github.io/sionna/rt/api/paths_solvers.html)

## Getrennte Validierung

Eine asymmetrische Ein-Zellen-Szene verwendet Meterkoordinaten.
Die Zelle liegt bei `(0, 0, 1.5)` und zeigt nach `+X`. TX liegt
bei `(2, −1, 1.5)`, RX bei `(3, 0.5, 1.5)`. Eine endliche Wand auf
`y = 2` ist zu `−Y` orientiert und enthält beide Referenzpunkte.
Alle Referenzwerte werden unabhängig vom Produktionscode berechnet.

| Test | Aktive Wandfamilie | Analytische Referenz |
| --- | --- | --- |
| Wand vor IRS | `TX → Wand → IRS → RX` | Wandpunkt `(0.8, 2, 1.5)`. Gesamtlänge `sqrt(29) + sqrt(9.25)`. Einspeisung in die Zelle aus Richtung Wandpunkt. |
| Wand nach IRS | `TX → IRS → Wand → RX` | Wandpunkt `(12/7, 2, 1.5)`. Gesamtlänge `sqrt(5) + sqrt(21.25)`. Abstrahlung aus der Zelle in Richtung Wandpunkt. |

Für beide Tests werden die jeweils andere Wandfamilie, der direkte
IRS-Term und die Umgebungspfade in der Testauswertung isoliert. Geprüft
werden Reflexionspunkt, absolute Laufzeit, komplexe Amplitude, Phase
und CFR auf allen Subcarriern. Für Letztere bleibt die Laufzeit in
Gleitkomma-Präzision erhalten. Ein externer Phasenbezug oder ein
zusätzlicher Referenzpfad macht einen Laufzeitfehler auch in der
komplexen CFR sichtbar, wenn der isolierte Pfad zugleich die erste
Ankunft ist.

- **Selektive Negativtests.** Die Wand wird in X so beschnitten, dass
  jeweils nur einer der beiden Punkte auf dem Mesh bleibt. Ein kleiner
  Absorber blockiert anschließend jeweils eines der drei physischen
  Segmente. Weitere Fälle decken Rückseite, fehlende Wand und
  Dreieckskante ab. Ein Nullkoeffizient entfernt Beitrag und Laufzeit.
- **Kohärenz und Reziprozität.** Mit beiden Familien und regulären
  RT-Pfaden muss die komplexe Gesamtsumme am gleichen Zeitursprung dem
  analytischen Ergebnis entsprechen. Ein gemeinsamer IRS-Phasenoffset
  von π invertiert sämtliche IRS-Felder. Bei vertauschten
  TX-/RX-Ports und identischen reziproken Antennen- und
  Materialkonventionen tauschen die beiden Familien ihre Rolle.
  Für MIMO wird die Transposition je Subcarrier geprüft.
- **ns-3-End-to-End.** Ein bewegter 2×2-RX bewegt den Wandpunkt auf
  der RX-Seite. Bei fester Kohärenzzeit vergleicht der CPU-Test einzelne
  CFR-Portpaare mit der analytischen Trajektorie, bei frischen und
  vorausberechneten CSI. Ein IRS-Profilwechsel prüft zusätzlich die
  Cache-Invalidierung und Revision. Mit ausgeschalteten Wandoptionen
  bleiben die Stage-1- bis Stage-4-Regressionen die Referenz.

Der Abschluss umfasst CPU-Referenztests und einen Vergleich von
Laufzeit und Speicher für Panels mit 1×1 und 16×16 Zellen bei
jeweils 2×2 Antennenports. Material- und Geometrietests belegen die Korrektheit
des skalaren Modells. Die Übereinstimmung mit einem realen Panel
erfordert eine spätere Messung.

## Build und Tests auf ai1

Der Lauf verwendet den bestehenden Scratch-Build und `sionna220`.
Der letzte Lauf bestätigte Python 3.12.16, Sionna und Sionna RT 2.2.0,
Mitsuba 3.9.1, Dr.Jit 1.5.0, NumPy 2.5.4, PyTorch 2.15.0+cu132,
ZeroMQ 4.3.5 und die CPU-Variante `llvm_ad_mono_polarized`. Der
Importcheck schreibt die tatsächlichen Versionen in den Scratch-Baum.

```bash
set -euo pipefail
irs_run=/scratch/zubow/ns3sionna-2.0-irs/stage1.HnuGgw6F
irs_host=zubow@ai1.tkn.tu-berlin.de
irs_jump=lab00.tkn.tu-berlin.de
COPYFILE_DISABLE=1 tar -cf - \
  examples/example-passive-irs.cc helper/sionna-helper.cc helper/sionna-helper.h \
  model/message.proto model/ns3sionna/irs_wall.py model/ns3sionna/passive_irs.py \
  model/ns3sionna/ns3sionna_router.py model/ns3sionna/ns3sionna_server.py \
  model/ns3sionna/models/irs_wall model/ns3sionna/tests/test_irs_stage1.py \
  model/ns3sionna/tests/test_passive_irs.py | \
  ssh -J "$irs_jump" -o BatchMode=yes -o ConnectTimeout=8 "$irs_host" \
  "tar -xf - -C '$irs_run/ns-3.40/contrib/sionna'"
ssh -J "$irs_jump" -o BatchMode=yes -o ConnectTimeout=8 "$irs_host" \
  "TMPDIR='$irs_run/tmp' /home/ccs/zubow/miniconda3/bin/conda run -n sionna220 --no-capture-output bash -s -- '$irs_run'" <<'AI1_STAGE5'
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
python --version 2>&1 | tee "$irs_run/logs/stage5-versions.log"
python "$server/tests/test_imports.py" 2>&1 | tee -a "$irs_run/logs/stage5-versions.log"
cmake --build cmake-cache --parallel 4 --target ns3sionna-example-passive-irs libsionna-test test-runner \
  2>&1 | tee "$irs_run/logs/stage5-build.log"
build/utils/*test-runner* --suite=sionna --verbose 2>&1 | tee "$irs_run/logs/stage5-native-tests.log"
for suite in test_irs_stage1 test_passive_irs test_mimo_data_contract test_lookahead_storage test_rt_worker; do
  python -m unittest discover -s "$server/tests" -p "$suite.py" -v \
    2>&1 | tee "$irs_run/logs/stage5-$suite.log"
done
AI1_STAGE5
```

## Validierungsergebnis auf ai1

Der Build, die native ns-3-Suite `sionna` und alle 55 Python-Tests
bestanden mit `sionna220` auf der CPU. Die IRS-Tests verwendeten die
Wandszene mit zwei Zellen und deaktivierten gewöhnlichen RT-Pfaden.
Die Laufzeit in ns-3 wird in ganzen Nanosekunden ausgegeben. Der
CFR-Fehler ist die maximale absolute Abweichung der normierten
komplexen CFR über alle 768 exportierten Frequenzpunkte.

| Einzelpfad | Erste Ankunft ns-3 / Referenz | Wideband-Dämpfung ns-3 / Referenz | Max. CFR-Fehler |
| --- | ---: | ---: | ---: |
| TX → Wand → IRS → RX | 28 / 28,062454 ns | 126,449167 / 126,449167 dB | 9,82 × 10⁻¹⁶ |
| TX → IRS → Wand → RX | 23 / 22,822371 ns | 111,896089 / 111,896089 dB | 4,00 × 10⁻¹⁶ |

Der kombinierte Test summierte den direkten IRS-Pfad und beide
Wandpfade. Der RX bewegte sich mit 10 m/s. Alle vier Portpaare
wurden gegen die analytische Referenz geprüft.

| CSI-Zeit | Profilrevision | Wideband-Dämpfung | Max. CFR-Fehler |
| --- | ---: | ---: | ---: |
| 10 ms vor Profilwechsel | 0 | 98,150441 dB | 6,79 × 10⁻⁸ |
| 10 ms nach Profilwechsel | 1 | 108,961751 dB | 6,54 × 10⁻⁸ |
| 20 ms aus der neuen Vorschau | 1 | 113,494469 dB | 1,16 × 10⁻⁷ |
| 30 ms aus der neuen Vorschau | 1 | 109,318895 dB | 6,67 × 10⁻⁸ |

An der Umschaltgrenze verwarf ns-3 die zwei verbliebenen Snapshots der
alten Revision. Zwei Look-ahead-Abfragen lieferten jeweils einen
aktuellen Zustand und zwei Vorhersagen. Die größte Abweichung von
der Referenzdämpfung im kombinierten Test betrug rund
`1,61 × 10⁻⁷ dB`.

Die Protokolle einschließlich `stage5-measured-results.log` liegen auf
ai1 unter `/scratch/zubow/ns3sionna-2.0-irs/stage1.HnuGgw6F/logs/`.
