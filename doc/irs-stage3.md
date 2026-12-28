# IRS Stage 3 · Portgenaue MIMO-CFR und CSI-Export

Die IRS berechnet für jedes RX/TX-Portpaar die komplexe Antwort aus den
sphärischen Teilstrecken über die einzelnen Zellen. Die relativ zum Funkknoten
definierten Antennenpositionen kommen aus Sionnas `PlanarArray` und werden
mit der Trägerwellenlänge und der jeweiligen Knotenorientierung in den Raum
überführt. Die Sichtprüfung wird je Port und Zelle ausgeführt. Alle
Portpaare eines Links verwenden dieselbe früheste Ankunft als Zeitreferenz.
Der Server addiert die IRS- und RT-Beiträge kohärent und bildet über die
gesamte Matrix eine Wideband-Dämpfung und eine normierte CFR.
[Sionna-Antennenpositionen](https://nvlabs.github.io/sionna/_modules/sionna/rt/antenna_array.html)

Der Geltungsbereich ist ein passives, einseitig reflektierendes Panel mit
kopolarisierten, isotropen `iso/V`-Arrays. Die Portgeometrie ist für SISO
und MIMO in P2P, P2MP und Lookahead verfügbar. Kopplung, duale Polarisation
und Verkettung mit Wandreflexionen bleiben Erweiterungen des
Ausbreitungsmodells. Ein Fokus aus Stage 2 gilt für das Panel und richtet
die Zellphasen auf den Referenzpunkt am Gerätemittelpunkt.

## Metadaten und Export

`ChannelState.irs_profile_revision` ist ein optionales Protobuf-Feld.
Revision null bezeichnet das Initialprofil. Bei einer Szene ohne IRS fehlt
das Feld. Der Cache übernimmt die Revision zusammen mit der CFR. Eine
aktuelle Profilauskunft beim Export würde bei verzögert verarbeiteten CSI
die falsche Revision liefern. `GetPropagationChannelSample(tx, rx)` gibt
deshalb die zusammengehörigen Werte aus demselben Cache-Eintrag zurück.
Der CSI-Zeitstempel ist der Beginn des ausgewählten Kanalzustands, bei
Lookahead also der Vorhersagezeitpunkt. Für Wi-Fi-Pakete mit IRS-Kanal trägt
`IrsCsiMetadataTag` den Zeitstempel, die Revision und die drei Dimensionen
des begleitenden `CFRTag`.

Das native Beispiel exportiert mit `--cfrCsv=…` eine Zeile pro
Subcarrier, RX- und TX-Port. Die Spalten enthalten den Frequenzoffset, die
komplexe normierte CFR, beide Portindizes, CSI-Zeitstempel in Nanosekunden,
IRS-Profilrevision, Ausbreitungsverzögerung und Wideband-Dämpfung.
Für die absolute Feldübertragung skaliert man die komplexen Werte mit
`10^(-wb_loss_db/20)`.

## ai1-Build und Tests für Stage 3

Die Befehle verwenden den vorhandenen Stage-1-Scratch-Build und die
Conda-Umgebung `sionna220` über `lab00`. Der Importcheck protokolliert die
tatsächlichen Versionen. Erwartet werden Python 3.12.16, Sionna RT 2.2.0,
Mitsuba 3.9.1 und Dr.Jit 1.5.0 mit `llvm_ad_mono_polarized`.

```bash
set -euo pipefail
irs_run=/scratch/zubow/ns3sionna-2.0-irs/stage1.HnuGgw6F
irs_host=zubow@ai1.tkn.tu-berlin.de
irs_jump=lab00.tkn.tu-berlin.de
COPYFILE_DISABLE=1 tar -cf - \
  examples/example-passive-irs.cc model/message.proto model/cfr-tag.cc model/cfr-tag.h \
  model/sionna-propagation-cache.cc model/sionna-propagation-cache.h \
  model/sionna-spectrum-propagation-loss-model.cc test/sionna-test-suite.cc \
  model/ns3sionna/passive_irs.py model/ns3sionna/ns3sionna_server.py \
  model/ns3sionna/tests/test_irs_stage1.py model/ns3sionna/tests/test_passive_irs.py | \
  ssh -J "$irs_jump" -o BatchMode=yes -o ConnectTimeout=8 "$irs_host" \
  "tar -xf - -C '$irs_run/ns-3.40/contrib/sionna'"
ssh -J "$irs_jump" -o BatchMode=yes -o ConnectTimeout=8 "$irs_host" \
  "TMPDIR='$irs_run/tmp' /home/ccs/zubow/miniconda3/bin/conda run -n sionna220 --no-capture-output bash -s -- '$irs_run'" <<'AI1_STAGE3'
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
python --version 2>&1 | tee "$irs_run/logs/stage3-versions.log"
python "$server/tests/test_imports.py" 2>&1 | tee -a "$irs_run/logs/stage3-versions.log"
cmake --build cmake-cache --parallel 4 --target ns3sionna-example-passive-irs libsionna-test test-runner \
  2>&1 | tee "$irs_run/logs/stage3-build.log"
build/utils/*test-runner* --suite=sionna --verbose 2>&1 | tee "$irs_run/logs/stage3-native-tests.log"
for suite in test_irs_stage1 test_passive_irs test_mimo_data_contract test_lookahead_storage; do
  python -m unittest discover -s "$server/tests" -p "$suite.py" -v \
    2>&1 | tee "$irs_run/logs/stage3-$suite.log"
done
AI1_STAGE3
```

## Validierung auf ai1

Der inkrementelle Build und die native ns-3-Suite `sionna` bestanden mit
`sionna220` auf der CPU. Auch alle 39 Tests der vier Python-Suites
bestanden. Die protokollierten Versionen entsprechen den oben angegebenen.

Beim bewegten RX verglich der End-to-End-Test die komplexe CFR für alle
vier Portpaare und 256 Subcarrier mit einer analytischen Referenz. Bei
10 ms lieferte der erste Abruf Revision 0. Nach dem Profilwechsel lieferte
der neue Abruf für 10, 20 und 30 ms Revision 1 mit der fortgesetzten
RX-Trajektorie. Die native Wi-Fi-Suite prüfte die Revision und die
CFR-Dimensionen zusätzlich am empfangenen Paket.

Die Protokolle liegen auf ai1 unter
`/scratch/zubow/ns3sionna-2.0-irs/stage1.HnuGgw6F/logs/stage3-*.log`.
