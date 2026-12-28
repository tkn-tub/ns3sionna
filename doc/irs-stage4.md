# IRS Stage 4 · In-Band-Rekonfiguration

Das ns-3-Skript installiert nach `Start()` mit
`helper.InstallPassiveIrsInBandControl(controllerDevice, MilliSeconds(12))`
einen Empfänger für IRS-Steuerframes. Mit
`SionnaHelper::SendPassiveIrsProfile(senderDevice, controllerDevice->GetAddress(), phases)`
sendet es ein vollständiges Phasenprofil. Das Profil enthält je Zelle
einen Winkel in Radiant in Zeilenreihenfolge. Der Framesender verwendet
den experimentellen EtherType `0x88b5`. Der Rückgabewert meldet, ob das
NetDevice das Paket für den Versand angenommen hat.

Das native Beispiel sendet das Paket als Wi-Fi-Datenframe an einen
Controller-Knoten unmittelbar vor dem reflektierenden Panel. Der Link
nutzt denselben durch Sionna modellierten Kanal bei 5,20 GHz. Die
Luftschnittstelle bestimmt Übertragungsdauer, Kanalzugriff und die
Zustellung. Die Hardware-Verzögerung beginnt mit der erfolgreichen
Zustellung am Controller. Bei `delay = 0` aktiviert der Controller das
Profil bei der Zustellung.

Der Controller wendet gültige Profile atomar am jeweiligen Termin an.
Mehrere Profile mit demselben Termin werden in Empfangsreihenfolge
angewandt. Die Delay-Phase behält das bisher aktive Profil. Zum Termin
übermittelt ns-3 das Profil über die bestehende ZMQ-Schnittstelle an
Sionna und erhöht nach deren Bestätigung die Cache-Generation. Eine
Kanalabfrage am Termin wendet fällige Updates vor dem Cache-Lookup an,
auch wenn ihr ns-3-Ereignis früher eingeplant wurde. Die nächste Abfrage
berechnet die Look-ahead-CSI mit der neuen Revision und mit dem
Mobilitätszustand dieses Simulationszeitpunkts.

Stage 4 verwendet vollständige Profile, die in die MTU eines Frames
passen. Der Controller wird als eigener Funkknoten modelliert. Das
Delay ist pro Installation fest und der Übergang ist ein diskreter
Wechsel. Die Wi-Fi-MAC behandelt Zustellung und Wiederholungen. Die
Steuerung liefert keine zusätzliche Bestätigung an den Sender. Ein
Fokuswunsch kann weiterhin über die Out-of-Band-API formuliert werden.

## Reproduzierbare Tests auf ai1

Der bewegte RX läuft mit 10 m/s und der Server berechnet jeweils drei
CSI-Snapshots im Abstand von 10 ms. Im Test mit 12 ms Delay wird ein
Frame bei 10 ms zum Versand übergeben. Der Test liest den tatsächlichen
Empfangszeitpunkt aus ns-3, prüft die alte Revision noch einen
Simulationsschritt vor der Aktivierung und verifiziert den neuen
Zeitstempel und die neue Revision genau am Termin. Die komplexe CFR,
die Dämpfung und der RX-Ort werden auch für eine spätere Vorschau
analytisch geprüft. Ein zweiter Test sendet an eine nicht vorhandene
Adresse und prüft, dass Revision 0 bestehen bleibt.

Der Build verwendet den vorhandenen Scratch-Baum und `sionna220`. Der
letzte Lauf bestätigte Python 3.12.16, Sionna und Sionna RT 2.2.0,
Mitsuba 3.9.1, Dr.Jit 1.5.0, NumPy 2.5.4, PyTorch 2.15.0+cu132 und
ZeroMQ 4.3.5. Der Importcheck protokolliert die tatsächlich installierten
Versionen und die CPU-Variante `llvm_ad_mono_polarized`.

```bash
set -euo pipefail
irs_run=/scratch/zubow/ns3sionna-2.0-irs/stage1.HnuGgw6F
irs_host=zubow@ai1.tkn.tu-berlin.de
irs_jump=lab00.tkn.tu-berlin.de
COPYFILE_DISABLE=1 tar -cf - \
  examples/CMakeLists.txt examples/example-passive-irs.cc \
  helper/sionna-helper.cc helper/sionna-helper.h model/sionna-propagation-cache.cc \
  model/ns3sionna/tests/test_irs_stage1.py | \
  ssh -J "$irs_jump" -o BatchMode=yes -o ConnectTimeout=8 "$irs_host" \
  "tar -xf - -C '$irs_run/ns-3.40/contrib/sionna'"
ssh -J "$irs_jump" -o BatchMode=yes -o ConnectTimeout=8 "$irs_host" \
  "TMPDIR='$irs_run/tmp' /home/ccs/zubow/miniconda3/bin/conda run -n sionna220 --no-capture-output bash -s -- '$irs_run'" <<'AI1_STAGE4'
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
python --version 2>&1 | tee "$irs_run/logs/stage4-versions.log"
python "$server/tests/test_imports.py" 2>&1 | tee -a "$irs_run/logs/stage4-versions.log"
cmake --build cmake-cache --parallel 4 --target ns3sionna-example-passive-irs libsionna-test test-runner \
  2>&1 | tee "$irs_run/logs/stage4-build.log"
build/utils/*test-runner* --suite=sionna --verbose 2>&1 | tee "$irs_run/logs/stage4-native-tests.log"
for suite in test_irs_stage1 test_passive_irs test_mimo_data_contract test_lookahead_storage; do
  python -m unittest discover -s "$server/tests" -p "$suite.py" -v \
    2>&1 | tee "$irs_run/logs/stage4-$suite.log"
done
AI1_STAGE4
```

## Validierungsergebnis auf ai1

Der Build, die native ns-3-Suite `sionna` und alle 41 Python-Tests
bestanden mit `sionna220` auf der CPU. Im ersten Lauf übernahm der
Controller die Mobilitätsattribute des RX. Für den erfolgreichen
Wiederholungslauf erhielt der Controller einen eigenen MobilityHelper
mit fester Position.

| Stichprobe | Simulationszeit (ns) | CSI-Zeitstempel (ns) | Profilrevision |
| --- | ---: | ---: | ---: |
| Zustellung des Steuerframes | 10 130 005 | 10 000 000 | 0 |
| Einen Simulationsschritt vor Aktivierung | 22 130 004 | 20 000 000 | 0 |
| Aktivierung nach 12 ms | 22 130 005 | 22 130 005 | 1 |
| Spätere Look-ahead-Stichprobe | 32 130 005 | 32 130 005 | 1 |
| Separater Versuch ohne Zustellung | 17 000 000 | 10 000 000 | 0 |

Die Protokolle liegen auf ai1 unter
`/scratch/zubow/ns3sionna-2.0-irs/stage1.HnuGgw6F/logs/stage4-*.log`.
