# IRS Stage 6 · Wandreflexion auf beiden Seiten des IRS

`SionnaHelper::IRS_WALL_BOTH_SIDES` wählt
`TX → Wand → IRS → Wand → RX` in
`ConfigurePassiveIrsPropagation()`. Das Flag kann mit dem direkten
IRS-Pfad und den beiden einfachen Wandpfaden aus Stage 5 kombiniert
werden. Ohne explizite Auswahl gilt weiterhin der direkte IRS-Pfad.
Die regulären Sionna-Umgebungspfade werden separat berechnet.

Für jeden TX- und RX-Port berechnet das Modell die reflektierte
Teilstrecke pro konfigurierter Wand und IRS-Zelle einmal. Es kombiniert
die beiden Teilstrecken an derselben Zelle. Die Wandpaare sind geordnet,
können dieselbe oder zwei verschiedene Wände enthalten und werden auf
beiden Seiten an der tatsächlichen Szenengeometrie und auf Abschattung
geprüft. Die Zelle trägt ihr Gewicht genau einmal, beide komplexen
Wandkoeffizienten gehen als Faktoren ein und alle vier Segmentlängen
tragen zur Laufzeit bei. Die Semantik für die gemeinsame erste Ankunft,
die Normierung und die Profilrevision entspricht Stage 5.

Dieser Modus benötigt pro Link bis zu quadratisch viele Wandpaarbeiträge.
Er verwendet wie Stage 5 statische, vertikale, endliche Wandflächen,
skalare kopolarisierte Feldkoeffizienten und je Teilstrecke genau eine
spekulare Wandreflexion.

## Referenztests

`--irsWallPaths=double` isoliert den neuen Pfadtyp. Die Testszene hat
zwei Wände bei y = ±2 m mit verschiedenen komplexen Feldkoeffizienten.
Eine unabhängige Referenz spiegelt TX und RX separat und berechnet die
vier geordneten Wandpaare je Zelle. Der Test vergleicht erste Ankunft,
Wideband-Dämpfung und komplexe CFR über alle 768 exportierten
Frequenzpunkte. Die Testumgebung deaktiviert die gewöhnlichen RT-Pfade.

`--irsWallPaths=all` addiert auch den direkten IRS-Pfad und beide
einfachen Wandpfade. Der 2×2-RX bewegt sich mit 10 m/s. Die Regression
vergleicht alle vier Portpaare bei 10 ms vor und nach dem Profilwechsel
sowie die Vorhersagen für 20 und 30 ms. Sie prüft auch die
Cache-Invalidierung und CSI-Revision. Die bisherigen Auswahlwerte
`direct`, `before`, `after`, `both` und `full` behalten ihren
Stage-5-Umfang.

## Build und Tests auf ai1

Der Lauf verwendet den bestehenden Scratch-Build und `sionna220`.
Der Stage-5-Lauf bestätigte Python 3.12.16, Sionna und Sionna RT 2.2.0,
Mitsuba 3.9.1, Dr.Jit 1.5.0, NumPy 2.5.4, PyTorch 2.15.0+cu132,
ZeroMQ 4.3.5 und die CPU-Variante `llvm_ad_mono_polarized`.
Der Importcheck protokolliert die tatsächlich installierten Versionen.

```bash
set -euo pipefail
irs_run=/scratch/zubow/ns3sionna-2.0-irs/stage1.HnuGgw6F
irs_host=zubow@ai1.tkn.tu-berlin.de
irs_jump=lab00.tkn.tu-berlin.de
COPYFILE_DISABLE=1 tar -cf - \
  examples/example-passive-irs.cc helper/sionna-helper.cc helper/sionna-helper.h \
  model/message.proto model/ns3sionna/passive_irs.py \
  model/ns3sionna/models/irs_wall/two_walls.xml \
  model/ns3sionna/models/irs_wall/opposite_wall.obj \
  model/ns3sionna/tests/test_irs_stage1.py | \
  ssh -J "$irs_jump" -o BatchMode=yes -o ConnectTimeout=8 "$irs_host" \
  "tar -xf - -C '$irs_run/ns-3.40/contrib/sionna'"
ssh -J "$irs_jump" -o BatchMode=yes -o ConnectTimeout=8 "$irs_host" \
  "TMPDIR='$irs_run/tmp' /home/ccs/zubow/miniconda3/bin/conda run -n sionna220 --no-capture-output bash -s -- '$irs_run'" <<'AI1_STAGE6'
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
python --version 2>&1 | tee "$irs_run/logs/stage6-versions.log"
python "$server/tests/test_imports.py" 2>&1 | tee -a "$irs_run/logs/stage6-versions.log"
cmake --build cmake-cache --parallel 4 --target ns3sionna-example-passive-irs libsionna-test test-runner \
  2>&1 | tee "$irs_run/logs/stage6-build.log"
build/utils/*test-runner* --suite=sionna --verbose 2>&1 | tee "$irs_run/logs/stage6-native-tests.log"
for suite in test_irs_stage1 test_passive_irs test_mimo_data_contract test_lookahead_storage test_rt_worker; do
  python -m unittest discover -s "$server/tests" -p "$suite.py" -v \
    2>&1 | tee "$irs_run/logs/stage6-$suite.log"
done
AI1_STAGE6
```

## Validierungsergebnis auf ai1

Der Build, die native ns-3-Suite `sionna` und alle 57 Python-Tests
bestanden mit `sionna220` auf der CPU.

Der isolierte Doppelwandpfad lieferte eine erste Ankunft von 27 ns.
Die analytische Referenz beträgt 27,400381 ns und ergibt nach Rundung
denselben Wert. Die Wideband-Dämpfung betrug in Simulation und Referenz
124,8419308675 dB. Die maximale absolute Abweichung der normierten
komplexen CFR über 768 Frequenzpunkte lag bei 2,04 × 10⁻¹³.

| CSI-Zeit beim bewegten 2×2-RX | Profilrevision | Wideband-Dämpfung | Max. CFR-Abweichung |
| --- | ---: | ---: | ---: |
| 10 ms vor Profilwechsel | 0 | 97,974522 dB | 6,70 × 10⁻⁸ |
| 10 ms nach Profilwechsel | 1 | 104,621073 dB | 6,39 × 10⁻⁸ |
| 20 ms aus der neuen Vorschau | 1 | 109,106941 dB | 9,80 × 10⁻⁸ |
| 30 ms aus der neuen Vorschau | 1 | 107,478965 dB | 5,55 × 10⁻⁸ |

Der kombinierte Test prüfte alle vier IRS-Pfadfamilien, vier Portpaare
und 768 Frequenzpunkte. Beim Umschalten verwarf ns-3 die verbleibende
alte Vorschau. Die neue Vorschau folgte der RX-Trajektorie mit Revision 1.

Die Protokolle liegen auf ai1 unter
`/scratch/zubow/ns3sionna-2.0-irs/stage1.HnuGgw6F/logs/stage6-*.log`.
